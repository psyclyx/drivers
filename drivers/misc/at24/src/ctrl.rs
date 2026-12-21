//! AT24 transactions. Linux `at24_probe`, `at24_regmap_read`,
//! `at24_regmap_write` and `at24_adjust_write_count`.

use crate::wire::{Chip, Chunk, Geometry, MAX_IO};
use crate::{Error, Fault, Invalid, Result, Unsupported, Wait, error};
use hw::{Bound, Diag, Sleep, lifecycle, time::ms, wait::Paced};
use i2c::{Addr, BusError, Client, ErrorKind, I2c};

/// Write-cycle timing.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Time for a bank to acknowledge the next address phase.
    pub ready: Bound,
}
impl Timeouts {
    /// Linux at24_write_timeout, polling at the lower end of 1..1.5 ms.
    pub const LINUX: Self = Self {
        ready: Bound::new(ms(25), ms(1)),
    };
}

/// Supplied EEPROM geometry and permissions.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Address with the bank selection bits clear.
    pub base: Addr,
    /// Capacity and address encoding.
    pub chip: Chip,
    /// Hardware page size in bytes. Smaller powers of two are safe.
    pub page_size: u16,
    /// Data bytes per transfer, in 1..=128.
    pub io_limit: u16,
    /// Enforce read-only use independent of hardware WP.
    pub read_only: bool,
    /// Acknowledge watchdog.
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's one-byte fallback when the page size is unknown.
    #[must_use]
    pub const fn new(base: Addr, chip: Chip) -> Self {
        Self {
            base,
            chip,
            page_size: 1,
            io_limit: MAX_IO as u16,
            read_only: false,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Geometry used by the controller.
    pub fn geometry(self) -> core::result::Result<Geometry, Invalid> {
        Geometry::new(self.chip, self.base, self.page_size, self.io_limit)
    }
}

/// State of the target and any interrupted program operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed, no transaction yet.
    Attached,
    /// Target acknowledged a read.
    Ready,
    /// A write was attempted, but its result is unconfirmed.
    Uncertain {
        /// First byte of the affected chunk.
        offset: u32,
        /// Number of bytes that may have changed.
        len: u16,
    },
    /// No outstanding write cycle.
    Stopped,
    /// Host adapter removed.
    Gone,
}

hw::staged! {
    State{
        Attached=>Attached,
        Ready=>Running,
        Uncertain=>Failed,
        Stopped=>Stopped,
        Gone=>Failed,
    }
}

/// EEPROM state independent of any particular I²C adapter.
pub struct Controller {
    cfg: Config,
    geometry: Geometry,
    state: State,
    completed: usize,
}

impl Controller {
    /// Validate the entire bank address span without accessing the bus.
    pub fn new(cfg: Config) -> Result<Self> {
        let geometry = cfg.geometry()?;
        Ok(Self {
            cfg,
            geometry,
            state: State::Attached,
            completed: 0,
        })
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Configuration used at attach.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Bytes read or verified in the most recent data request, excluding
    /// any partially completed chunk.
    #[must_use]
    pub const fn completed(&self) -> usize {
        self.completed
    }

    fn ready(&self) -> Result<()> {
        match self.state {
            State::Ready => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }

    fn observe<H: Diag + ?Sized>(&mut self, h: &H, result: Result<()>) -> Result<()> {
        if result == Err(Error::Gone) {
            lifecycle::enter(h, &mut self.state, State::Gone);
        }
        result
    }

    async fn read_chunk<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        h: &H,
        at: u32,
        chunk: Chunk,
        out: &mut [u8],
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Ready(at), self.cfg.timeouts.ready);
        let client = Client::new(chunk.target);
        loop {
            match client.write_read(bus, h, chunk.prefix(), out).await {
                Ok(()) => return wait.ready(Ok(())),
                Err(e) if e.bus_kind() == ErrorKind::NoAck => wait.not_yet_unread().await?,
                Err(e) => return Err(error::bus(e)),
            }
        }
    }

    /// Confirm the EEPROM is accessible. After cancellation or an error
    /// poll the affected bank and leave verification to the caller. No
    /// previous write is repeated.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
    ) -> Result<()> {
        let offset = match self.state {
            State::Gone => return Err(Error::Gone),
            State::Uncertain { offset, .. } => offset,
            _ => 0,
        };
        let chunk = self.geometry.chunk(offset, 1, false)?;
        let result = self.read_chunk(bus, h, offset, chunk, &mut [0]).await;
        self.observe(h, result)?;
        lifecycle::enter(h, &mut self.state, State::Ready);
        Ok(())
    }

    /// Read bytes without depending on automatic cross-bank rollover.
    pub async fn read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        offset: u32,
        out: &mut [u8],
    ) -> Result<()> {
        self.ready()?;
        self.completed = 0;
        self.geometry.check(offset, out.len())?;
        while self.completed < out.len() {
            let at = offset + self.completed as u32;
            let chunk = self.geometry.chunk(at, out.len() - self.completed, false)?;
            let end = self.completed + chunk.len;
            let result = self
                .read_chunk(bus, h, at, chunk, &mut out[self.completed..end])
                .await;
            self.observe(h, result)?;
            self.completed = end;
        }
        Ok(())
    }

    /// Program pages without crossing hardware page or bank boundaries.
    /// Wait for the write cycle and read each chunk back before advancing.
    /// A transport error after a write is never retried as a second write.
    pub async fn write<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        offset: u32,
        bytes: &[u8],
    ) -> Result<()> {
        self.ready()?;
        self.completed = 0;
        if self.cfg.read_only {
            return Err(Unsupported::ReadOnly.into());
        }
        self.geometry.check(offset, bytes.len())?;
        let mut data = [0; MAX_IO + 2];
        while self.completed < bytes.len() {
            let at = offset + self.completed as u32;
            let chunk = self
                .geometry
                .chunk(at, bytes.len() - self.completed, true)?;
            let end = self.completed + chunk.len;
            let n = chunk.prefix().len();
            data[..n].copy_from_slice(chunk.prefix());
            data[n..n + chunk.len].copy_from_slice(&bytes[self.completed..end]);
            self.state = State::Uncertain {
                offset: at,
                len: chunk.len as u16,
            };
            let result = Client::new(chunk.target)
                .send(bus, h, &data[..n + chunk.len])
                .await
                .map_err(error::bus);
            self.observe(h, result)?;
            let result = self
                .read_chunk(bus, h, at, chunk, &mut data[..chunk.len])
                .await;
            self.observe(h, result)?;
            for (i, byte) in data[..chunk.len].iter().enumerate() {
                if *byte != bytes[self.completed + i] {
                    return Err(Fault::Verify(at + i as u32).into());
                }
            }
            self.completed = end;
            self.state = State::Ready;
        }
        Ok(())
    }

    /// Confirm a possibly interrupted last write cycle before power-down.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Ok(());
        }
        if matches!(self.state, State::Uncertain { .. }) {
            self.start(bus, h).await?;
        }
        lifecycle::enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
