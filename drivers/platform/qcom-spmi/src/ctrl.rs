//! Arbiter v5 channel selection and PIO. linux: spmi-pmic-arb.c.
use crate::{
    Error, Fault, Invalid, Result, Unsupported, Wait,
    regs::{
        APID_MAP, OWNERSHIP_TABLE, PMIC_ARB_CMD, PMIC_ARB_RDATA0, PMIC_ARB_RDATA1, PMIC_ARB_STATUS,
        PMIC_ARB_VERSION, PMIC_ARB_WDATA0, PMIC_ARB_WDATA1,
    },
    wire::{self, CHANNELS, Entry},
};
use core::time::Duration;
use hw::{Bound, Diag, Field, Mmio, Reg, Sleep, lifecycle::enter, wait};
use spmi::{Data, Peripheral, Spmi};

/// Independent mappings from reg-names.
#[derive(Clone, Copy)]
pub struct Windows<M> {
    /// Version and APID table.
    pub core: M,
    /// Read/write channels.
    pub chnls: M,
    /// Observer channels.
    pub obsrvr: M,
    /// PIC group summary.
    pub intr: M,
    /// Ownership.
    pub cnfg: M,
}
/// Command timeout.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Maximum wait per command.
    pub done: Bound,
}
impl Timeouts {
    /// PMIC_ARB_TIMEOUT_US, 1 µs polling.
    pub const LINUX: Self = Self {
        done: Bound::new(Duration::from_micros(1000), Duration::from_micros(1)),
    };
}
/// Topology, from the DT resources.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Execution environment, qcom,ee.
    pub ee: u8,
    /// Number of APID mappings in core.
    pub channels: u16,
    /// Transfer bounds.
    pub timeouts: Timeouts,
}
impl Config {
    /// Holi with the full 0x1100 core window.
    pub const HOLI: Self = Self {
        ee: 0,
        channels: 512,
        timeouts: Timeouts::LINUX,
    };
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No registers read.
    Attached,
    /// Discovering channels.
    Starting,
    /// Ready for commands.
    Running,
    /// Software quiesced.
    Stopped,
    /// Discovery failed or a command timed out.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// An exclusive adapter and its local APID cache.
pub struct Controller<M> {
    pub(crate) regs: Windows<M>,
    pub(crate) cfg: Config,
    pub(crate) routes: [Option<Entry>; CHANNELS],
    // A partially programmed source must keep its APID reserved. Only
    // armed sources are safe to publish to a hard IRQ handler.
    pub(crate) reserved: [u8; CHANNELS],
    pub(crate) armed: [u8; CHANNELS],
    pub(crate) generation: u64,
    pub(crate) ack: Option<(u16, u8)>,
    pending: Option<(u16, bool)>,
    state: State,
}
#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

impl<M: Mmio> Controller<M> {
    /// No hardware access. Store this in caller-provided controller storage.
    pub const fn new(regs: Windows<M>, cfg: Config) -> Self {
        Self {
            regs,
            cfg,
            routes: [None; CHANNELS],
            reserved: [0; CHANNELS],
            armed: [0; CHANNELS],
            generation: 0,
            ack: None,
            pending: None,
            state: State::Attached,
        }
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Re-read the firmware channels. No PMIC reset.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.pending.is_some()
            || self.state == State::Running
            || self.reserved.iter().any(|&b| b != 0)
        {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Starting);
        let result = self.discover();
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    fn discover(&mut self) -> Result<()> {
        if self.cfg.ee >= 8 || self.cfg.channels == 0 || usize::from(self.cfg.channels) > CHANNELS {
            return Err(Error::Invalid(Invalid::Config));
        }
        let version = read(&self.regs.core, PMIC_ARB_VERSION)?;
        if !(0x5000_0000..0x7000_0000).contains(&version) {
            return Err(Error::Unsupported(Unsupported::Version(version)));
        }
        for (i, entry) in self.routes[..usize::from(self.cfg.channels)]
            .iter_mut()
            .enumerate()
        {
            let map = read(&self.regs.core, APID_MAP.at(i, 4))?;
            *entry = if map == 0 {
                None
            } else {
                Entry::decode(map, read(&self.regs.cnfg, OWNERSHIP_TABLE.at(i, 4))?)
            };
        }
        Ok(())
    }
    pub(crate) fn ready(&self) -> Result<()> {
        if self.state != State::Running || self.pending.is_some() {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(())
    }
    /// Resolve a peripheral. The local writer wins over an earlier
    /// read-only mapping. IRQ ownership is checked independently.
    /// linux: pmic_arb_read_apid_map_v5, pmic_arb_offset_v5.
    pub(crate) fn route(&self, page: Peripheral, write: bool, irq: bool) -> Result<u16> {
        self.ready()?;
        let mut first = None;
        let mut own = None;
        for (i, v) in self.routes[..usize::from(self.cfg.channels)]
            .iter()
            .enumerate()
        {
            let Some(v) = v else { continue };
            if v.page != page {
                continue;
            }
            first.get_or_insert(i as u16);
            if v.owner == self.cfg.ee && (!irq || v.irq) {
                own = Some(i as u16);
            }
        }
        match (own, first) {
            (Some(i), _) => Ok(i),
            (_, Some(i)) if !write && !irq => Ok(i),
            (_, Some(_)) => Err(Error::Unsupported(Unsupported::Owner(page.id()))),
            _ => Err(Error::Unsupported(Unsupported::Peripheral(page.id()))),
        }
    }
    /// The channel that a write to this peripheral would use, for a caller
    /// that has only some of them mapped.
    pub fn writer(&self, page: Peripheral) -> Result<u16> {
        self.route(page, true, false)
    }
    /// Release after disabling owned IRQ lines.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.pending.is_some() || self.reserved.iter().any(|&b| b != 0) {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    fn channel(&self, apid: u16, reading: bool) -> hw::Window<&M> {
        let m = if reading {
            &self.regs.obsrvr
        } else {
            &self.regs.chnls
        };
        m.window(wire::offset(apid, self.cfg.ee, reading))
    }
    async fn done(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let (apid, reading) = self.pending.ok_or(Error::Invalid(Invalid::State))?;
        let result = wait::bit(
            h,
            Wait::Done,
            &self.channel(apid, reading),
            PMIC_ARB_STATUS,
            Field::<u32>::bit(0),
            true,
            self.cfg.timeouts.done,
        )
        .await;
        let status = match result {
            Err(e) => {
                enter(h, &mut self.state, State::Failed);
                return Err(e.into());
            }
            Ok(status) => status,
        };
        self.pending = None;
        // A cancelled PMIC latch clear completes here even when the
        // waiter is recover(). Never clear it twice and lose a new edge.
        if let Some((page, mask)) = self.ack.take()
            && status & 0x0e == 0
        {
            self.armed[usize::from(page)] |= mask;
        }
        if status & 4 != 0 {
            Err(Error::Device(Fault::Denied))
        } else if status & 2 != 0 {
            Err(Error::Device(Fault::Failure))
        } else if status & 8 != 0 {
            Err(Error::Device(Fault::Dropped))
        } else {
            Ok(())
        }
    }
    /// Finish a cancelled or timed-out operation without issuing a new
    /// command. A completed bus fault is returned with the bus reusable.
    pub async fn recover(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let r = self.done(h).await;
        if self.pending.is_none() && !matches!(r, Err(Error::Invalid(_))) {
            enter(h, &mut self.state, State::Running);
        }
        r
    }
}
impl<M: Mmio> Spmi for Controller<M> {
    type Error = Error;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        page: Peripheral,
        reg: u8,
        data: Data<'_>,
    ) -> Result<()> {
        let len = data.len();
        if !spmi::fits(reg, len) {
            return Err(Error::Invalid(Invalid::Transfer));
        }
        let reading = matches!(data, Data::Read(_));
        let apid = self.route(page, !reading, false)?;
        self.pending = Some((apid, reading));
        let m = self.channel(apid, reading);
        if let Data::Write(buf) = data {
            let mut out = [0; 8];
            out[..len].copy_from_slice(buf);
            let raw = u64::from_le_bytes(out);
            m.write(PMIC_ARB_WDATA0, raw as u32);
            if len > 4 {
                m.write(PMIC_ARB_WDATA1, (raw >> 32) as u32);
            }
        }
        m.write(PMIC_ARB_CMD, wire::command(reading, reg, len));
        self.done(h).await?;
        if let Data::Read(buf) = data {
            let m = self.channel(apid, true);
            let first = m.read(PMIC_ARB_RDATA0);
            let last = if len > 4 { m.read(PMIC_ARB_RDATA1) } else { 0 };
            if first == u32::MAX || last == u32::MAX {
                read(&m, PMIC_ARB_STATUS)?;
            }
            let bytes = (u64::from(first) | (u64::from(last) << 32)).to_le_bytes();
            buf.copy_from_slice(&bytes[..len]);
        }
        Ok(())
    }
}
