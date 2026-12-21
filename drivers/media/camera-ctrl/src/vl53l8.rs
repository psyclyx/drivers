//! ST VL53L8 SPI identification and range result acquisition.
//!
//! Linux `lwis_spi.c` supplies the two-byte command framing. ST DS14161
//! section 5 specifies the wire timings. The public VL53L8CX ULD 2.0.0
//! `is_alive`, `check_data_ready` and `get_ranging_data` define the
//! identity and the compatible result format. See the source references
//! and notices in the crate README.
//!
//! Only use with a known endpoint. The caller owns initialization,
//! ranging and power. This owner writes only the page selector, including
//! when retrying a release. Serialize it with all other page users.

mod frame;
#[cfg(kani)]
mod proofs;
pub use frame::{Fields, Frame, Grid, Hit, Layout, Motion, TargetStatus, Zone};

use crate::{
    Addressing, Bus, Config, Error, Fault, Gate, Invalid, Register, Result, State, Unsupported,
    Wait, Width, io::Window,
};
use hw::{Bound, Diag, Sleep, lifecycle::enter, wait::Paced};
use spi::Client;

const PAGE: Register = Register::new(0x7fff, Width::U8);
const IDS: Gate = Gate {
    enable: PAGE.set(0),
    release: PAGE.set(2),
};
const STATUS: Register = Register::new(0, Width::U32);

fn identity(device: u32, revision: u32) -> Result<()> {
    if device != 0xf0 {
        return Err(Fault::Identity {
            expected: 0xf0,
            observed: device,
        }
        .into());
    }
    if revision != 0x0c {
        return Err(Unsupported::RangeRevision(revision as u8).into());
    }
    Ok(())
}

// ST vl53l8cx_check_data_ready. Give an explicit device error precedence
// even if a broken response happens to have the ready bits set too.
fn status(word: u32) -> Result<[u8; 4]> {
    let bytes = word.to_be_bytes();
    if bytes[3] & 0x80 != 0 {
        return Err(Fault::RangeStatus(bytes[2]).into());
    }
    Ok(bytes)
}

fn ready(word: u32, previous: Option<u8>) -> Result<Option<u8>> {
    let [count, state, flags, status] = status(word)?;
    let fresh = count != 255 && Some(count) != previous;
    Ok((fresh && state == 5 && flags & 5 == 5 && status & 0x10 != 0).then_some(count))
}

/// Exclusive reader for one already configured range sensor.
pub struct Controller {
    device: crate::Controller<Client>,
    layout: Layout,
    last: Option<u8>,
}

impl Controller {
    /// Validate the client and payload limit without bus access.
    /// DS14161 section 5 requires mode 3 and at most 3 MHz. One transaction
    /// must hold at least four data bytes after the command.
    pub fn new(client: Client, read_limit: u16, layout: Layout) -> Result<Self> {
        if client.mode != spi::Mode::Mode3 || client.max_hz > 3_000_000 {
            return Err(Invalid::Target.into());
        }
        let mut cfg = Config::new(client, Width::U16, Width::U8);
        cfg.read_limit = read_limit;
        cfg.write_limit = 1;
        cfg.readable(STATUS)?;
        cfg.access(0, layout.bytes(), Addressing::Linear, false)?;
        Ok(Self {
            device: crate::Controller::new(cfg)?,
            layout,
            last: None,
        })
    }

    /// Current control state. `Ready` indicates a successful ID check.
    #[must_use]
    pub const fn state(&self) -> State {
        self.device.state()
    }

    /// A return to the result page is outstanding.
    #[must_use]
    pub const fn page_pending(&self) -> bool {
        self.device.held()
    }

    /// Last accepted stream count, cleared on successful stop.
    #[must_use]
    pub const fn last(&self) -> Option<u8> {
        self.last
    }

    /// Expected result format. The caller arranges this configuration.
    #[must_use]
    pub const fn layout(&self) -> Layout {
        self.layout
    }

    /// Check the device and revision and return to result page two.
    /// Recover the adapter before retrying an interrupted operation.
    /// A retry preserves the last confirmed stream count.
    pub async fn start<B: Bus<Client> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let d = &mut self.device;
        if d.state() == State::Gone {
            return Err(Error::Gone);
        }
        d.applying(h);
        d.cleanup(b, h).await?;
        let target = d.cfg.target;
        let result = async {
            d.open(b, h, target, IDS).await?;
            let id = d.sample(b, h, target, d.cfg.reg(0)).await?;
            let revision = d.sample(b, h, target, d.cfg.reg(1)).await?;
            identity(id, revision)
        }
        .await;
        d.finish(b, h, State::Ready, result).await
    }

    /// Wait for a fresh stream count and borrow one validated result.
    /// A zero deadline samples once, useful in a data-ready worker.
    /// The bound is for readiness. Each adapter message has its own
    /// bound. Supply at least [Layout::bytes] bytes.
    ///
    /// A timeout, invalid frame or device status leaves the owner ready
    /// for another read. Discard the buffer on any error. After a bus
    /// failure or cancellation in flight, recover the adapter and call
    /// [Self::start]. Only a fully accepted frame advances [Self::last].
    pub async fn read<'a, B: Bus<Client> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        bound: Bound,
        buffer: &'a mut [u8],
    ) -> Result<Frame<'a>> {
        let d = &mut self.device;
        d.usable()?;
        if !bound.is_paced() {
            return Err(Invalid::Interval.into());
        }
        let n = self.layout.bytes();
        let out = buffer.get_mut(..n).ok_or(Invalid::Buffers {
            output: n,
            scratch: 0,
        })?;
        let target = d.cfg.target;
        let mut wait = Paced::start(h, Wait::Value(STATUS.offset), bound);
        let count = loop {
            d.applying(h);
            let word = d
                .sample(b, h, target, STATUS)
                .await
                .map_err(|e| d.fail(h, e))?;
            enter(h, &mut d.state, State::Ready);
            if let Some(count) = ready(word, self.last)? {
                break wait.ready(count);
            }
            wait.not_yet(word).await?;
        };
        d.applying(h);
        let window = Window {
            target,
            offset: 0,
            addressing: Addressing::Linear,
        };
        d.read_batch(b, h, window, out)
            .await
            .map_err(|e| d.fail(h, e))?;
        // If a new frame arrived between the first byte and the header
        // ID, both IDs can belong to the new frame. Check the count
        // again without requiring ready flags to persist after readout.
        let end = d
            .sample(b, h, target, STATUS)
            .await
            .map_err(|e| d.fail(h, e))?;
        enter(h, &mut d.state, State::Ready);
        let frame = Frame::parse(self.layout, out)?;
        if count != frame.stream_count() || status(end)?[0] != count {
            return Err(Fault::RangeFrame.into());
        }
        self.last = Some(count);
        Ok(frame)
    }

    /// Retry any interrupted page release and discard the stream count.
    /// This leaves emitter and acquisition control with the platform.
    pub async fn stop<B: Bus<Client> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.device.stop(b, h).await?;
        self.last = None;
        Ok(())
    }
}
