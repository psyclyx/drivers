//! Counter snapshots and stable split timestamps. Linux
//! `__cam_tfe_csid_read_timestamp` retries a changing high word.
//! The QTimer runs at 19.2 MHz.

use crate::{Controller, Error, Invalid, Path, Result, Wait, ctrl::read, regs as r};
use hw::{Diag, Instant, Mmio, Reg, Sleep, wait::Paced};

/// Which frame strobe captured the timestamp.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mark {
    /// Current start of frame.
    Sof,
    /// Prior start of frame.
    PreviousSof,
    /// Current end of frame.
    Eof,
    /// Prior end of frame.
    PreviousEof,
}
impl Mark {
    /// Low and high words in the requested path.
    #[must_use]
    pub const fn words(self, p: Path) -> [Reg<u32>; 2] {
        let (lo, hi) = match self {
            Self::Sof => (r::PATH_SOF_LO, r::PATH_SOF_HI),
            Self::PreviousSof => (r::PATH_PREV_SOF_LO, r::PATH_PREV_SOF_HI),
            Self::Eof => (r::PATH_EOF_LO, r::PATH_EOF_HI),
            Self::PreviousEof => (r::PATH_PREV_EOF_LO, r::PATH_PREV_EOF_HI),
        };
        [p.reg(lo), p.reg(hi)]
    }
}

/// Raw QTimer tick count.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Timestamp(pub u64);
impl Timestamp {
    /// Convert to nanoseconds with a wide intermediate.
    #[must_use]
    pub fn nanos(self) -> Option<u64> {
        u64::try_from(u128::from(self.0) * 625 / 12).ok()
    }
    /// Project a later timestamp onto a local clock using a caller
    /// supplied correlation. Reject wrap and clock reversal.
    #[must_use]
    pub fn correlate(self, base: Self, local: Instant) -> Option<Instant> {
        let ns = Self(self.0.checked_sub(base.0)?).nanos()?;
        local.as_nanos().checked_add(ns).map(Instant::from_nanos)
    }
}

/// Receiver statistics. Independent hardware counters may change
/// between reads.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Counters {
    /// Receiver packets.
    pub packets: u32,
    /// ECC register.
    pub ecc: u32,
    /// CRC errors.
    pub crc: u32,
}

impl<M: Mmio> Controller<M> {
    /// Read packet counters. All-ones counter values are legal, so
    /// confirm presence with a dedicated version read at the end.
    pub fn counters<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Counters> {
        self.live()?;
        let stats = Counters {
            packets: self.regs.read(r::RX_TOTAL),
            ecc: self.regs.read(r::RX_ECC),
            crc: self.regs.read(r::RX_CRC),
        };
        read(&self.regs, r::HW_VERSION).map_err(|e| self.fail(h, e))?;
        Ok(stats)
    }

    /// Raw byte counts for the ping and pong buffers on an RDI.
    pub fn byte_counts<H: Diag + ?Sized>(&mut self, h: &H, p: Path) -> Result<[u32; 2]> {
        self.live()?;
        if p == Path::Ipp {
            return Err(Invalid::Route(0).into());
        }
        self.plan.program(p)?;
        let index = p as usize - 1;
        let vals = [
            self.regs.read(r::RDI_BYTES_PING.at(index, 0x100)),
            self.regs.read(r::RDI_BYTES_PONG.at(index, 0x100)),
        ];
        read(&self.regs, r::HW_VERSION).map_err(|e| self.fail(h, e))?;
        Ok(vals)
    }

    /// Read a stable strobe timestamp, or time out if the high word
    /// keeps changing. A torn read does not invalidate the active path.
    pub async fn timestamp<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: Path,
        mark: Mark,
    ) -> Result<Timestamp> {
        self.live()?;
        self.plan.program(p)?;
        let [lo, hi] = mark.words(p);
        let mut wait = Paced::start(h, Wait::Timestamp(p as u8), self.cfg.timeouts.timestamp);
        loop {
            let first = self.regs.read(hi);
            let low = self.regs.read(lo);
            let last = self.regs.read(hi);
            if read(&self.regs, r::HW_VERSION).is_err() {
                return Err(self.fail(h, Error::Gone));
            }
            if first == last {
                return wait.ready(Ok(Timestamp((u64::from(first) << 32) | u64::from(low))));
            }
            wait.not_yet(last).await?;
        }
    }
}
