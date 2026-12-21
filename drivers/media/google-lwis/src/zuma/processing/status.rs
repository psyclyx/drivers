//! Completion and fault accounting across independently delivered banks.
//! Linux bit definitions live in the LWIS `isp_fe.h`, `gse.h` and
//! `gtnr_{align,merge}.h` event headers.

use super::{MAX, Stage};
use crate::{Fault, Result};

/// Sticky raw evidence and the remaining agreement for one bank.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Status {
    /// All observed source flags.
    pub events: u32,
    /// Hardware overflow indications, including a lost source.
    pub overflow: u32,
    /// Source flags seen more than once while this frame was active.
    pub repeated: u32,
    /// Required indications still outstanding.
    pub missing: u32,
    /// Fatal source flags.
    pub faults: u32,
    /// Ambiguous completion or fault indications.
    pub lost: u32,
}

#[derive(Debug, Clone, Copy, Default)]
pub(super) struct Rule {
    pub(super) required: u32,
    pub(super) fatal: u32,
    unique: u32,
}
impl Rule {
    const fn new(required: u32, fatal: u32, extra: u32) -> Self {
        Self {
            required,
            fatal,
            unique: required | extra,
        }
    }
    const fn faults(fatal: u32) -> Self {
        Self::new(0, fatal, 0)
    }

    // The command interrupt is a completion only under the caller's
    // agreement to put one IRQ command last. ALMOST_EMPTY is advisory.
    const fn progress(command: bool, abort: bool) -> Self {
        Self::new((command && !abort) as u32, 0, 0)
    }
    const fn reset(required: bool, abort: bool) -> Self {
        if abort {
            // Both SW_RESET_DONE and INPUT_FLUSH_DONE, when selected.
            Self::new(if required { 3 } else { 0 }, 0x18, 0)
        } else {
            // Unexpected reset, flush or APB/AXI gatekeeper error.
            Self::faults(0x1b)
        }
    }
}

impl Stage {
    pub(super) fn rule(self, index: usize, abort: bool) -> Rule {
        let end = |batch: bool| 2 | if batch { 4 } else { 0 };
        match (self, index) {
            // Bayer FC signals EOF, or both ABORT_DMA_CMPLT and ABORT_DONE.
            // A late configuration and all FC and bus errors are fatal.
            (Self::Bayer { .. }, 0) if abort => Rule::new(0x30, 0x7c0, 8),
            (Self::Bayer { .. }, 0) => Rule::new(2, 0x7f8, 1),
            // LMP_ERROR and LMP_BUS_ERROR are separate flags. SOF sits
            // above BUS_ERROR in this bank and must be unique per frame.
            (Self::Bayer { .. }, 1) if abort => Rule::faults(0x1000_0008),
            (Self::Bayer { front, outputs }, 1) => {
                Rule::new(end(front.batch) | outputs.0, 0x1000_0008, 1 << 29)
            }
            // PDAF FC reports only faults. LMP carries both abort flags.
            (Self::Phase(_), 0) | (Self::Align { .. }, 2) => Rule::faults(3),
            (Self::Phase(_), 1) if abort => Rule::new(0xc0, 0x300, 0x20),
            (Self::Phase(front), 1) => Rule::new(end(front.batch), 0x3e0, 1),

            // FE and GSE have identical progress, error and reset logic.
            (Self::Bayer { front, .. } | Self::Phase(front), i)
                if front.diagnostics && i == self.count() - 1 =>
            {
                Rule::faults(0xfff)
            }
            (Self::Bayer { .. } | Self::Phase(_) | Self::Gse { .. }, 2) => {
                Rule::progress(self.command(), abort)
            }
            (Self::Bayer { .. } | Self::Phase(_) | Self::Gse { .. }, 3)
            | (Self::Merge { .. }, 1) => Rule::faults(0x1f),
            (Self::Bayer { .. } | Self::Phase(_) | Self::Gse { .. }, 4) => {
                Rule::reset(self.command(), abort)
            }

            // ALL_FRAME_DONE ends a job. PER_FRAME_DONE can repeat.
            // RDMA_ERR through ACTIVE_APB_WR_IN_MASK_CYCLE fail closed.
            (Self::Gse { .. }, 0) if abort => Rule::faults(0x1fff_f800),
            (Self::Gse { outputs, .. }, 0) => Rule::new((1 << 7) | outputs.0, 0x1fff_f800, 1 << 6),
            (Self::Gse { .. }, 1) => Rule::faults(0x1fff),
            (Self::Gse { .. }, 5) => Rule::reset(true, abort),
            (Self::Gse { .. }, 6) => Rule::faults(0x1ff),

            (Self::Align { outputs, .. }, 0) => Rule::new(outputs.0, 0, 0),
            (Self::Align { .. }, 1) => Rule::faults(1),

            // Merge needs FRAME_END and optional C_LOADER_END. The
            // queue PRELOAD_FLUSH marker alone is informational.
            (Self::Merge { loader, .. }, 0) => {
                Rule::new(2 | (u32::from(loader) << 4), 0x3fff_fc00, 1)
            }
            (Self::Merge { .. }, 2) => Rule::faults(5),
            _ => Rule::default(),
        }
    }
}

impl Status {
    pub(super) const fn apply(&mut self, rule: Rule, events: u32, overflow: u32) {
        self.repeated |= self.events & events;
        self.events |= events;
        self.overflow |= overflow;
        self.missing = rule.required & !self.events;
        self.faults = self.events & rule.fatal;
        self.lost = self.overflow & (rule.unique | rule.fatal) | (self.repeated & rule.unique);
    }

    fn check(self, bank: usize) -> Result<()> {
        if self.faults | self.lost == 0 {
            return Ok(());
        }
        Err(Fault::Processing {
            bank,
            causes: self.faults,
            lost: self.lost,
        }
        .into())
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub(super) struct Report([Status; MAX]);
impl Report {
    pub(super) fn new(stage: Stage, abort: bool) -> Self {
        let mut report = Self::default();
        for (i, r) in report.0.iter_mut().take(stage.count()).enumerate() {
            r.apply(stage.rule(i, abort), 0, 0);
        }
        report
    }
    pub(super) fn bank(&self, i: usize) -> Status {
        self.0[i]
    }
    pub(super) fn waiting(&self) -> u32 {
        self.0
            .iter()
            .enumerate()
            .fold(0, |mask, (i, r)| mask | (u32::from(r.missing != 0) << i))
    }
    pub(super) fn accumulate(
        &mut self,
        stage: Stage,
        abort: bool,
        banks: &[[u32; 2]; MAX],
    ) -> Result<bool> {
        // Preserve diagnostics from all faulted banks before reporting
        // the first one, even when frame end arrived in the same sample.
        for (i, &[events, overflow]) in banks.iter().take(stage.count()).enumerate() {
            self.0[i].apply(stage.rule(i, abort), events, overflow);
        }
        for (i, r) in self.0.iter().enumerate() {
            r.check(i)?;
        }
        Ok(self.waiting() == 0)
    }
}
