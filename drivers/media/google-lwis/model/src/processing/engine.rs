//! Native event progress independent of the driver's retirement tests.
use super::{Ctx, Error, Fault, Model, Stage};

#[derive(Debug, Clone, Copy)]
pub(super) enum Phase {
    Fetch,
    Transfer,
    End,
    Flush,
    Reset,
}

impl Model {
    fn fail(&mut self, error: Error, command: bool) {
        self.error = Some(error);
        match self.cfg.stage {
            Stage::Bayer { .. } | Stage::Phase(_) | Stage::Gse { .. } if command => {
                self.latch(3, 1);
            }
            Stage::Bayer { .. } => self.latch(1, 1 << 28),
            Stage::Phase(_) => self.latch(1, 1 << 9),
            Stage::Gse { .. } => self.latch(0, 1 << 11),
            Stage::Align { .. } => self.latch(2, 1),
            Stage::Merge { .. } => self.latch(0, if command { 1 << 11 } else { 1 << 16 }),
        }
    }
    pub(super) fn launch(&mut self, cx: &mut Ctx, abort: bool) {
        self.next = None;
        if self.busy && !abort {
            self.fail(Error::Busy, false);
            return;
        }
        self.busy = true;
        self.error = None;
        let next = if abort {
            match self.cfg.stage {
                Stage::Bayer { .. } => self.latch(0, 1 << 3),
                Stage::Phase(_) => self.latch(1, 1 << 5),
                Stage::Gse { .. } => {}
                Stage::Align { .. } | Stage::Merge { .. } => {
                    self.fail(Error::Config, false);
                    return;
                }
            }
            Phase::Flush
        } else {
            match self.cfg.stage {
                Stage::Bayer { .. } => {
                    self.latch(0, 1);
                    self.latch(1, 1 << 29);
                }
                Stage::Phase(_) => self.latch(1, 1),
                Stage::Gse { .. } => self.latch(0, (1 << 6) | (1 << 8)),
                Stage::Merge { .. } => self.latch(0, 1),
                Stage::Align { .. } => {}
            }
            if self.fault == Some(Fault::Stall) {
                return;
            }
            Phase::Fetch
        };
        let at = cx.now().saturating_add(self.cfg.delay);
        self.next = Some((at, next));
        cx.wake_at(at);
    }

    fn programmed(&mut self) {
        let stage = self.cfg.stage;
        if stage.command() && !matches!(stage, Stage::Merge { .. }) {
            // Final command reached and the command FIFO is almost empty.
            self.latch(2, 3);
        }
        match stage {
            Stage::Bayer { .. } => {
                self.latch(0, 1 << 2);
                self.latch(1, 1);
            }
            Stage::Phase(_) => self.latch(1, 1 << 4),
            Stage::Gse { .. } => self.latch(0, 1 << 10),
            Stage::Merge { loader, .. } => self.latch(0, (1 << 3) | (u32::from(loader) << 4)),
            Stage::Align { .. } => {}
        }
    }
    fn transferred(&mut self) {
        match self.cfg.stage {
            Stage::Bayer { outputs, .. } => self.latch(1, outputs.0),
            Stage::Phase(_) => self.latch(1, 1 << 3),
            Stage::Gse { outputs, .. } => self.latch(0, outputs.0 | (1 << 9)),
            Stage::Align { .. } | Stage::Merge { .. } => {}
        }
    }
    fn complete(&mut self) {
        match self.cfg.stage {
            Stage::Bayer { front, .. } | Stage::Phase(front) => {
                if matches!(self.cfg.stage, Stage::Bayer { .. }) {
                    self.latch(0, 2);
                }
                self.latch(1, 2 | (u32::from(front.batch) << 2));
            }
            Stage::Gse { .. } => self.latch(0, 1 << 7),
            Stage::Align { outputs, .. } => self.latch(0, outputs.0),
            Stage::Merge { .. } => self.latch(0, 2),
        }
        self.busy = false;
    }
    fn stopping(&mut self, reset: bool) {
        let shift = u32::from(reset);
        let flag = if reset { 1 } else { 2 };
        if self.cfg.stage.command() {
            self.latch(4, flag);
        }
        match self.cfg.stage {
            Stage::Bayer { .. } => self.latch(0, 1 << (4 + shift)),
            Stage::Phase(_) => self.latch(1, 1 << (6 + shift)),
            Stage::Gse { .. } => self.latch(5, flag),
            Stage::Align { .. } | Stage::Merge { .. } => {}
        }
        self.busy = !reset;
    }
    pub(super) fn advance(&mut self, cx: &mut Ctx, phase: Phase) -> Option<Phase> {
        match phase {
            Phase::Fetch => {
                if let Err(e) = self.fetch(cx) {
                    self.fail(e, true);
                    return None;
                }
                self.programmed();
                Some(Phase::Transfer)
            }
            Phase::Transfer => {
                if let Err(e) = self.transfer(cx) {
                    self.fail(e, false);
                    return None;
                }
                self.transferred();
                (self.fault != Some(Fault::StallEnd)).then_some(Phase::End)
            }
            Phase::End => {
                self.complete();
                None
            }
            Phase::Flush => {
                self.stopping(false);
                (self.fault != Some(Fault::StallAbort)).then_some(Phase::Reset)
            }
            Phase::Reset => {
                self.stopping(true);
                None
            }
        }
    }
}
