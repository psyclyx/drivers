//! The bus halt of holi: the GX side through `RBBM_GPR0_CNTL`, then new
//! requests and finally all traffic through `GBIF_HALT`.
//!
//! Every request stays until the driver takes it back. Nothing but the loss
//! of its power domain clears one: not even a soft reset, which is the
//! pessimistic reading where the sources are silent.

use hw::Instant;
use std::time::Duration;

/// One request and when it completes.
#[derive(Clone, Copy, Debug, Default)]
struct Step {
    requested: Option<Instant>,
    done: bool,
}
impl Step {
    fn request(&mut self, on: bool, at: Instant) {
        if !on {
            *self = Self::default();
        } else if self.requested.is_none() {
            self.requested = Some(at);
        }
    }
}

#[derive(Debug, Default)]
pub(crate) struct Halt {
    gx: Step,
    client: Step,
    arb: Step,
    /// `RBBM_GBIF_HALT`: blocks, never acknowledges.
    pub(crate) wrong: bool,
    pub(crate) gpr0: u32,
    pub(crate) gbif: u32,
    /// The arbiter drained while the GX side was halted.
    drained: bool,
}

/// The value Linux writes (`GPR0_GBIF_HALT_REQUEST`): all four bits.
const GPR0_HALT: u32 = 0x1e0;

impl Halt {
    pub(crate) fn write_gpr0(&mut self, value: u32, at: Instant) {
        self.gpr0 = value;
        let all = value & GPR0_HALT == GPR0_HALT;
        self.gx.request(all, at);
        self.drained &= all;
    }
    /// Returns `false` if the step before had not finished.
    pub(crate) fn write_gbif(&mut self, value: u32, at: Instant) -> bool {
        self.gbif = value;
        let ready = value == 0
            || (value & 1 != 0 && self.gx.done)
            || (value & 2 != 0 && self.gx.done && self.client.done);
        // The arbiter halt replaces the client halt and keeps its effect.
        self.client.request(value & 3 != 0, at);
        self.arb.request(value & 2 != 0, at);
        ready
    }
    /// Complete what has had time to drain.
    pub(crate) fn settle(&mut self, now: Instant, takes: Duration, held: bool) {
        for step in [&mut self.gx, &mut self.client, &mut self.arb] {
            if step.requested.is_some_and(|at| now >= at + takes) && !held {
                step.done = true;
            }
        }
        self.drained |= self.gx.done && self.arb.done;
    }
    pub(crate) fn blocks(&self) -> bool {
        self.wrong || self.gpr0 & GPR0_HALT != 0 || self.gbif & 3 != 0
    }
    /// Has everything drained, with the GX side still shut?
    pub(crate) const fn drained(&self) -> bool {
        self.drained
    }
    /// `RBBM_VBIF_GX_RESET_STATUS`.
    pub(crate) const fn gx_ack(&self) -> u32 {
        if self.gx.done { 0xf0 } else { 0 }
    }
    /// `GBIF_HALT_ACK`.
    pub(crate) const fn gbif_ack(&self) -> u32 {
        (if self.gbif & 1 != 0 && self.client.done {
            1
        } else {
            0
        }) | (if self.gbif & 2 != 0 && self.arb.done {
            2
        } else {
            0
        })
    }
    pub(crate) fn gx_lost(&mut self) {
        self.gx = Step::default();
        self.gpr0 = 0;
        self.wrong = false;
        self.drained = false;
    }
}
