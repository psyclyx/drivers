//! Scripted SMCCC conduit with complete register capture.
#![forbid(unsafe_code)]
pub mod media;
use smccc::{Monitor, Registers};
use std::collections::VecDeque;
/// Replies in invocation order. Unscripted calls return NOT_SUPPORTED.
#[derive(Default)]
pub struct Model {
    /// Received input registers.
    pub calls: Vec<Registers>,
    /// Future replies and conduit faults.
    pub replies: VecDeque<Result<Registers, hw::Kind>>,
    gone: bool,
}
impl Model {
    /// Queue one reply with the given a0.
    pub fn status(&mut self, x0: u64) {
        self.replies.push_back(Ok([x0, 0, 0, 0, 0, 0, 0, 0]));
    }
    /// Disconnect the conduit permanently.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
}
impl Monitor for Model {
    type Error = hw::Kind;
    fn invoke(&mut self, r: Registers) -> Result<Registers, hw::Kind> {
        self.calls.push(r);
        if self.gone {
            return Err(hw::Kind::Gone);
        }
        self.replies
            .pop_front()
            .unwrap_or(Ok([u64::MAX, 0, 0, 0, 0, 0, 0, 0]))
    }
}

use hw::{Kind, Mmio};
use sim::Sim;
hw::regs! {
    /// Simulation conduit only.
    pub map CONDUIT{
        /// Publish the input frame and any extended arguments.
        ENTER:u32=0;
        /// Transport completion independent of the service result.
        COMPLETE:u32=4,unordered;
    }
}
/// A simulated service model exposing a complete monitor transition.
pub trait Endpoint: sim::Device {
    /// Set the register frame before writing [`ENTER`].
    fn input(&mut self, frame: Registers);
    /// Capture result registers after [`COMPLETE`].
    fn output(&self) -> Registers;
}
/// SMC adapter using the simulator's DMA-visible boundary.
pub struct Conduit<'a, M, D> {
    sim: &'a Sim<D>,
    view: M,
}
impl<'a, M, D> Conduit<'a, M, D> {
    /// Attach a probe-compatible register view.
    pub const fn new(sim: &'a Sim<D>, view: M) -> Self {
        Self { sim, view }
    }
}
impl<M: Mmio, D: Endpoint> Monitor for Conduit<'_, M, D> {
    type Error = Kind;
    fn invoke(&mut self, r: Registers) -> Result<Registers, Kind> {
        self.sim.with_device(|d, _| d.input(r));
        self.view.write(ENTER, r[0] as u32);
        if self.view.read(COMPLETE) != 1 {
            return Err(Kind::Gone);
        }
        Ok(self.sim.with_device(|d, _| d.output()))
    }
}
