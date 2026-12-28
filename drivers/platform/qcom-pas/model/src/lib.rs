//! Stateful PAS monitor, vote and sideband peers.
//! The monitor checks published byte ranges and ownership-list contents
//! from the simulator's device view. It does not implement cryptography.
#![forbid(unsafe_code)]
mod firmware;
pub mod imem;
pub mod spss;
mod votes;
use core::time::Duration;
pub use firmware::Firmware;
use hw::{BusAddr, Hal, Kind, wait::delay};
use mdt::Plan;
use qcom_pas::{Sideband, Signals};
use scm::{
    Command, Reply, Request, Scm,
    memory::{HLOS, RW, RWX, Region},
    service::{self, Pas},
};
use sim::{Device, Presence, Sim};
use std::collections::VecDeque;
pub use votes::{ClockModel, Power, RailModel};
/// Accepted operation states.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Awaiting signed metadata.
    Idle,
    /// Monitor owns the boot context.
    Loading,
    /// Image validated.
    Started,
}
/// Inject a response on the next matching command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Reject without accepting a new operation.
    Reject(u64),
    /// Remove the service before acceptance.
    Gone,
    /// Apply the operation but lose the service reply.
    Lost,
}
pub use scm_model::Assignment;
/// PAS firmware capability and simulated SCM latency.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Firmware supports this PAS identifier.
    pub supported: bool,
    /// Time before accepting each call.
    pub latency: Duration,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            supported: true,
            latency: Duration::ZERO,
        }
    }
}
/// Secure monitor for a known test image.
pub struct Model<'a, D> {
    sim: &'a Sim<D>,
    present: Presence,
    pas: Pas,
    expected: Vec<(BusAddr, Vec<u8>)>,
    metadata: Vec<u8>,
    /// Secure monitor state.
    pub state: State,
    /// Firmware supported by this endpoint.
    pub supported: bool,
    /// Last PAS_MEM_SETUP range.
    pub region: Option<Region>,
    /// Actual current VM ownership.
    pub owners: u64,
    /// Ordered secure commands.
    pub requests: Vec<Request>,
    /// Assignment list transfers.
    pub assignments: Vec<Assignment>,
    /// Fault selected by command number.
    pub injection: Option<(Command, Injection)>,
    /// Simulated delay before accepting a request.
    pub latency: Duration,
}
impl<'a, D: Device> Model<'a, D> {
    /// Record the expected metadata and image content for validation.
    pub fn new(sim: &'a Sim<D>, pas: Pas, plan: Plan<'_, '_>) -> Self {
        Self::with_config(sim, pas, plan, ModelConfig::default())
    }
    /// Select the advertised support and the command acceptance latency.
    pub fn with_config(sim: &'a Sim<D>, pas: Pas, plan: Plan<'_, '_>, cfg: ModelConfig) -> Self {
        let expected = plan
            .segments()
            .iter()
            .map(|s| {
                let mut bytes = s.bytes().to_vec();
                bytes.resize(s.size(), 0);
                (BusAddr(s.address()), bytes)
            })
            .collect();
        let md = plan.metadata().unwrap();
        let metadata = [md.header(), md.hash()].concat();
        Self {
            sim,
            present: Presence::new(0),
            pas,
            expected,
            metadata,
            state: State::Idle,
            supported: cfg.supported,
            region: None,
            owners: 1 << HLOS,
            requests: vec![],
            assignments: vec![],
            injection: None,
            latency: cfg.latency,
        }
    }
    /// Current monitor capability and latency.
    pub const fn config(&self) -> ModelConfig {
        ModelConfig {
            supported: self.supported,
            latency: self.latency,
        }
    }
    /// Permanently remove this service. [`Injection::Gone`] instead
    /// affects one selected transaction.
    pub fn vanish(&mut self) {
        self.present.vanish();
    }
    /// Supply one fault for a future operation.
    pub fn inject(&mut self, cmd: Command, fault: Injection) {
        self.injection = Some((cmd, fault));
    }
    fn matches(&self, address: BusAddr, bytes: &[u8]) -> bool {
        let mut read = vec![0; bytes.len()];
        self.sim.with_bus(|b| b.read(address, &mut read));
        read == bytes
    }
    fn assignment(&mut self, r: &Request) -> u64 {
        let assign = self.sim.with_bus(|b| Assignment::read(b, r));
        if assign.owners != self.owners {
            return 8;
        }
        let mut updated = 0u64;
        for &(id, permissions) in &assign.grants {
            if id >= 64
                || !(permissions == u32::from(RW)
                    || (id == u32::from(HLOS) && permissions == u32::from(RWX)))
            {
                return 9;
            }
            updated |= 1 << id;
        }
        self.owners = updated;
        self.assignments.push(assign);
        0
    }
    fn execute(&mut self, r: &Request) -> u64 {
        if r.command == service::ASSIGN {
            return self.assignment(r);
        }
        let args = r.words();
        if args[0] != u64::from(self.pas.0) {
            return 3;
        }
        match (r.command, self.state) {
            (service::PAS_SUPPORTED, _) => return u64::from(self.supported),
            (service::PAS_INIT_IMAGE, State::Idle) => {
                if !self.supported || !self.matches(BusAddr(args[1]), &self.metadata) {
                    return 4;
                }
                self.state = State::Loading;
            }
            (service::PAS_MEM_SETUP, State::Loading) => {
                self.region = Some(Region {
                    base: args[1],
                    size: args[2],
                });
            }
            (service::PAS_AUTH_AND_RESET, State::Loading) => {
                if self
                    .expected
                    .iter()
                    .any(|(base, data)| !self.matches(*base, data))
                {
                    return 5;
                }
                self.state = State::Started;
            }
            (service::PAS_SHUTDOWN, State::Started | State::Loading) => {
                self.state = State::Idle;
            }
            _ => return 6,
        }
        0
    }
}
impl<D: Device> Scm for Model<'_, D> {
    type Error = Kind;
    async fn call<H: Hal + ?Sized>(&mut self, h: &H, r: &Request) -> Result<Reply, Kind> {
        if !self.present.is_present() {
            return Err(Kind::Gone);
        }
        delay(h, self.latency).await;
        self.requests.push(*r);
        let fault = if self.injection.is_some_and(|(cmd, _)| cmd == r.command) {
            self.injection.take().map(|(_, f)| f)
        } else {
            None
        };
        match fault {
            Some(Injection::Gone) => Err(Kind::Gone),
            Some(Injection::Reject(code)) => Ok(Reply([code, 0, 0])),
            Some(Injection::Lost) => {
                assert_eq!(self.execute(r), 0);
                Err(Kind::Device)
            }
            None => Ok(Reply([self.execute(r), 0, 0])),
        }
    }
}
/// Latched IRQ and force-stop model.
#[derive(Default)]
pub struct Link {
    /// Events returned one set per poll.
    pub events: VecDeque<Signals>,
    /// Force-stop transitions.
    pub outputs: Vec<bool>,
    /// Inject an event on asserting the force-stop line.
    pub on_stop: Option<Signals>,
    /// Fail the next poll.
    pub fault: Option<Kind>,
    /// Fail an indicated output request after applying it.
    pub fail_output: Option<bool>,
}
impl Link {
    /// A normal ready, handover and stop-ack sequence.
    pub fn responding() -> Self {
        Self {
            events: VecDeque::from([Signals::READY, Signals::HANDOVER]),
            on_stop: Some(Signals::STOP_ACK),
            ..Self::default()
        }
    }
}
impl Sideband for Link {
    type Error = Kind;
    fn take<H: Hal + ?Sized>(&mut self, _: &H) -> impl Future<Output = Result<Signals, Kind>> {
        core::future::ready(
            self.fault
                .take()
                .map_or_else(|| Ok(self.events.pop_front().unwrap_or_default()), Err),
        )
    }
    fn force_stop<H: hw::Barrier + ?Sized>(&mut self, _: &H, on: bool) -> Result<(), Kind> {
        self.outputs.push(on);
        if on && let Some(flags) = self.on_stop {
            self.events.push_back(flags);
        }
        if self.fail_output == Some(on) {
            self.fail_output = None;
            return Err(Kind::Gone);
        }
        Ok(())
    }
}
