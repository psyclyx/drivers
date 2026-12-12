//! Shared scaffolding for the scenario tests: a simulated target, a
//! controller over one of its connections, bring-up, I/O queues, a payload
//! table and a loop that drives a queue until its completions are in.
#![allow(dead_code, unreachable_pub, clippy::large_types_passed_by_value)]

use core::time::Duration;
use std::collections::HashMap;

use hw::Bound;
use hw::time::{ms, us};
use nvme_spec::ControllerIdentity;
use nvme_spec::fabrics::Nqn;
use nvme_tcp::ctrl::{Config, Controller, Timeouts};
use nvme_tcp::queue::{Completion, Payload, Queue};
use nvme_tcp_model::{ModelConfig, Target, TargetStream};
use sim::{DMA_BASE, Sim};

pub type S = Sim<Target>;
pub type Ctrl = Controller<TargetStream, 32>;
pub type IoQ = Queue<TargetStream, 16>;

pub const HOST_NQN: &str = "nqn.2014-08.org.nvmexpress:uuid:00000000-0000-0000-0000-000000000001";
pub const HOST_ID: [u8; 16] = [0x11; 16];

/// The one set of shortened bounds every test uses.
pub fn fast() -> Timeouts {
    Timeouts {
        icresp: Bound::new(ms(50), us(10)),
        admin: Bound::new(ms(100), us(10)),
        io: ms(100),
        ready_poll: us(100),
        shutdown_default: ms(50),
        shutdown_max: ms(100),
        reconnect_delay: ms(1),
    }
}

pub fn config_for(m: &ModelConfig) -> Config {
    Config {
        timeouts: fast(),
        ..Config::linux(
            Nqn::new(HOST_NQN.as_bytes()).unwrap(),
            Nqn::new(m.subnqn.as_bytes()).unwrap(),
            HOST_ID,
        )
    }
}

/// A simulated target built from `m` and a controller over a new
/// connection, configured for it.
pub fn world(m: ModelConfig) -> (S, Ctrl) {
    let cfg = config_for(&m);
    world_with(m, cfg)
}

pub fn world_with(m: ModelConfig, cfg: Config) -> (S, Ctrl) {
    let sim = Sim::new(Target::new(m), DMA_BASE);
    let ctrl = Controller::new(Target::connect(&sim), cfg);
    (sim, ctrl)
}

/// Connect, enable, identify and negotiate `want` I/O queues.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl, want: u16) -> (ControllerIdentity, u16) {
    sim.run(ctrl.connect(sim)).expect("connect");
    sim.run(ctrl.enable(sim)).expect("enable");
    let mut buf = vec![0u8; 4096];
    let id = sim
        .run(ctrl.identify_controller(sim, &mut buf))
        .expect("identify");
    let n = sim
        .run(ctrl.set_io_queue_count(sim, want))
        .expect("set queue count");
    (id, n)
}

/// A new connection to the target, connected as I/O queue `qid`.
pub fn io_queue(sim: &S, ctrl: &Ctrl, qid: u16) -> IoQ {
    let mut q = Queue::new(Target::connect(sim), ctrl.io_queue_params(qid).unwrap());
    sim.run(ctrl.connect_io_queue(sim, &mut q))
        .expect("connect I/O queue");
    q
}

/// Each command's data: what to send, where to receive. `piece` limits
/// the bytes lent per call, to exercise scattered buffers.
#[derive(Default)]
pub struct Bufs {
    pub out: HashMap<u16, Vec<u8>>,
    pub inn: HashMap<u16, Vec<u8>>,
    pub piece: Option<usize>,
}

impl Payload for Bufs {
    fn source(&mut self, cid: u16, offset: u32) -> &[u8] {
        let piece = self.piece.unwrap_or(usize::MAX);
        match self.out.get(&cid) {
            Some(v) => {
                let s = v.get(offset as usize..).unwrap_or(&[]);
                &s[..s.len().min(piece)]
            }
            None => &[],
        }
    }
    fn sink(&mut self, cid: u16, offset: u32) -> &mut [u8] {
        let piece = self.piece.unwrap_or(usize::MAX);
        match self.inn.get_mut(&cid) {
            Some(v) => {
                let s = v.get_mut(offset as usize..).unwrap_or(&mut []);
                let n = s.len().min(piece);
                &mut s[..n]
            }
            None => &mut [],
        }
    }
}

/// Poll `q` (advancing virtual time while it would block) until `n`
/// completions are in, or the queue fails, or `limit` of virtual time
/// passes.
pub fn drive<St: nvme_tcp::Stream, const N: usize>(
    sim: &S,
    q: &mut Queue<St, N>,
    p: &mut impl Payload,
    n: usize,
) -> Result<Vec<Completion>, nvme_tcp::Error> {
    let mut done = Vec::new();
    let end = sim.now() + Duration::from_secs(1);
    while done.len() < n {
        if let Some(c) = q.poll(p)? {
            done.push(c);
        } else {
            assert!(sim.now() < end, "queue made no progress for 1 s");
            sim.advance(us(5));
        }
    }
    Ok(done)
}

/// A recognisable pattern for `len` bytes.
pub fn pattern(seed: u8, len: usize) -> Vec<u8> {
    (0..len)
        .map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed))
        .collect()
}
