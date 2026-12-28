//! The application processors' side, and one other.
#![allow(dead_code, reason = "each test file uses part of it")]
use qcom_ipclite::{Config, Controller, Host};
use qcom_ipclite_model::{Memory, Peer, Wires};

/// The phone's region.
pub(crate) const LEN: usize = 0x20_0000;

pub(crate) struct World {
    pub(crate) mem: Memory,
    pub(crate) wire: Wires,
    pub(crate) ipc: Controller<Memory, Wires>,
}

pub(crate) fn cold(seed: u64) -> World {
    let mem = Memory::new(LEN, seed);
    let wire = Wires::default();
    let ipc = Controller::new(mem.clone(), wire.clone(), Config::CANOE).unwrap();
    World { mem, wire, ipc }
}

/// Started, with the fence processor there.
pub(crate) fn ready(seed: u64) -> (World, Peer) {
    let mut w = cold(seed);
    w.ipc.start(&w.mem);
    let peer = Peer::boot(&w.mem, Host::Soccp as u32).unwrap();
    let _ = w.wire.take();
    (w, peer)
}
