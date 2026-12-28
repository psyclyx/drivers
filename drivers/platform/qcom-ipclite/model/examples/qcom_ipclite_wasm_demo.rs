//! Lay the memory out, exchange a message each way, survive a crash.
use qcom_ipclite::{Config, Controller, Event, Host, Signal, Status};
use qcom_ipclite_model::{Memory, Peer, Wires};

fn main() {
    let mem = Memory::new(0x20_0000, 1);
    let wires = Wires::default();
    let mut ipc =
        Controller::new(mem.clone(), wires.clone(), Config::CANOE).expect("the phone's region");
    ipc.start(&mem);
    let soccp = Host::Soccp;
    let mut peer = Peer::boot(&mem, soccp as u32).expect("a valid table of contents");
    assert_eq!(ipc.status(soccp), Status::Ready);
    ipc.send(&mem, soccp, 0x1234).expect("there is room");
    peer.take(1);
    println!("the fence processor got {:#x}", peer.inbox[0]);
    assert!(peer.send(0x5678));
    let event = ipc
        .on_signal(&mem, soccp, Signal::Message)
        .expect("started");
    assert_eq!(event, Event::Messages);
    let answer = ipc.receive(&mem, soccp).expect("sane indices");
    println!("and answered {:#x}", answer.expect("one message"));
    let left = ipc.recover(&mem, soccp).expect("a known processor");
    assert!(!left.release_hwlock && ipc.status(soccp) == Status::Waiting);
    Peer::boot(&mem, soccp as u32).expect("still valid");
    assert_eq!(ipc.status(soccp), Status::Ready);
    println!("it crashed and came back");
}
