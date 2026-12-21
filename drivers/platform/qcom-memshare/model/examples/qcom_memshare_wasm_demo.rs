//! Simulated request, grant, explicit release and server shutdown.
use ipc_model::Socket;
use qcom_memshare::{
    Client, Config, Controller, Key, Outcome, Policy, Processor, Profile, SCRATCH,
};
use qcom_memshare_model::{Heap, Model, packet};
use qmi::memshare::{self as wire, Allocate, Blocks, Release, Request};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let key = Key {
        processor: Processor::Audio,
        client: 8,
    };
    let profile = Profile {
        peer: 2,
        key,
        vmid: 9,
        maximum: 8192,
        policy: Policy::Dynamic,
        guard: true,
    };
    let mut clients = [Client::new(profile)];
    let mut scratch = s.alloc(SCRATCH, 64);
    let mut c = Controller::new(&mut clients, &mut scratch, Config::LINUX).unwrap();
    let mut monitor = Model::new(&s);
    let mut pool = Heap::new(&s);
    let mut socket = Socket::new(2, wire::MAX_REQUEST);
    let mut rx = [0; wire::MAX_REQUEST];
    s.run(c.start(&mut monitor, &mut pool, &s)).unwrap();
    let command = Request::Allocate(Allocate {
        key,
        bytes: 5000,
        sequence: 33,
        contiguous: Some(true),
        alignment: None,
    });
    assert!(socket.post(2, &packet(command, 1)).unwrap());
    let result = s
        .run(c.service(&mut monitor, &mut pool, &mut socket, &s, &mut rx))
        .unwrap()
        .unwrap();
    let Outcome::Allocated(_, sequence, block) = result else {
        unreachable!()
    };
    println!("request {sequence} got {} bytes", block.bytes);
    let blocks = [block];
    let command = Request::Free(Release {
        blocks: Blocks::new(&blocks).unwrap(),
        client: Some(key.client),
        processor: Some(key.processor),
    });
    assert!(socket.post(2, &packet(command, 2)).unwrap());
    let result = s
        .run(c.service(&mut monitor, &mut pool, &mut socket, &s, &mut rx))
        .unwrap()
        .unwrap();
    println!("{result:?}");
    s.run(c.stop(&mut monitor, &mut pool, &s)).unwrap();
    assert_eq!(pool.returned.len(), 1);
}
