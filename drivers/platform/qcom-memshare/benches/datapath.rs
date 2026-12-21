//! Heap service request parsing and client lookup.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{BusAddr, dma::HostDma};
use ipc_model::Socket;
use qcom_memshare::{Client, Config, Controller, Key, Policy, Processor, Profile};
use qcom_memshare_model::packet;
use qmi::memshare::{self as wire, Allocate, Request};
use sim::{DMA_BASE, FlatRegs, Sim};
fn bench(c: &mut Criterion) {
    let key = Key {
        processor: Processor::Audio,
        client: 15,
    };
    let profile = Profile {
        peer: 3,
        key,
        vmid: 9,
        maximum: 8192,
        policy: Policy::Dynamic,
        guard: true,
    };
    let mut clients = core::array::from_fn::<_, 16, _>(|i| {
        Client::new(Profile {
            key: Key {
                client: i as u32,
                ..key
            },
            ..profile
        })
    });
    let mut scratch = HostDma::new([0; 192], BusAddr(0));
    let mut server = Controller::new(&mut clients, &mut scratch, Config::LINUX).unwrap();
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut reservations = [];
    let mut pool = qcom_memshare::Fixed::new(&mut reservations).unwrap();
    s.run(server.start(&mut scm_model::Model::default(), &mut pool, &s))
        .unwrap();
    let req = Request::Allocate(Allocate {
        key,
        bytes: 4096,
        sequence: 11,
        contiguous: None,
        alignment: None,
    });
    let bytes = packet(req, 41);
    let mut socket = Socket::new(1, wire::MAX_REQUEST);
    let mut rx = [0; wire::MAX_REQUEST];
    c.bench_function("heap/parse", |b| {
        b.iter(|| Request::parse(qmi::Message::parse(black_box(&bytes)).unwrap()).unwrap());
    });
    c.bench_function("heap/receive", |b| {
        b.iter(|| {
            assert!(socket.post(3, black_box(&bytes)).unwrap());
            black_box(server.receive(&mut socket, &mut rx).unwrap());
            server.disconnect(3).unwrap();
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
