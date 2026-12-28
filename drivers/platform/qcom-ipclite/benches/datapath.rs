//! One message to itself and back.
#![allow(missing_docs)]
#[path = "../tests/common/mod.rs"]
mod common;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{Barrier, BusAddr, Fence};
use qcom_ipclite::{Bell, Config, Controller, Host, Shared, Signal, To};

struct Plain(HostDma<Vec<u8>>);
impl hw::DmaBuffer for Plain {
    fn bus_addr(&self) -> BusAddr {
        self.0.bus_addr()
    }
    fn len(&self) -> usize {
        self.0.len()
    }
    fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
        self.0.read_bytes(offset, dst);
    }
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        self.0.write_bytes(offset, src);
    }
}
impl Shared for Plain {
    fn compare_exchange(&self, _: usize, current: u32, _: u32) -> u32 {
        current
    }
    fn fetch_add(&self, _: usize, _: u32) -> u32 {
        0
    }
}
struct Deaf;
impl Bell for Deaf {
    fn ring(&mut self, _: To, _: Signal) {}
}
impl Barrier for Deaf {
    fn fence(&self, _: Fence) {}
}

fn bench(c: &mut Criterion) {
    let mem = Plain(HostDma::new(vec![0; common::LEN], BusAddr(0)));
    let mut ipc = Controller::new(mem, Deaf, Config::CANOE).unwrap();
    ipc.start(&Deaf);
    c.bench_function("qcom-ipclite/send+receive", |b| {
        b.iter(|| {
            ipc.send(&Deaf, Host::Apps, 7).unwrap();
            ipc.receive(&Deaf, Host::Apps).unwrap()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
