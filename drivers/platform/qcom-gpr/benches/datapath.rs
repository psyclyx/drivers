//! Queue and deliver one complete GPR notification.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gpr::{Header, service};
use hw::{Kind, NopHal};
use ipc::Packet;
use qcom_gpr::{AUDIO, Controller, Endpoint, Remote, Slot};
struct Source([u8; 64]);
impl Packet for Source {
    type Error = Kind;
    fn try_send(&mut self, _: &[u8]) -> Result<bool, Kind> {
        Err(Kind::Invalid)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        dst[..64].copy_from_slice(&self.0);
        Ok(Some(64))
    }
}
fn bench(c: &mut Criterion) {
    let mut storage = [0; 64];
    let mut slots = [Slot::new(&mut storage)];
    let mut eps = [Endpoint::new(&AUDIO, &mut slots)];
    let mut scratch = [0; 96];
    let mut router = Controller::new(Remote::Audio, &mut eps, &mut scratch).unwrap();
    router.start(&NopHal).unwrap();
    let mut p = Source([0; 64]);
    Header::adsp(service::PRM, 2, 1, 0x0100_100f)
        .response(0x0200_1002)
        .write(&mut p.0, 40)
        .unwrap();
    let mut out = [0; 64];
    c.bench_function("gpr/dispatch", |b| {
        b.iter(|| {
            router.pump(&NopHal, black_box(&mut p)).unwrap();
            black_box(router.receive(0, &mut out).unwrap());
            black_box(&out);
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
