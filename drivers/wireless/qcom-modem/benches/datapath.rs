//! Dispatch a complete call inventory over a fixed QMI packet.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{Kind, NopHal};
use ipc::Packet;
use qcom_modem::{Calls, Controller, Timeouts};
use qmi::{packed::Sequence, radio::Notice, voice};
struct Reports<'a>(&'a [u8]);
impl Packet for Reports<'_> {
    type Error = Kind;
    fn try_send(&mut self, _: &[u8]) -> Result<bool, Kind> {
        Err(Kind::Invalid)
    }
    fn try_recv(&mut self, out: &mut [u8]) -> Result<Option<usize>, Kind> {
        out.get_mut(..self.0.len())
            .ok_or(Kind::Invalid)?
            .copy_from_slice(self.0);
        Ok(Some(self.0.len()))
    }
}
fn bench(c: &mut Criterion) {
    let mut client = Controller::new(Calls::default(), [0; 32], [0; 256], Timeouts::LINUX).unwrap();
    let call = voice::Call {
        id: 1,
        state: voice::state::ACTIVE,
        kind: 0,
        direction: 1,
        mode: 4,
        multipart: 0,
        line: 0,
    };
    let calls = [
        call,
        voice::Call {
            id: 2,
            state: voice::state::WAITING,
            ..call
        },
    ];
    let mut wire = [0; 128];
    let n = voice::CallsChanged
        .write(&mut wire, 1, voice::Update::new(Sequence::new(&calls)))
        .unwrap();
    let mut reports = Reports(&wire[..n]);
    c.bench_function("modem/voice-inventory", |b| {
        b.iter(|| {
            client
                .step(black_box(&mut reports), &NopHal, &mut |_| {})
                .unwrap();
            black_box(client.device().call(2))
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
