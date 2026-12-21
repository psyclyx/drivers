//! Interrupt snapshot, wake selection and descriptor geometry.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use dwc3_msm::{
    Config, Controller, Link, Orientation, Revision, Role, Route, Session, Suspend, Wake,
    gsi::Channel,
};
use hw::{BusAddr, Segment, testing::ZeroMmio};

fn bench(c: &mut Criterion) {
    let ctrl = Controller::new(ZeroMmio, Config::new(Revision::Usb31));
    let irq = ctrl.irq_handle();
    c.bench_function("power_irq", |b| b.iter(|| black_box(&irq).take_irq()));
    let session = Session {
        role: Role::Host,
        route: Route::Usb3(Orientation::Normal),
    };
    let wake = Suspend {
        link: Link::Super,
        usb2: Wake::Phy,
        usb3: Wake::Power,
    };
    c.bench_function("wake_mask", |b| {
        b.iter(|| black_box(wake).power_mask(black_box(session)));
    });
    let channel = Channel {
        interrupt: 1,
        endpoint: 2,
        buffers: 8,
        kib: 1,
        payload: Segment::new(BusAddr(0x8000), 8192),
    };
    c.bench_function("gsi_info", |b| {
        b.iter(|| black_box(channel).info(BusAddr(0), BusAddr(4096)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
