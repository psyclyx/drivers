//! Control program validation and frame dispatch.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use camera_ctrl::{
    Chip,
    sensor::{Controls, Gain, Mode},
};
use camera_ctrl::{Command, Config, Frame, FrameQueue, Motor, Width};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use csi2::{Lanes, Link, Phy, Raw};
fn bench(c: &mut Criterion) {
    let cfg = Config::new(i2c::Addr::new(0x32), Width::U16, Width::U16);
    let list = [Command::Write(cfg.reg(0x123).set(0x103)); 32];
    c.bench_function("camera_ctrl_preflight", |b| {
        b.iter(|| black_box(&cfg).requirements(black_box(&list)));
    });
    let frame = Frame {
        id: 10,
        hold: None,
        commands: &list,
    };
    let mut q = FrameQueue::<16>::new();
    c.bench_function("camera_ctrl_frame", |b| {
        b.iter(|| {
            q.enqueue(black_box(frame)).unwrap();
            black_box(q.take(black_box(10)))
        });
    });
    let mode = Mode {
        width: 1920,
        height: 1080,
        minimum_frame: 1125,
        clock_hz: 74_250_000,
        line_clocks: 2200,
        link: Link::new(Lanes::new(Phy::Dphy, &[0, 1]).unwrap(), 800_000_000).unwrap(),
        depth: Raw::Bits10,
    };
    let controls = Controls {
        frame: 1310,
        exposure: 978,
        gain: Gain::UNITY,
    };
    c.bench_function("camera_ctrl_ov13b10_program", |b| {
        b.iter(|| black_box(controls).program(Chip::Ov13b10, black_box(mode), Some(1500)));
    });
    c.bench_function("camera_ctrl_focus", |b| {
        b.iter(|| black_box(Motor::AK7375).encode(black_box(759)));
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
