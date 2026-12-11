//! Surprise removal of the host controller at every host operation
//! (`ModelHost::vanish_after(k)` through `usb_model::sweep`) over the
//! UAC1 speaker's and the UAC2 box's enumeration, `bind` (Linux's
//! probe-time rate setup, the UAC2 clock walk), `open`, a played stretch
//! and `close`. Each run must end in an error whose kind is Gone (a
//! played packet completing with the host gone counts): never a panic, a
//! hang or `Ok`.

mod common;

use core::time::Duration;

use common::*;
use hw::DmaBuffer;
use hw::error::Kind;
use usb::host::HostController;
use usb_audio::{Direction, FrameRing, PcmFormats, Playback, Request};
use usb_model::VirtualDevice;
use usb_model::audio::{Uac1Speaker, Uac2Interface};
use usb_model::sweep::{End, run_bounded, sweep};

fn path(w: &mut World) -> Result<(), End> {
    let start = w.sim.now();
    let sim = w.sim.clone();
    w.bring_up()
        .map_err(|e| End::err("bring_up", e.kind(), &e))?;
    if w.dev.is_none() {
        return Err(End::err("bring_up: no device", Kind::Device, &()));
    }
    let mut audio = w
        .controller()
        .map_err(|e| End::err("attach", e.kind(), &e))?;
    match run_bounded(&sim, start, audio.bind(&mut w.bus())) {
        None => return Err(End::Hung("bind")),
        Some(r) => r.map_err(|e| End::err("bind", e.kind(), &e))?,
    }
    let r = Request {
        direction: Direction::Playback,
        format: PcmFormats::S16_LE,
        rate: 48000,
        channels: 2,
    };
    let o = match run_bounded(&sim, start, audio.open(&mut w.bus(), r)) {
        None => return Err(End::Hung("open")),
        Some(r) => r.map_err(|e| End::err("open", e.kind(), &e))?,
    };
    let dev = w.dev();
    let mut ring = w.alloc(8192 + 1024);
    ring.write_bytes(0, &[0x22; 8192 + 1024]);
    ring.sync_for_device(0, 8192 + 1024);
    let mut play = Playback::new(
        &o,
        dev.handle,
        FrameRing {
            base: ring.bus_addr(),
            bytes: 8192,
            guard: 1024,
        },
        4,
        0,
    )
    .unwrap();
    play.commit(1024);
    let mut done = 0;
    for _ in 0..8 {
        play.fill(&mut w.host, &sim)
            .map_err(|e| End::err("fill", e.kind(), &e))?;
        w.host.poll(&sim);
        while let Some(c) = w.host.take_completion(dev.handle, play.endpoint()) {
            let r = play
                .complete(&c)
                .ok_or_else(|| End::err("complete", Kind::Device, &c))?;
            r.status
                .map_err(|e| End::err("played packet", e.kind(), &e))?;
            done += 1;
        }
        w.advance(Duration::from_millis(1));
    }
    if done == 0 {
        return Err(End::err("nothing played", Kind::Device, &()));
    }
    match run_bounded(&sim, start, audio.close(&mut w.bus(), &o)) {
        None => Err(End::Hung("close")),
        Some(r) => r.map_err(|e| End::err("close", e.kind(), &e)),
    }
}

fn sweep_over(device: fn() -> VirtualDevice) {
    let (total, bad) = sweep(|k| {
        let mut w = world();
        w.attach(1, device());
        if let Some(k) = k {
            w.host.vanish_after(k);
        }
        let end = path(&mut w).err().unwrap_or(End::Ok);
        (end, w.host.ops())
    });
    eprintln!("{total} host operations in a clean run");
    assert!(total > 30, "the sweep covers the path");
    assert!(
        bad.is_empty(),
        "{} of {total} not Gone: {bad:#?}",
        bad.len()
    );
}

#[test]
fn host_removal_at_every_operation_of_uac1_is_gone() {
    sweep_over(Uac1Speaker::device);
}

#[test]
fn host_removal_at_every_operation_of_uac2_is_gone() {
    sweep_over(Uac2Interface::device);
}
