//! Surprise removal of the host controller at every host operation
//! (`ModelHost::vanish_after(k)` through `usb_model::sweep`) over the
//! camera's enumeration, attach, the `GET_INFO` round, `video_init`,
//! format negotiation, start, a captured stretch (isochronous and bulk)
//! and stop. Each run must end in an error whose kind is Gone (a streaming
//! transfer completing with the host gone counts): never a panic, a hang
//! or `Ok`.

mod common;

use common::*;
use hw::error::Kind;
use usb_model::sweep::{End, HANG, sweep};
use uvc::Streaming;
use uvc_model::{ModelConfig, camera};

fn path(w: &mut World) -> Result<(), End> {
    let sim = w.sim.clone();
    w.bring_up()
        .map_err(|e| End::err("bring_up", e.kind(), &e))?;
    if w.dev.is_none() {
        return Err(End::err("bring_up: no device", Kind::Device, &()));
    }
    let mut cam = w
        .controller()
        .map_err(|e| End::err("attach", e.kind(), &e))?;
    let mut s: Streaming = cam
        .streaming(w.cfg(), 0)
        .map_err(|e| End::err("streaming", e.kind(), &e))?;
    match sim.run_within(HANG, cam.init_controls(&mut w.bus())) {
        None => return Err(End::Hung("init_controls")),
        Some(r) => r.map_err(|e| End::err("init_controls", e.kind(), &e))?,
    }
    match sim.run_within(HANG, cam.video_init(&mut w.bus(), &mut s)) {
        None => return Err(End::Hung("video_init")),
        Some(r) => r.map_err(|e| End::err("video_init", e.kind(), &e))?,
    }
    match sim.run_within(HANG, cam.set_format(&mut w.bus(), &mut s, yuyv(160, 120))) {
        None => return Err(End::Hung("set_format")),
        Some(r) => r
            .map(|_| ())
            .map_err(|e| End::err("set_format", e.kind(), &e))?,
    }
    let started = match sim.run_within(HANG, cam.start(&mut w.bus(), &mut s)) {
        None => return Err(End::Hung("start")),
        Some(r) => r.map_err(|e| End::err("start", e.kind(), &e))?,
    };
    let mut app = App::new(w, &cam, &started, 2, 16);
    for _ in 0..400 {
        if app.done.len() >= 2 {
            break;
        }
        app.cap
            .fill(&mut w.host, &sim)
            .map_err(|e| End::err("fill", e.kind(), &e))?;
        app.step(w, UFRAME);
        if let Some(e) = app.stopped {
            return Err(End::err("capture", e.kind(), &e));
        }
    }
    if app.done.is_empty() {
        return Err(End::err("nothing captured", Kind::Device, &()));
    }
    match sim.run_within(HANG, cam.stop(&mut w.bus(), &mut s, &started)) {
        None => Err(End::Hung("stop")),
        Some(r) => r.map_err(|e| End::err("stop", e.kind(), &e)),
    }
}

fn sweep_over(cfg: &ModelConfig) {
    let (total, bad) = sweep(|k| {
        let mut w = world();
        w.attach(1, camera(cfg.clone()));
        if let Some(k) = k {
            w.host.vanish_after(k);
        }
        let end = path(&mut w).err().unwrap_or(End::Ok);
        (end, w.host.ops())
    });
    eprintln!("{total} host operations in a clean run");
    assert!(total > 50, "the sweep covers the path");
    assert!(
        bad.is_empty(),
        "{} of {total} not Gone: {bad:#?}",
        bad.len()
    );
}

/// A small camera so the sweep stays fast: YUYV 160x120 only.
fn small(cfg: ModelConfig) -> ModelConfig {
    let mut c = cfg;
    c.formats.truncate(1);
    c.formats[0].frames = vec![uvc_model::FrameSpec::discrete(160, 120, &[333_333])];
    c
}

#[test]
fn host_removal_at_every_operation_of_isoch_is_gone() {
    sweep_over(&small(ModelConfig::new()));
}

#[test]
fn host_removal_at_every_operation_of_bulk_is_gone() {
    sweep_over(&small(ModelConfig::new().bulk(512, 4096)));
}
