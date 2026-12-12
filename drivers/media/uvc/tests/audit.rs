//! `probe::audit::{fences, sync}` over UVC on the model host (which
//! fences and rings a doorbell naming the range of every transfer it is
//! handed, as an HCD does): every probe/commit and control data stage the
//! driver writes is synced for the device, every reply it reads is synced
//! for the CPU, every streaming and status slot is synced for the device
//! before it is posted and for the CPU (and fenced) before its header is
//! read. Bring-up (controls, video init, format), an isochronous capture
//! with the status endpoint running, stop; then a bulk capture.

mod common;

use common::*;
use hw::DmaBuffer;
use probe::{audit, decode};
use usb::host::HostController;
use uvc::StatusPipe;
use uvc::wire::request::{Query, pu};
use uvc_model::{ModelConfig, PROCESSING_ID};

fn assert_clean(w: &World) {
    let t = w.sim.records();
    let c: probe::metrics::Counters = probe::metrics::Counters::of(&t);
    assert!(
        c.fences > 0 && c.syncs_for_device > 0 && c.syncs_for_cpu > 0,
        "{c}"
    );
    assert_eq!(audit::fences(&t, &[]).count(), 0);
    let unsynced: Vec<_> = audit::sync(&t, &[])
        .publishing(usb_model::published)
        .collect();
    for x in &unsynced {
        let (from, to) = match *x {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read.saturating_sub(6), read),
        };
        eprintln!("{x}\n{}", decode::with(&[]).span(&t, from, to));
    }
    assert_eq!(unsynced, [], "uvc: DMA accesses without cache maintenance");
}

#[test]
fn isoch_bring_up_capture_controls_and_status_are_synced() {
    let mut w = camera_world(ModelConfig::new());
    let (mut cam, mut s) = bring_up(&mut w);
    let sim = w.sim.clone();
    sim.run(cam.set_format(&mut w.bus(), &mut s, yuyv(320, 240)))
        .unwrap();
    let ep = cam.function().status.unwrap();
    let mut pipe = StatusPipe::new(&ep, w.dev().handle, w.alloc(16)).unwrap();
    pipe.submit(&mut w.host, &sim).unwrap();
    let started = sim.run(cam.start(&mut w.bus(), &mut s)).unwrap();
    let mut app = App::new(&w, &cam, &started, 2, 32);
    w.camera(|c| c.push_control_status(PROCESSING_ID, pu::GAIN, 0, &[3, 0]));
    app.run_until(&mut w, 2, UFRAME, 4000);
    assert!(app.done.len() >= 2);
    while let Some(c) = w.host.take_completion(w.dev().handle, pipe.endpoint()) {
        pipe.complete(&mut w.host, &sim, &c).unwrap();
    }
    sim.run(cam.get(&mut w.bus(), PROCESSING_ID, pu::GAIN, Query::GetCur))
        .unwrap();
    sim.run(cam.range(&mut w.bus(), PROCESSING_ID, pu::BRIGHTNESS))
        .unwrap();
    sim.run(cam.stop(&mut w.bus(), &mut s, &started)).unwrap();
    sim.run(pipe.stop(&mut w.host, &sim, fast().cancel))
        .unwrap();
    // The application's frame copies read the transfer buffer the driver
    // synced; nothing else touches DMA memory.
    let _ = app.cap.buffer().len();
    assert_clean(&w);
}

#[test]
fn bulk_capture_is_synced() {
    let mut w = camera_world(ModelConfig::new().bulk(512, 8 * 1024));
    let (mut cam, mut s) = bring_up(&mut w);
    let sim = w.sim.clone();
    sim.run(cam.set_format(&mut w.bus(), &mut s, yuyv(320, 240)))
        .unwrap();
    let started = sim.run(cam.start(&mut w.bus(), &mut s)).unwrap();
    let mut app = App::new(&w, &cam, &started, 2, 5);
    app.run_until(&mut w, 2, UFRAME, 8000);
    assert!(app.done.len() >= 2);
    sim.run(cam.stop(&mut w.bus(), &mut s, &started)).unwrap();
    assert_clean(&w);
}
