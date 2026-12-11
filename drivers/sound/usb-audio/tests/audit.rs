//! `probe::audit::sync` over USB audio on the model host (which fences
//! and rings a doorbell for every transfer it is handed, as an HCD does):
//! every class request's data stage the driver writes is synced for the
//! device, every reply it reads (GET_CUR, GET_RANGE, descriptors) is
//! synced for the CPU. UAC1: bind, open, a played stretch, close. UAC2:
//! bind (the clock walk and GET_RANGE), open at two rates.

mod common;

use core::time::Duration;

use common::*;
use hw::DmaBuffer;
use probe::{audit, decode};
use usb::host::HostController;
use usb_audio::{Direction, FrameRing, PcmFormats, Playback, Request};

fn assert_synced(w: &World) {
    let t = w.sim.records();
    // The trace has what the auditor needs: fences, syncs both ways.
    let c: probe::metrics::Counters = probe::metrics::Counters::of(&t);
    assert!(
        c.fences > 0 && c.syncs_for_device > 0 && c.syncs_for_cpu > 0,
        "{c}"
    );
    assert_eq!(audit::fences(&t, &[]).count(), 0);
    let unsynced: Vec<_> = audit::sync(&t, &[]).collect();
    for x in &unsynced {
        let (from, to) = match *x {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read.saturating_sub(6), read),
        };
        eprintln!("{x}\n{}", decode::with(&[]).span(&t, from, to));
    }
    assert_eq!(
        unsynced,
        [],
        "usb-audio: DMA accesses without cache maintenance"
    );
}

fn req(rate: u32) -> Request {
    Request {
        direction: Direction::Playback,
        format: PcmFormats::S16_LE,
        rate,
        channels: 2,
    }
}

#[test]
fn uac1_bind_open_play_close_are_synced() {
    let mut w = uac1_world();
    let mut audio = w.controller().unwrap();
    let sim = w.sim.clone();
    sim.run(audio.bind(&mut w.bus())).unwrap();
    let o = sim.run(audio.open(&mut w.bus(), req(48000))).unwrap();
    let dev = w.dev();
    let mut ring = w.alloc(4096 + 192);
    let mut play = Playback::new(
        &o,
        dev.handle,
        FrameRing {
            base: ring.bus_addr(),
            bytes: 4096,
            guard: 192,
        },
        4,
        0,
    )
    .unwrap();
    // The application fills the ring and maps it for the device.
    ring.write_bytes(0, &[0x11; 4096 + 192]);
    ring.sync_for_device(0, 4096 + 192);
    play.commit(1024);
    for _ in 0..20 {
        play.fill(&mut w.host, &sim).unwrap();
        w.host.poll(&sim);
        while let Some(c) = w.host.take_completion(dev.handle, play.endpoint()) {
            play.complete(&c).unwrap();
        }
        w.advance(Duration::from_millis(1));
    }
    sim.run(audio.close(&mut w.bus(), &o)).unwrap();
    assert_synced(&w);
}

#[test]
fn uac2_bind_and_open_are_synced() {
    let mut w = uac2_world();
    let mut audio = w.controller().unwrap();
    let sim = w.sim.clone();
    sim.run(audio.bind(&mut w.bus())).unwrap();
    for rate in [48000, 96000] {
        let o = sim.run(audio.open(&mut w.bus(), req(rate))).unwrap();
        sim.run(audio.close(&mut w.bus(), &o)).unwrap();
    }
    assert_synced(&w);
}
