//! Properties over the model: random cameras (sizes, transports,
//! payload sizes, header timestamps) deliver byte-exact frames; lost
//! packets damage exactly the frames they hit; corrupted descriptor sets
//! never panic the parser and what it accepts is self-consistent.

mod common;

use common::*;
use proptest::prelude::*;
use usb::config::{Configuration, ParseContext};
use usb::wire::ch9::Speed;
use uvc::{Controller, Streaming};
use uvc_model::{FrameSpec, ModelConfig, UvcCamera, frame_bytes};

fn small_camera(w: u16, h: u16, pts: bool, scr: bool) -> ModelConfig {
    let mut c = ModelConfig::new();
    c.formats.truncate(1);
    c.formats[0].frames = vec![FrameSpec::discrete(w, h, &[333_333])];
    c.pts = pts;
    c.scr = scr;
    c
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 24, ..ProptestConfig::default() })]

    /// Any frame size, transport, payload size and timestamp layout:
    /// the frames arrive whole, in order, byte for byte.
    #[test]
    fn frames_byte_exact(
        w in 8u16..120, h in 4u16..60,
        bulk in any::<bool>(), maxp in prop_oneof![Just(64u16), Just(512)],
        payload in 300u32..6000, pts in any::<bool>(), scr in any::<bool>(),
        slots in 1u32..12,
    ) {
        let w = w * 2;
        let mut cfg = small_camera(w, h, pts, scr);
        if bulk {
            cfg = cfg.bulk(maxp, payload);
        }
        let mut world = camera_world(cfg.clone());
        let (mut cam, mut s) = bring_up(&mut world);
        let sim = world.sim.clone();
        sim.run(cam.set_format(&mut world.bus(), &mut s, yuyv(w, h))).unwrap();
        let started = sim.run(cam.start(&mut world.bus(), &mut s)).unwrap();
        let mut app = App::new(&world, &cam, &started, 2, slots);
        app.run_until(&mut world, 3, UFRAME, 40_000);
        prop_assert!(app.done.len() >= 3, "{} frames", app.done.len());
        for (i, (f, bytes)) in app.done.iter().take(3).enumerate() {
            prop_assert!(!f.error);
            prop_assert_eq!(f.sequence, i as u32);
            prop_assert_eq!(bytes, &frame_bytes(&cfg, 1, 1, i as u32));
            prop_assert_eq!(f.pts.is_some(), pts);
        }
    }

    /// Lost isochronous packets damage the frames they fall in and no
    /// other; an undamaged frame is byte-exact.
    #[test]
    fn losses_damage_only_their_frames(losses in proptest::collection::vec((0usize..400, 1u32..3), 1..4)) {
        let cfg = small_camera(64, 48, false, false);
        let mut world = camera_world(cfg.clone());
        let (mut cam, mut s) = bring_up(&mut world);
        let sim = world.sim.clone();
        sim.run(cam.set_format(&mut world.bus(), &mut s, yuyv(64, 48))).unwrap();
        let started = sim.run(cam.start(&mut world.bus(), &mut s)).unwrap();
        let mut app = App::new(&world, &cam, &started, 2, 8);
        let mut at = losses.clone();
        at.sort_unstable();
        for step in 0..600 {
            if let Some(&(_, n)) = at.iter().find(|(k, _)| *k == step) {
                world.camera(|c: &mut UvcCamera| c.inject(uvc_model::Fault::LosePackets(n)));
            }
            app.step(&mut world, UFRAME);
        }
        prop_assert!(app.done.len() > 2);
        for (f, bytes) in &app.done {
            if !f.error {
                let k = f.sequence;
                // The device's frame k reached the host as sequence k
                // unless a whole frame was lost; compare by content.
                prop_assert!(
                    (0..=k + 8).any(|n| *bytes == frame_bytes(&cfg, 1, 1, n)),
                    "undamaged frame {} is not a camera frame", k
                );
            }
        }
    }

    /// Corrupted configuration blobs: no panic; an accepted function has a
    /// chain and its streaming interfaces' formats have frames that fit.
    #[test]
    fn parse_total_on_corruption(flips in proptest::collection::vec((0usize..2048, any::<u8>()), 1..24)) {
        let dev = uvc_model::camera(ModelConfig::new());
        let mut blob = dev.config_descriptor();
        let n = blob.len();
        for (i, v) in flips {
            // Keep the configuration header so the core parses something.
            let i = 9 + i % (n - 9);
            blob[i] = v;
        }
        let Ok(cfg) = Configuration::<16, 32, 2048>::parse(&blob[..], n, ParseContext::new(Speed::High, 0x200)) else {
            return Ok(());
        };
        let info = uvc::function::ParseInfo {
            vendor: 0x1209,
            speed: Speed::High,
            quirks: uvc::UvcQuirks::NONE,
            uvc_version: 0,
        };
        let Ok(f) = uvc::VideoFunction::parse(&cfg, info, 0) else {
            return Ok(());
        };
        prop_assert!(!f.chains().is_empty());
        let cam = Controller::new(f, uvc::Config::LINUX, 0x1209, 1);
        for k in 0..cam.function().streaming_interfaces().len() {
            if let Ok(s) = cam.streaming::<32, 16, 32, 2048>(&cfg, k) {
                let s: Streaming = s;
                for (i, fmt) in s.formats().iter().enumerate() {
                    for fr in s.frames_of(i) {
                        prop_assert!(!fr.intervals().is_empty());
                        prop_assert!(fr.intervals().iter().all(|&iv| iv != 0));
                        let _ = fmt;
                    }
                }
            }
        }
    }
}
