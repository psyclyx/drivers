//! Streams against the model camera: Linux's request sequences
//! (`uvc_video_init`, `uvc_probe_video`, commit, altsetting), format and
//! interval negotiation, byte-exact frames over isochronous and bulk
//! endpoints for uncompressed, MJPEG and frame-based H.264 formats, stop,
//! and the device bugs and faults Linux works around.

mod common;

use common::*;
use uvc::wire::request::{Query, RequestError, vs as vs_cs};
use uvc::{Error, ErrorExt, Fault, FormatRequest, FourCc, State, Transport, Wait};
use uvc_model::{Fault as CamFault, ModelConfig, Transport as CamTransport, frame_bytes};

/// The VS class requests the camera saw, as (query, selector).
fn vs_requests(w: &World) -> Vec<(Query, u8)> {
    w.camera(|c| {
        c.requests
            .iter()
            .filter(|r| r.interface == 1)
            .map(|r| (r.query, r.selector))
            .collect()
    })
}

#[test]
fn video_init_follows_linux() {
    let mut w = camera_world(ModelConfig::new());
    let (cam, s) = bring_up(&mut w);
    // GET_INFO for each standard control (13), then the VS sequence.
    let infos = w.camera(|c| {
        c.requests
            .iter()
            .filter(|r| r.query == Query::GetInfo)
            .count()
    });
    assert_eq!(infos, 13);
    assert_eq!(
        vs_requests(&w),
        [
            (Query::GetDef, vs_cs::PROBE),
            (Query::SetCur, vs_cs::PROBE),
            (Query::GetCur, vs_cs::PROBE),
        ]
    );
    assert_eq!(
        (s.state, s.cur_format, s.cur_frame),
        (State::Configured, 0, 0)
    );
    assert_eq!((s.ctrl.format_index, s.ctrl.frame_index), (1, 1));
    // UVC 1.1: a 34-byte control carrying the device clock.
    assert_eq!(s.ctrl.clock_frequency, 48_000_000);
    assert_eq!(*cam.detected(), uvc::Detected::default());
}

#[test]
fn negotiate_and_capture_yuyv_isoch() {
    let cfg = ModelConfig::new();
    let mut w = camera_world(cfg.clone());
    let (mut cam, mut s) = bring_up(&mut w);
    let sim = w.sim.clone();
    let n = sim
        .run(cam.set_format(&mut w.bus(), &mut s, yuyv(320, 240)))
        .unwrap();
    assert_eq!(
        (n.fourcc, n.width, n.height, n.bytes_per_line),
        (FourCc::YUYV, 320, 240, 640)
    );
    assert_eq!(n.size_image, 153_600);
    // uvc_probe_video: SET, GET_MIN, GET_MAX, SET, GET_CUR.
    let seq = vs_requests(&w);
    assert_eq!(
        &seq[3..],
        [
            (Query::SetCur, vs_cs::PROBE),
            (Query::GetMin, vs_cs::PROBE),
            (Query::GetMax, vs_cs::PROBE),
            (Query::SetCur, vs_cs::PROBE),
            (Query::GetCur, vs_cs::PROBE),
        ]
    );
    // The probe asked for the default interval with "frame interval" hinted
    // and the best quality GET_MAX offered.
    let asked = w.camera(|c| c.probes_set.clone());
    assert_eq!((asked[1].hint, asked[1].frame_interval), (1, 333_333));
    assert_eq!(asked[2].comp_quality, 10_000);
    let started = sim.run(cam.start(&mut w.bus(), &mut s)).unwrap();
    // 153600 B at 30 fps over 8000 microframes/s + 12: alt 3 (1024 B).
    assert_eq!(
        started.transport,
        Transport::Isoch {
            alt: 3,
            packet: 1024,
            packets_per_urb: 32
        }
    );
    assert_eq!(w.camera(|c| c.alt), 3);
    assert_eq!(s.state, State::Streaming);
    let mut app = App::new(&w, &cam, &started, 3, 64);
    app.run_until(&mut w, 4, UFRAME, 4000);
    assert!(app.done.len() >= 4, "{} frames", app.done.len());
    for (i, (f, bytes)) in app.done.iter().take(4).enumerate() {
        assert!(!f.error, "frame {i} damaged");
        assert_eq!(f.sequence, i as u32);
        assert_eq!(*bytes, frame_bytes(&cfg, 1, 2, i as u32), "frame {i}");
    }
    sim.run(cam.stop(&mut w.bus(), &mut s, &started)).unwrap();
    assert_eq!((w.camera(|c| c.alt), s.state), (0, State::Stopped));
}

#[test]
fn mjpeg_and_h264_frames() {
    let cfg = ModelConfig::new();
    let mut w = camera_world(cfg.clone());
    let (mut cam, mut s) = bring_up(&mut w);
    let sim = w.sim.clone();
    for (fourcc, format, frame, (wd, ht)) in [
        (FourCc::MJPEG, 3, 1, (640, 480)),
        (FourCc::H264, 4, 1, (320, 240)),
    ] {
        let n = sim
            .run(cam.set_format(
                &mut w.bus(),
                &mut s,
                FormatRequest {
                    fourcc,
                    width: wd,
                    height: ht,
                },
            ))
            .unwrap();
        assert_eq!(n.fourcc, fourcc);
        let started = sim.run(cam.start(&mut w.bus(), &mut s)).unwrap();
        assert!(started.compressed);
        let mut app = App::new(&w, &cam, &started, 3, 64);
        app.run_until(&mut w, 3, UFRAME, 4000);
        assert!(app.done.len() >= 3);
        // Compressed frames vary in size and are not errors when short.
        let base = app.done[0].0.sequence;
        let start_n = w.camera(|c| c.frames_sent) - app.done.len() as u32;
        for (f, bytes) in &app.done {
            assert!(!f.error);
            let k = start_n + (f.sequence - base);
            assert_eq!(*bytes, frame_bytes(&cfg, format, frame, k));
        }
        sim.run(cam.stop(&mut w.bus(), &mut s, &started)).unwrap();
    }
}

#[test]
fn frame_interval_and_continuous_range() {
    let mut w = camera_world(ModelConfig::new());
    let (mut cam, mut s) = bring_up(&mut w);
    let sim = w.sim.clone();
    sim.run(cam.set_format(&mut w.bus(), &mut s, yuyv(640, 480)))
        .unwrap();
    let iv = sim
        .run(cam.set_frame_interval(&mut w.bus(), &mut s, 600_000))
        .unwrap();
    assert_eq!(iv, 666_666);
    assert_eq!(s.ctrl.frame_interval, 666_666);
    // MJPEG 320x240 has a continuous range: 166666 + k*166667.
    sim.run(cam.set_format(
        &mut w.bus(),
        &mut s,
        FormatRequest {
            fourcc: FourCc::MJPEG,
            width: 320,
            height: 240,
        },
    ))
    .unwrap();
    let iv = sim
        .run(cam.set_frame_interval(&mut w.bus(), &mut s, 500_000))
        .unwrap();
    assert_eq!(iv, 500_000);
    // An unknown fourcc falls back to the default format (YUYV).
    let n = sim
        .run(cam.try_format(
            &mut w.bus(),
            &s,
            FormatRequest {
                fourcc: FourCc::new(b'X', b'X', b'X', b'X'),
                width: 600,
                height: 400,
            },
        ))
        .unwrap();
    assert_eq!((n.fourcc, n.width), (FourCc::YUYV, 640));
}

#[test]
fn bulk_capture_and_stop_clears_halt() {
    let cfg = ModelConfig::new().bulk(512, 16 * 1024);
    let mut w = camera_world(cfg.clone());
    let (mut cam, mut s) = bring_up(&mut w);
    let sim = w.sim.clone();
    sim.run(cam.set_format(&mut w.bus(), &mut s, yuyv(320, 240)))
        .unwrap();
    let started = sim.run(cam.start(&mut w.bus(), &mut s)).unwrap();
    assert_eq!(
        started.transport,
        Transport::Bulk {
            max_packet: 512,
            max_payload: 16_384,
            transfer: 16_384
        }
    );
    let mut app = App::new(&w, &cam, &started, 3, 5);
    app.run_until(&mut w, 3, UFRAME, 4000);
    assert!(app.done.len() >= 3);
    for (i, (f, bytes)) in app.done.iter().take(3).enumerate() {
        assert!(!f.error);
        assert_eq!(*bytes, frame_bytes(&cfg, 1, 2, i as u32), "frame {i}");
    }
    sim.run(cam.stop(&mut w.bus(), &mut s, &started)).unwrap();
    assert_eq!(w.camera(|c| c.halt_clears), 1);
}

#[test]
fn bulk_payload_ending_on_a_transfer_boundary() {
    // 154 * 1000 + 2 header bytes: payloads end mid-transfer and on a
    // boundary (the camera closes those with a ZLP).
    let cfg = ModelConfig::new().bulk(64, 2048);
    let mut w = camera_world(cfg.clone());
    let (mut cam, mut s) = bring_up(&mut w);
    let sim = w.sim.clone();
    sim.run(cam.set_format(&mut w.bus(), &mut s, yuyv(320, 240)))
        .unwrap();
    let started = sim.run(cam.start(&mut w.bus(), &mut s)).unwrap();
    let mut app = App::new(&w, &cam, &started, 2, 5);
    app.run_until(&mut w, 2, UFRAME, 20_000);
    assert!(app.done.len() >= 2);
    for (i, (f, bytes)) in app.done.iter().take(2).enumerate() {
        assert!(!f.error);
        assert_eq!(*bytes, frame_bytes(&cfg, 1, 2, i as u32));
    }
}

#[test]
fn lost_packets_and_error_bit_damage_frames() {
    let cfg = ModelConfig::new();
    let mut w = camera_world(cfg);
    let (mut cam, mut s) = bring_up(&mut w);
    let sim = w.sim.clone();
    sim.run(cam.set_format(&mut w.bus(), &mut s, yuyv(320, 240)))
        .unwrap();
    let started = sim.run(cam.start(&mut w.bus(), &mut s)).unwrap();
    let mut app = App::new(&w, &cam, &started, 3, 64);
    app.run_until(&mut w, 1, UFRAME, 4000);
    w.camera(|c| c.inject(CamFault::LosePackets(2)));
    app.run_until(&mut w, 2, UFRAME, 4000);
    w.camera(|c| c.inject(CamFault::ErrorBit));
    app.run_until(&mut w, 4, UFRAME, 4000);
    let errs: Vec<bool> = app.done.iter().take(4).map(|(f, _)| f.error).collect();
    assert_eq!(errs, [false, true, true, false]);
    assert_eq!(app.cap.lost, 2);
}

#[test]
fn device_without_fid_or_eof() {
    // A STREAM_NO_FID device (the HP Webcam HD 2300 row): EOF ends frames.
    let mut mc = ModelConfig::new();
    mc.fid = false;
    mc.vendor = 0x03f0;
    mc.product = 0xe207;
    let mut w = camera_world(mc.clone());
    let (mut cam, mut s) = bring_up(&mut w);
    let sim = w.sim.clone();
    sim.run(cam.set_format(&mut w.bus(), &mut s, yuyv(320, 240)))
        .unwrap();
    let started = sim.run(cam.start(&mut w.bus(), &mut s)).unwrap();
    let mut app = App::new(&w, &cam, &started, 3, 64);
    app.run_until(&mut w, 3, UFRAME, 4000);
    for (i, (f, bytes)) in app.done.iter().take(3).enumerate() {
        assert!(!f.error);
        assert_eq!(*bytes, frame_bytes(&mc, 1, 2, i as u32));
    }
    // A device without EOF: the FID toggle ends the frame.
    let mut mc = ModelConfig::new();
    mc.eof = false;
    let mut w = camera_world(mc.clone());
    let (mut cam, mut s) = bring_up(&mut w);
    sim_run_format(&mut w, &mut cam, &mut s);
    let started = w.sim.clone().run(cam.start(&mut w.bus(), &mut s)).unwrap();
    let mut app = App::new(&w, &cam, &started, 3, 64);
    app.run_until(&mut w, 3, UFRAME, 4000);
    for (i, (f, bytes)) in app.done.iter().take(3).enumerate() {
        assert!(!f.error);
        assert_eq!(*bytes, frame_bytes(&mc, 1, 2, i as u32));
    }
}

fn sim_run_format(w: &mut World, cam: &mut uvc::Controller, s: &mut uvc::Streaming) {
    let sim = w.sim.clone();
    sim.run(cam.set_format(&mut w.bus(), s, yuyv(320, 240)))
        .unwrap();
}

#[test]
fn probe_quirks_and_workarounds() {
    // PROBE_MINMAX (LogiLink 0416:a91a): no GET_MIN/GET_MAX.
    let mut mc = ModelConfig::new();
    mc.vendor = 0x0416;
    mc.product = 0xa91a;
    let mut w = camera_world(mc);
    let (mut cam, mut s) = bring_up(&mut w);
    sim_run_format(&mut w, &mut cam, &mut s);
    assert!(
        !vs_requests(&w)
            .iter()
            .any(|(q, _)| matches!(q, Query::GetMin | Query::GetMax))
    );
    // PROBE_DEF (Dell XPS m1530): no GET_DEF at init.
    let mut mc = ModelConfig::new();
    mc.vendor = 0x05a9;
    mc.product = 0x2640;
    let mut w = camera_world(mc);
    bring_up(&mut w);
    assert_eq!(vs_requests(&w)[0], (Query::GetCur, vs_cs::PROBE));
    // A device that stalls GET_DEF: init goes on with GET_CUR.
    let mut mc = ModelConfig::new();
    mc.probe_def = false;
    let mut w = camera_world(mc);
    let (cam, _) = bring_up(&mut w);
    assert!(cam.detected().probe_def_unsupported);
    // GET_MIN/MAX answering wCompQuality only.
    let mut mc = ModelConfig::new();
    mc.minmax_two_bytes = true;
    let mut w = camera_world(mc);
    let (mut cam, mut s) = bring_up(&mut w);
    sim_run_format(&mut w, &mut cam, &mut s);
    assert!(cam.detected().probe_minmax_workaround);
    // A sign-extended bandwidth is repaired.
    let mut mc = ModelConfig::new();
    mc.sign_extend_bandwidth = true;
    let mut w = camera_world(mc);
    let (mut cam, mut s) = bring_up(&mut w);
    let n = w
        .sim
        .clone()
        .run(cam.set_format(&mut w.bus(), &mut s, yuyv(320, 240)))
        .unwrap();
    assert!(n.ctrl.max_payload_transfer_size < 0x1_0000);
}

#[test]
fn fix_bandwidth_quirk_estimates() {
    // Foxlink 05c8:0403: FIX_BANDWIDTH; the device claims all 3072 bytes.
    let mut mc = ModelConfig::new();
    mc.vendor = 0x05c8;
    mc.product = 0x0403;
    mc.payload_override = Some(3072);
    let mut w = camera_world(mc);
    let (mut cam, mut s) = bring_up(&mut w);
    let n = w
        .sim
        .clone()
        .run(cam.set_format(&mut w.bus(), &mut s, yuyv(320, 240)))
        .unwrap();
    // 320*240/8*16 * 31 / 1000 / 8 + 12 = 607, then at least 1024.
    assert_eq!(n.ctrl.max_payload_transfer_size, 1024);
    let started = w.sim.clone().run(cam.start(&mut w.bus(), &mut s)).unwrap();
    assert!(matches!(started.transport, Transport::Isoch { alt: 3, .. }));
}

#[test]
fn stalled_probe_reports_the_error_code() {
    let mut w = camera_world(ModelConfig::new());
    let (mut cam, mut s) = bring_up(&mut w);
    w.camera(|c| c.inject(CamFault::StallProbe));
    let e = w
        .sim
        .clone()
        .run(cam.set_format(&mut w.bus(), &mut s, yuyv(320, 240)))
        .unwrap_err();
    // Probe/commit errors are the stall itself; Linux reads the error code
    // only for unit controls.
    assert!(e.is_stall(), "{e:?}");
    assert_eq!(s.state, State::Configured);
    // A stalled commit fails the start and leaves the interface alone.
    w.camera(|c| c.inject(CamFault::StallCommit));
    let e = w
        .sim
        .clone()
        .run(cam.start(&mut w.bus(), &mut s))
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Device(Fault::Transfer {
                during: Wait::Commit,
                ..
            })
        ),
        "{e:?}"
    );
    assert_eq!(w.camera(|c| c.alt), 0);
    let _ = RequestError::None;
}

#[test]
fn restart_after_stop() {
    let cfg = ModelConfig::new();
    let mut w = camera_world(cfg.clone());
    let (mut cam, mut s) = bring_up(&mut w);
    let sim = w.sim.clone();
    sim.run(cam.set_format(&mut w.bus(), &mut s, yuyv(320, 240)))
        .unwrap();
    for _ in 0..2 {
        let started = sim.run(cam.start(&mut w.bus(), &mut s)).unwrap();
        let mut app = App::new(&w, &cam, &started, 2, 64);
        app.run_until(&mut w, 2, UFRAME, 4000);
        assert!(app.done.len() >= 2 && app.done.iter().all(|(f, _)| !f.error));
        sim.run(cam.stop(&mut w.bus(), &mut s, &started)).unwrap();
    }
    // Starting twice is refused.
    let started = sim.run(cam.start(&mut w.bus(), &mut s)).unwrap();
    assert!(sim.run(cam.start(&mut w.bus(), &mut s)).is_err());
    sim.run(cam.stop(&mut w.bus(), &mut s, &started)).unwrap();
}

#[test]
fn unplug_mid_stream() {
    let mut w = camera_world(ModelConfig::new());
    let (mut cam, mut s) = bring_up(&mut w);
    let sim = w.sim.clone();
    sim.run(cam.set_format(&mut w.bus(), &mut s, yuyv(320, 240)))
        .unwrap();
    let started = sim.run(cam.start(&mut w.bus(), &mut s)).unwrap();
    let mut app = App::new(&w, &cam, &started, 2, 64);
    app.run_until(&mut w, 1, UFRAME, 4000);
    w.host.with(|m, _| m.detach(1));
    app.run_until(&mut w, 100, UFRAME, 50);
    assert_eq!(app.stopped, Some(usb::TransferError::Disconnected));
    assert!(app.cap.reassembler().is_stopped());
    let mut back = 0;
    while app.cap.take_queued().is_some() {
        back += 1;
    }
    assert!(back >= 1);
    let e = sim
        .run(cam.stop(&mut w.bus(), &mut s, &started))
        .unwrap_err();
    assert!(e.is_gone(), "{e:?}");
    let _ = CamTransport::Isoch(vec![]);
}

#[test]
fn camera_that_stops_answering() {
    let mut w = camera_world(ModelConfig::new());
    let (mut cam, mut s) = bring_up(&mut w);
    let sim = w.sim.clone();
    sim.run(cam.set_format(&mut w.bus(), &mut s, yuyv(320, 240)))
        .unwrap();
    let started = sim.run(cam.start(&mut w.bus(), &mut s)).unwrap();
    let mut app = App::new(&w, &cam, &started, 2, 64);
    app.run_until(&mut w, 1, UFRAME, 4000);
    let before = app.done.len();
    w.camera(uvc_model::UvcCamera::vanish);
    for _ in 0..200 {
        app.step(&mut w, UFRAME);
    }
    // Every packet is lost; nothing more completes undamaged.
    assert!(app.cap.lost > 100);
    assert!(app.done[before..].iter().all(|(f, _)| f.error));
    // Control requests stall, and so does the error-code request.
    let e = sim
        .run(cam.get(
            &mut w.bus(),
            uvc_model::PROCESSING_ID,
            uvc::wire::request::pu::BRIGHTNESS,
            Query::GetCur,
        ))
        .unwrap_err();
    assert!(e.is_stall(), "{e:?}");
}
