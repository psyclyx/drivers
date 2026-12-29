//! Attach: descriptor parsing of the model camera through `halos-usb`'s
//! real enumeration (VC topology, chain, status endpoint, VS formats,
//! frames, intervals, still image frame, altsettings), the quirk lookup,
//! and the control set the chain instantiates.

#![allow(clippy::many_single_char_names)]

mod common;

use common::*;
use usb::wire::ch9::Speed;
use uvc::wire::request::{ct, pu};
use uvc::wire::vc::tt;
use uvc::{Config, ControlFlags, EntityKind, FourCc, UsbIds, UvcQuirks};
use uvc_model::{
    CAMERA_ID, EXTENSION_ID, ModelConfig, OUTPUT_ID, PROCESSING_ID, STATUS_EP, STREAM_EP, XU_GUID,
};

#[test]
fn topology_and_chain() {
    let w = camera_world(ModelConfig::new());
    let cam = w.controller().unwrap();
    let f = cam.function();
    assert_eq!(
        (f.control_interface, f.uvc_version, f.clock_frequency),
        (0, 0x0110, 48_000_000)
    );
    assert_eq!(f.streaming_interfaces(), [1]);
    let kinds: Vec<_> = f.entities().iter().map(|e| (e.id, e.kind)).collect();
    assert_eq!(
        kinds,
        [
            (CAMERA_ID, EntityKind::Camera),
            (PROCESSING_ID, EntityKind::Processing),
            (EXTENSION_ID, EntityKind::Extension),
            (OUTPUT_ID, EntityKind::Output(tt::STREAMING)),
        ]
    );
    // The streaming output terminal lives in its own id namespace.
    assert_eq!(f.entities()[3].id16, 0x8000 | u16::from(OUTPUT_ID));
    assert_eq!(f.entities()[2].guid, XU_GUID);
    // One chain: OT <- XU <- PU <- CT, every entity in it.
    assert_eq!(f.chains().len(), 1);
    assert!(f.entities().iter().all(|e| e.chain == 1));
    assert_eq!(f.chains()[0].processing, Some(1));
    assert!(f.chain_for_terminal(OUTPUT_ID).is_some());
    let st = f.status.unwrap();
    assert_eq!((st.desc.address, st.interval), (STATUS_EP, 8));
    assert_eq!(uvc::function::status_max_transfer(w.cfg(), 0), Some(16));
    // Controls: 5 camera, 8 processing, 2 extension (no table info yet).
    let c = cam.controls().all();
    assert_eq!(c.len(), 15);
    let b = c
        .iter()
        .find(|c| c.entity == PROCESSING_ID && c.selector == pu::BRIGHTNESS)
        .unwrap();
    assert_eq!((b.size, b.index, b.initialized), (2, 0, true));
    assert!(b.flags.contains(ControlFlags::GET_RANGE));
    let e = c
        .iter()
        .find(|c| c.entity == CAMERA_ID && c.selector == ct::EXPOSURE_TIME_ABSOLUTE)
        .unwrap();
    assert_eq!(e.size, 4);
    let x: Vec<_> = c
        .iter()
        .filter(|c| c.entity == EXTENSION_ID)
        .map(|c| (c.selector, c.initialized))
        .collect();
    assert_eq!(x, [(1, false), (2, false)]);
}

#[test]
fn streaming_formats_and_frames() {
    let w = camera_world(ModelConfig::new());
    let cam = w.controller().unwrap();
    let s: uvc::Streaming = cam.streaming(w.cfg(), 0).unwrap();
    assert_eq!(
        (s.interface, s.header.endpoint, s.header.terminal_link),
        (1, STREAM_EP, OUTPUT_ID)
    );
    assert_eq!(s.header.still_capture_method, 2);
    let f: Vec<_> = s
        .formats()
        .iter()
        .map(|f| (f.index, f.fourcc, f.bpp, f.compressed))
        .collect();
    assert_eq!(
        f,
        [
            (1, FourCc::YUYV, 16, false),
            (2, FourCc::NV12, 12, false),
            (3, FourCc::MJPEG, 0, true),
            (4, FourCc::H264, 16, true),
        ]
    );
    let yuy2 = s.frames_of(0);
    assert_eq!(
        (yuy2[0].width, yuy2[0].height, yuy2[0].max_buffer_size),
        (640, 480, 614_400)
    );
    assert_eq!(yuy2[0].intervals(), [333_333, 666_666, 1_000_000]);
    assert_eq!(yuy2[1].intervals(), [333_333, 666_666]);
    // NV12: bpp 12 -> 320*240*12/8.
    assert_eq!(s.frames_of(1)[0].max_buffer_size, 115_200);
    // MJPEG: continuous 320x240 range with its default clamped inside.
    let m = s.frames_of(2)[1];
    assert_eq!(
        (m.interval_type, m.intervals()),
        (0, &[166_666, 1_000_000, 166_667][..])
    );
    assert_eq!(m.default_interval, 333_333);
    // The MJPEG format's still image frame descriptor.
    assert_eq!(
        s.formats()[2].still.unwrap().sizes(),
        [(640, 480), (320, 240)]
    );
    assert_eq!(s.formats()[0].color.matrix, 4);
    // Altsettings 1..=5 with 128..3072 bytes per microframe.
    let a: Vec<_> = s.altsettings().iter().map(|a| (a.alt, a.psize)).collect();
    assert_eq!(a, [(1, 128), (2, 512), (3, 1024), (4, 2048), (5, 3072)]);
    assert_eq!((s.num_altsettings, s.maxpsize), (6, 3072));
    assert!(!s.is_bulk());
}

#[test]
fn bulk_camera_and_uvc15() {
    let mut mc = ModelConfig::new().bulk(512, 16 * 1024);
    mc.uvc_version = 0x0150;
    let w = camera_world(mc);
    let cam = w.controller().unwrap();
    assert_eq!(cam.function().uvc_version, 0x0150);
    let s: uvc::Streaming = cam.streaming(w.cfg(), 0).unwrap();
    assert!(s.is_bulk());
    assert_eq!(s.altsettings()[0].endpoint.maxp(), 512);
    // A 1.5 processing unit: 3-byte bmControls, still the same 8 controls.
    assert_eq!(
        cam.controls()
            .all()
            .iter()
            .filter(|c| c.entity == PROCESSING_ID)
            .count(),
        8
    );
}

#[test]
fn full_speed_and_quirk_rows() {
    let mut mc = ModelConfig::new();
    mc.speed = Speed::Full;
    mc.transport = uvc_model::Transport::Isoch(vec![128, 512, 1023]);
    // The HP Webcam HD 2300 row: STREAM_NO_FID.
    mc.vendor = 0x03f0;
    mc.product = 0xe207;
    let w = camera_world(mc);
    assert_eq!(w.driver_config().quirks(), UvcQuirks::STREAM_NO_FID);
    let cam = w.controller().unwrap();
    let s: uvc::Streaming = cam.streaming(w.cfg(), 0).unwrap();
    assert_eq!(s.maxpsize, 1023);
    assert_eq!(cam.function().status.unwrap().interval, 16);
    // Config::for_usb refuses what Linux would not bind.
    let ids = UsbIds {
        vendor: 1,
        product: 2,
        bcd_device: 0,
        class: 0xff,
        sub_class: 1,
        protocol: 0,
    };
    assert_eq!(Config::for_usb(&ids), None);
}
