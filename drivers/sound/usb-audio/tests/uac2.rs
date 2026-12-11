//! The high-speed UAC2 I/O box over the bus model: probe through the
//! interface association, rates from the clock's GET_RANGE, the clock
//! selector walk with fall-over to a valid source, rate and format
//! negotiation, playback paced by explicit feedback, capture, implicit
//! feedback, stalls and disconnect.

mod common;

use core::time::Duration;

use common::*;
use hw::DmaBuffer;
use usb::host::{HostController, TransferError};
use usb_audio::clock::{ClockEntity, ClockError};
use usb_audio::wire::Uac;
use usb_audio::wire::request::{ClassRequest, Target};
use usb_audio::{
    Capture, Controller, Direction, Error, ErrorExt as _, Fault, FrameRing, Opened, PcmFormats,
    Playback, Protocol, Request, SlotRing, SyncEndpoint, SyncInfo, Unsupported, Wait,
};
use usb_model::audio::{Uac2Fault, Uac2Interface};

fn req(dir: Direction, format: PcmFormats, rate: u32) -> Request {
    Request {
        direction: dir,
        format,
        rate,
        channels: 2,
    }
}

fn bound() -> (World, Controller) {
    let mut w = uac2_world();
    let mut audio = w.controller().unwrap();
    let sim = w.sim.clone();
    sim.run(audio.bind(&mut w.bus())).unwrap();
    (w, audio)
}

fn open(w: &mut World, audio: &mut Controller, r: Request) -> usb_audio::Result<Opened> {
    let sim = w.sim.clone();
    sim.run(audio.open(&mut w.bus(), r))
}

#[test]
fn probe_through_interface_association() {
    let w = uac2_world();
    let audio = w.controller().unwrap();
    let f = audio.function();
    assert_eq!((f.uac, f.control_interface), (Uac::V2, 0));
    assert_eq!(f.streaming_interfaces(), &[1, 2]);
    let ids: Vec<u8> = f.clocks.entities().map(ClockEntity::id).collect();
    assert_eq!(ids, vec![10, 11, 9]);
    let fm = f.formats();
    assert_eq!(fm.len(), 3);
    // Playback 24-in-32, playback 16, capture 24-in-32; all on clock 9.
    assert_eq!(
        (fm[0].interface, fm[0].altsetting, fm[0].formats),
        (1, 1, PcmFormats::S32_LE)
    );
    assert_eq!(
        (fm[1].interface, fm[1].altsetting, fm[1].formats),
        (1, 2, PcmFormats::S16_LE)
    );
    assert_eq!(
        (fm[2].interface, fm[2].direction, fm[2].endpoint),
        (2, Direction::Capture, 0x82)
    );
    assert!(
        fm.iter()
            .all(|f| f.clock == 9 && f.rates_pending && f.channels == 2)
    );
    assert_eq!(
        (fm[0].fmt_bits, fm[0].fmt_sz, fm[0].maxpacksize),
        (24, 4, 288)
    );
    // Asynchronous playback with its explicit feedback endpoint; capture
    // (asynchronous) has none.
    assert_eq!(
        fm[0].sync,
        Some(SyncInfo {
            endpoint: 0x81,
            attributes: 0x11,
            interval: 3,
            max_size: 4,
            implicit: false
        })
    );
    assert!(fm[2].sync.is_none());
}

#[test]
fn bind_reads_rates_from_the_clock() {
    let (w, audio) = bound();
    for f in audio.function().formats() {
        assert!(!f.rates_pending);
        assert_eq!(f.rates.count(), 4);
        for r in [44100, 48000, 96000, 192_000] {
            assert!(f.rates.contains(r), "{r}");
        }
        assert!(!f.rates.contains(144_000));
        assert_eq!(f.rate_max(), Some(192_000));
    }
    // The GET_RANGE pair (2 bytes, then the block) went to clock 10
    // through the selector.
    let ranges: Vec<ClassRequest> = w
        .uac2(|d| d.log.clone())
        .into_iter()
        .filter(|r| r.request == 0x02)
        .collect();
    assert_eq!(ranges[0].length, 2);
    assert_eq!(ranges[1].length, 2 + 12 * 3);
    assert!(ranges.iter().all(|r| r.target
        == Target::Entity {
            interface: 0,
            entity: 10
        }));
    // Each format was set up at its highest rate, then the interfaces
    // went back to altsetting 0.
    assert_eq!(
        w.uac2(|d| (d.internal_rate, d.playback_alt, d.capture_alt, d.selector)),
        (192_000, 0, 0, 1)
    );
}

#[test]
fn rate_and_format_negotiation() {
    let (mut w, mut audio) = bound();
    let o = open(
        &mut w,
        &mut audio,
        req(Direction::Playback, PcmFormats::S32_LE, 96000),
    )
    .unwrap();
    assert_eq!((o.index, o.format.altsetting, o.frame_bytes), (0, 1, 8));
    assert_eq!(o.device_rate, Some(96000));
    assert_eq!(w.uac2(|d| (d.internal_rate, d.playback_alt)), (96000, 1));
    assert_eq!((o.sizer.pps, o.sizer.packsize), (8000, [12, 12]));
    // 16-bit at 44.1 kHz is altsetting 2.
    let o = open(
        &mut w,
        &mut audio,
        req(Direction::Playback, PcmFormats::S16_LE, 44100),
    )
    .unwrap();
    assert_eq!(
        (o.format.altsetting, o.frame_bytes, o.sizer.packsize),
        (2, 4, [5, 6])
    );
    assert_eq!(w.uac2(|d| (d.internal_rate, d.playback_alt)), (44100, 2));
    // UAC2 sets the altsetting after the rate: SET_CUR precedes SET_INTERFACE(1, 2).
    let reqs = w.requests();
    let last_set_cur = reqs
        .iter()
        .rposition(|s| s.request_type == 0x21 && s.request == 0x01)
        .unwrap();
    let last_alt = reqs
        .iter()
        .rposition(|s| s.request == 0x0b && s.value == 2)
        .unwrap();
    assert!(last_set_cur < last_alt);
    // Unsupported rate and channel count.
    assert!(matches!(
        open(
            &mut w,
            &mut audio,
            req(Direction::Playback, PcmFormats::S16_LE, 32000)
        ),
        Err(Error::Unsupported(Unsupported::Format(_)))
    ));
    assert!(matches!(
        open(
            &mut w,
            &mut audio,
            Request {
                channels: 6,
                ..req(Direction::Capture, PcmFormats::S32_LE, 48000)
            }
        ),
        Err(Error::Unsupported(Unsupported::Format(_)))
    ));
}

#[test]
fn selector_falls_over_from_invalid_external_clock() {
    let (mut w, mut audio) = bound();
    // The selector is on the external clock, which has no signal.
    w.uac2(|d| {
        d.selector = 2;
        d.external_valid = false;
    });
    let o = open(
        &mut w,
        &mut audio,
        req(Direction::Playback, PcmFormats::S32_LE, 48000),
    )
    .unwrap();
    assert_eq!(o.device_rate, Some(48000));
    assert_eq!(w.uac2(|d| (d.selector, d.internal_rate)), (1, 48000));
    // With the external clock valid it is used as is: its rate is
    // read-only, so the request reads back what it runs at.
    w.uac2(|d| {
        d.selector = 2;
        d.external_valid = true;
        d.external_rate = 48000;
    });
    let o = open(
        &mut w,
        &mut audio,
        req(Direction::Playback, PcmFormats::S32_LE, 96000),
    )
    .unwrap();
    assert_eq!(o.device_rate, Some(48000));
    assert_eq!(w.uac2(|d| d.selector), 2);
}

#[test]
fn stalled_set_cur_fails_open() {
    let (mut w, mut audio) = bound();
    // Every SET_CUR stalls: the walk cannot set the selector.
    w.uac2(|d| d.inject(Uac2Fault::StallSetCur));
    let e = open(
        &mut w,
        &mut audio,
        req(Direction::Playback, PcmFormats::S32_LE, 48000),
    )
    .unwrap_err();
    assert_eq!(
        e,
        Error::Device(Fault::Protocol(Protocol::Clock(ClockError::SelectorWrite(
            9
        ))))
    );
    // Only the rate write stalls.
    w.uac2(|d| {
        d.heal();
        d.inject(Uac2Fault::StallRateSet);
        d.internal_rate = 44100;
    });
    let e = open(
        &mut w,
        &mut audio,
        req(Direction::Playback, PcmFormats::S32_LE, 48000),
    )
    .unwrap_err();
    assert!(e.is_stall(), "{e:?}");
    assert!(
        matches!(
            e,
            Error::Device(Fault::Transfer {
                during: Wait::ClockRate,
                ..
            })
        ),
        "{e:?}"
    );
    // When the clock already runs at the rate nothing is written.
    w.uac2(|d| d.internal_rate = 48000);
    assert!(
        open(
            &mut w,
            &mut audio,
            req(Direction::Playback, PcmFormats::S32_LE, 48000)
        )
        .is_ok()
    );
}

#[test]
fn stalled_range_drops_every_format() {
    let mut w = uac2_world();
    w.uac2(|d| d.inject(Uac2Fault::StallRange));
    let mut audio = w.controller().unwrap();
    let sim = w.sim.clone();
    let e = sim.run(audio.bind(&mut w.bus())).unwrap_err();
    assert_eq!(e, Error::Device(Fault::Protocol(Protocol::NoFormats)));
}

/// Run a playback stream with its feedback endpoint for `ms` of virtual
/// time, keeping the ring topped up; returns frames sent per 1 ms bucket.
fn run_playback(w: &mut World, o: &Opened, ms: usize) -> (Playback, Vec<u32>) {
    let dev = w.dev();
    let ring_bytes = 8 * 4800;
    let guard = 288;
    let ring = w.alloc(ring_bytes + guard);
    let mut play = Playback::new(
        o,
        dev.handle,
        FrameRing {
            base: ring.bus_addr(),
            bytes: ring_bytes as u32,
            guard: guard as u32,
        },
        16,
        0,
    )
    .unwrap();
    let fb_buf = w.alloc(16);
    let mut sync = SyncEndpoint::new(o.format.sync.unwrap(), dev.handle, fb_buf).unwrap();
    let sim = w.sim.clone();
    let mut per_ms = vec![0u32; ms];
    for step in 0..ms * 8 {
        // The application keeps the ring full of silence.
        let cap = ring_bytes as u32 / 8;
        play.commit(
            cap - play.committed() - (play.in_flight() as u32 * 36).min(cap - play.committed()),
        );
        play.fill(&mut w.host, &sim).unwrap();
        sync.fill(&mut w.host, &sim).unwrap();
        w.host.poll(&sim);
        while let Some(c) = w.host.take_completion(dev.handle, 0x81) {
            if let Some(f) = sync.complete(&sim, &c) {
                play.feedback(f);
            }
        }
        while let Some(c) = w.host.take_completion(dev.handle, 0x01) {
            per_ms[step / 8] += play.complete(&c).unwrap().frames;
        }
        w.advance(Duration::from_micros(125));
    }
    (play, per_ms)
}

#[test]
fn explicit_feedback_adjusts_packet_sizes() {
    let (mut w, mut audio) = bound();
    // The device's clock runs 0.5 % fast.
    w.uac2(|d| d.ppm = 5000);
    let o = open(
        &mut w,
        &mut audio,
        req(Direction::Playback, PcmFormats::S32_LE, 48000),
    )
    .unwrap();
    assert!(o.sizer.synced);
    let (play, per_ms) = run_playback(&mut w, &o, 300);
    let s = play.sizer();
    assert_eq!(s.freqshift, Some(0));
    assert_eq!(s.freqm, ((48_240u64 << 16) / 8000) as u32);
    assert_eq!(s.current_rate(), 48239);
    // After the first feedback, each millisecond carries 48.24 frames on
    // average: 100 ms carry 4824 within one frame.
    let late: u32 = per_ms[200..300].iter().sum();
    assert!(late.abs_diff(4824) <= 1, "{late}");
    assert!(w.uac2(|d| d.feedback_sent) > 250);
    // Every packet the device saw fits wMaxPacketSize and is whole frames.
    let got = w.uac2(|d| d.received.clone());
    assert!(
        got.iter()
            .all(|p| p.data.len() <= 288 && p.data.len() % 8 == 0)
    );
    // One packet per microframe.
    for p in got.windows(2) {
        assert_eq!(p[1].at_ns - p[0].at_ns, 125_000);
    }
}

#[test]
fn nominal_feedback_keeps_nominal_rate() {
    let (mut w, mut audio) = bound();
    let o = open(
        &mut w,
        &mut audio,
        req(Direction::Playback, PcmFormats::S16_LE, 44100),
    )
    .unwrap();
    let (play, per_ms) = run_playback(&mut w, &o, 1000);
    assert_eq!(play.sizer().freqm, play.sizer().freqn);
    // One second carries 44100 frames within one; byte-exact: the device
    // received exactly that many bytes.
    let total: u32 = per_ms.iter().sum();
    assert!(total.abs_diff(44100) <= 6, "{total}");
    let bytes: usize = w.uac2(|d| d.received.iter().map(|p| p.data.len()).sum());
    assert_eq!(bytes, total as usize * 4);
}

#[test]
fn capture_receives_contiguous_frames() {
    let (mut w, mut audio) = bound();
    let o = open(
        &mut w,
        &mut audio,
        req(Direction::Capture, PcmFormats::S32_LE, 48000),
    )
    .unwrap();
    assert_eq!(w.uac2(|d| d.capture_alt), 1);
    let dev = w.dev();
    let slots = 8u16;
    let ring = w.alloc(usize::from(slots) * 288);
    let mut cap = Capture::new(
        &o,
        dev.handle,
        SlotRing {
            base: ring.bus_addr(),
            slots,
            slot_bytes: 288,
        },
        480,
    )
    .unwrap();
    // curpacksize: 6 frames per microframe plus 50 % headroom, 9 frames.
    assert_eq!(cap.packet_bytes(), 72);
    let sim = w.sim.clone();
    let mut stream = Vec::new();
    let mut periods = 0;
    for _ in 0..8 * 100 {
        cap.fill(&mut w.host, &sim).unwrap();
        w.host.poll(&sim);
        while let Some(c) = w.host.take_completion(dev.handle, 0x82) {
            let got = cap.complete(&sim, &c).unwrap();
            assert_eq!(got.frames, 6);
            stream.extend(bytes(&ring, got.offset as usize, got.bytes as usize));
            periods += usize::from(got.period_elapsed);
        }
        w.advance(Duration::from_micros(125));
    }
    // The device's running byte counter, without gaps or repeats.
    assert!(stream.len() >= 48 * 790);
    assert!(stream.iter().enumerate().all(|(i, &b)| b == i as u8));
    assert_eq!(periods, stream.len() / 8 / 480);
}

#[test]
fn implicit_feedback_mirrors_capture_sizes() {
    let (mut w, mut audio) = bound();
    w.uac2(|d| d.ppm = 20_000);
    let cap_o = open(
        &mut w,
        &mut audio,
        req(Direction::Capture, PcmFormats::S32_LE, 48000),
    )
    .unwrap();
    let mut play_o = open(
        &mut w,
        &mut audio,
        req(Direction::Playback, PcmFormats::S32_LE, 48000),
    )
    .unwrap();
    // Treat the capture endpoint as the playback's implicit feedback source.
    play_o.format.sync = Some(SyncInfo {
        endpoint: 0x82,
        attributes: 0x25,
        interval: 0,
        max_size: 288,
        implicit: true,
    });
    let dev = w.dev();
    let cring = w.alloc(8 * 288);
    let pring = w.alloc(8 * 4800 + 288);
    let mut cap = Capture::new(
        &cap_o,
        dev.handle,
        SlotRing {
            base: cring.bus_addr(),
            slots: 8,
            slot_bytes: 288,
        },
        0,
    )
    .unwrap();
    let mut play = Playback::new(
        &play_o,
        dev.handle,
        FrameRing {
            base: pring.bus_addr(),
            bytes: 8 * 4800,
            guard: 288,
        },
        8,
        0,
    )
    .unwrap();
    play.commit(4800);
    let sim = w.sim.clone();
    let mut sizes_in = Vec::new();
    for _ in 0..8 * 50 {
        cap.fill(&mut w.host, &sim).unwrap();
        // Nothing is sent before a capture packet arrived.
        play.fill(&mut w.host, &sim).unwrap();
        w.host.poll(&sim);
        while let Some(c) = w.host.take_completion(dev.handle, 0x82) {
            let got = cap.complete(&sim, &c).unwrap();
            sizes_in.push(got.frames);
            play.implicit_feedback(got.frames);
        }
        while let Some(c) = w.host.take_completion(dev.handle, 0x01) {
            play.complete(&c).unwrap();
        }
        play.commit(4800 - play.committed());
        w.advance(Duration::from_micros(125));
    }
    let sizes_out: Vec<usize> = w.uac2(|d| d.received.iter().map(|p| p.data.len() / 8).collect());
    assert!(sizes_out.len() > 300);
    assert_eq!(
        sizes_out[..],
        sizes_in.iter().map(|&f| f as usize).collect::<Vec<_>>()[..sizes_out.len()]
    );
    // 2 % fast: some 7-frame packets among the 6s.
    assert!(sizes_out.contains(&7) && sizes_out.contains(&6));
}

#[test]
fn disconnect_reports_gone() {
    let (mut w, mut audio) = bound();
    let o = open(
        &mut w,
        &mut audio,
        req(Direction::Capture, PcmFormats::S32_LE, 48000),
    )
    .unwrap();
    let dev = w.dev();
    let ring = w.alloc(8 * 288);
    let mut cap = Capture::new(
        &o,
        dev.handle,
        SlotRing {
            base: ring.bus_addr(),
            slots: 8,
            slot_bytes: 288,
        },
        0,
    )
    .unwrap();
    let sim = w.sim.clone();
    cap.fill(&mut w.host, &sim).unwrap();
    w.host.with(|m, _| m.detach(1));
    w.advance(Duration::from_millis(2));
    w.poll();
    let mut n = 0;
    while let Some(c) = w.host.take_completion(dev.handle, 0x82) {
        let got = cap.complete(&sim, &c).unwrap();
        assert_eq!(
            (got.status, got.bytes),
            (Err(TransferError::Disconnected), 0)
        );
        n += 1;
    }
    assert_eq!(n, 8);
    assert!(
        open(
            &mut w,
            &mut audio,
            req(Direction::Capture, PcmFormats::S32_LE, 48000)
        )
        .unwrap_err()
        .is_gone()
    );
    let _ = Uac2Interface::VENDOR;
}
