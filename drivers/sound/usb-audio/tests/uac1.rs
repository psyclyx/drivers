//! A QEMU-style UAC1 speaker over the bus model: probe, Linux's
//! probe-time rate setup, open, byte-exact isochronous pacing over
//! virtual time with ring wrap-around, a stalled SET_CUR, a device that
//! cannot read its rate back, close, and disconnect.

mod common;

use core::time::Duration;

use common::*;
use hw::{BusAddr, DmaBuffer};
use usb::host::{HostController, TransferError};
use usb_audio::wire::Uac;
use usb_audio::wire::stream::{RateRange, ep_attr};
use usb_audio::{
    Controller, Direction, Error, ErrorExt as _, Fault, FrameRing, Opened, PcmFormats, Playback,
    Request, Unsupported, Wait,
};
use usb_model::audio::Uac1Fault;

fn req(rate: u32) -> Request {
    Request {
        direction: Direction::Playback,
        format: PcmFormats::S16_LE,
        rate,
        channels: 2,
    }
}

fn bound() -> (World, Controller) {
    let mut w = uac1_world();
    let mut audio = w.controller().unwrap();
    let sim = w.sim.clone();
    sim.run(audio.bind(&mut w.bus())).unwrap();
    (w, audio)
}

#[test]
fn probe_finds_qemu_style_function() {
    let w = uac1_world();
    let audio = w.controller().unwrap();
    let f = audio.function();
    assert_eq!((f.uac, f.control_interface), (Uac::V1, 0));
    assert_eq!(f.streaming_interfaces(), &[1]);
    assert_eq!(f.formats().len(), 1);
    let fmt = f.formats()[0];
    assert_eq!((fmt.interface, fmt.altsetting, fmt.endpoint), (1, 1, 0x01));
    assert_eq!(fmt.direction, Direction::Playback);
    assert_eq!(fmt.formats, PcmFormats::S16_LE);
    assert_eq!((fmt.channels, fmt.fmt_sz, fmt.fmt_bits), (2, 2, 16));
    assert_eq!(fmt.rates.ranges(), &[RateRange::single(48000)]);
    assert_eq!((fmt.maxpacksize, fmt.datainterval), (192, 0));
    assert_eq!(fmt.attributes, ep_attr::SAMPLE_RATE);
    assert!(fmt.sync.is_none() && !fmt.rates_pending);
    // Altsetting 0 (no endpoint) is not a format.
    assert_eq!(f.skipped.not_streaming, 1);
    // QEMU's ids have no quirk row.
    assert_eq!(audio.quirks(), usb_audio::AudioQuirks::NONE);
}

#[test]
fn bind_runs_linux_probe_sequence() {
    let (w, audio) = bound();
    // __snd_usb_parse_audio_interface for UAC1: altsetting 0, the
    // altsetting (interface first), SET_CUR rate, GET_CUR rate; then
    // snd_usb_create_stream resets to altsetting 0.
    let class: Vec<(u8, u8, u16, u16)> = w
        .requests()
        .iter()
        .filter(|s| s.request_type & 0x60 == 0x20 || s.request == 0x0b)
        .map(|s| (s.request_type, s.request, s.value, s.index))
        .collect();
    assert_eq!(
        class,
        vec![
            (0x01, 0x0b, 0, 1),
            (0x01, 0x0b, 1, 1),
            (0x22, 0x01, 0x0100, 0x01),
            (0xa2, 0x81, 0x0100, 0x01),
            (0x01, 0x0b, 0, 1),
        ]
    );
    assert_eq!(
        w.speaker(|s| (s.rate_sets.clone(), s.alt)),
        (vec![48000], 0)
    );
    assert_eq!(w.alts[1], 0);
    assert_eq!(audio.detected().sample_rate_read_errors, 0);
}

fn open(w: &mut World, audio: &mut Controller, rate: u32) -> usb_audio::Result<Opened> {
    let sim = w.sim.clone();
    sim.run(audio.open(&mut w.bus(), req(rate)))
}

#[test]
fn open_selects_altsetting_and_reads_rate_back() {
    let (mut w, mut audio) = bound();
    let o = open(&mut w, &mut audio, 48000).unwrap();
    assert_eq!((o.index, o.frame_bytes, o.device_rate), (0, 4, Some(48000)));
    assert_eq!(
        (o.sizer.packsize, o.sizer.maxframesize, o.sizer.pps),
        ([48, 48], 48, 1000)
    );
    assert_eq!(w.speaker(|s| s.alt), 1);
    assert_eq!(w.alts[1], 1);
    // Nothing offers 44.1 kHz or one channel.
    assert!(matches!(
        open(&mut w, &mut audio, 44100),
        Err(Error::Unsupported(Unsupported::Format(_)))
    ));
}

/// The "application": a source of frames written into the ring as space
/// frees, mirroring the ring's head into the guard.
struct App {
    source: Vec<u8>,
    written: usize,
}

impl App {
    fn write(
        &mut self,
        ring: &mut D,
        ring_bytes: usize,
        guard: usize,
        play: &mut Playback,
        stride: usize,
    ) {
        let in_ring = play.committed() as usize * stride + play_inflight_bytes(play, stride);
        let space = ring_bytes - in_ring;
        let n = space.min(self.source.len() - self.written) / stride * stride;
        for i in 0..n {
            let off = (self.written + i) % ring_bytes;
            let b = self.source[self.written + i];
            ring.write_bytes(off, &[b]);
            if off < guard {
                ring.write_bytes(ring_bytes + off, &[b]);
            }
        }
        self.written += n;
        play.commit((n / stride) as u32);
    }
}

fn play_inflight_bytes(play: &Playback, _stride: usize) -> usize {
    // Packets in flight hold at most 48 frames of 4 bytes here.
    play.in_flight() * 192
}

#[test]
fn playback_paces_byte_exact_over_virtual_time() {
    let (mut w, mut audio) = bound();
    let o = open(&mut w, &mut audio, 48000).unwrap();
    let dev = w.dev();
    // 1000 frames: packets of 192 bytes wrap at uneven places.
    let ring_bytes = 4000usize;
    let guard = 192usize;
    let mut ring = w.alloc(ring_bytes + guard);
    let mut play = Playback::new(
        &o,
        dev.handle,
        FrameRing {
            base: ring.bus_addr(),
            bytes: ring_bytes as u32,
            guard: guard as u32,
        },
        4,
        480,
    )
    .unwrap();
    let total_ms = 120usize;
    let source: Vec<u8> = (0..total_ms * 192)
        .map(|i| (i * 7 + i / 251) as u8)
        .collect();
    let mut app = App { source, written: 0 };
    let mut retired = 0u32;
    let mut periods = 0;
    let sim = w.sim.clone();
    for _ in 0..total_ms + 10 {
        app.write(&mut ring, ring_bytes, guard, &mut play, 4);
        play.fill(&mut w.host, &sim).unwrap();
        w.host.poll(&sim);
        while let Some(c) = w.host.take_completion(dev.handle, play.endpoint()) {
            let r = play.complete(&c).expect("in order");
            assert_eq!(r.status, Ok(()));
            retired += r.frames;
            periods += usize::from(r.period_elapsed);
        }
        w.advance(Duration::from_millis(1));
    }
    let got = w.speaker(|s| s.received.clone());
    assert_eq!(got.len(), total_ms);
    // Every packet one service interval (1 ms) after the previous, 48
    // stereo S16 frames each.
    for p in got.windows(2) {
        assert_eq!(p[1].at_ns - p[0].at_ns, 1_000_000);
    }
    assert!(got.iter().all(|p| p.data.len() == 192));
    // Byte-exact: what arrived is the source, in order, across 5 wraps.
    let all: Vec<u8> = got.iter().flat_map(|p| p.data.iter().copied()).collect();
    assert_eq!(all, app.source);
    assert_eq!(retired as usize, total_ms * 48);
    assert_eq!(periods, total_ms * 48 / 480);
    assert_eq!(play.errors, 0);
}

#[test]
fn underrun_waits_for_frames() {
    let (mut w, mut audio) = bound();
    let o = open(&mut w, &mut audio, 48000).unwrap();
    let dev = w.dev();
    let ring = w.alloc(4096 + 192);
    let mut play = Playback::new(
        &o,
        dev.handle,
        FrameRing {
            base: ring.bus_addr(),
            bytes: 4096,
            guard: 192,
        },
        8,
        0,
    )
    .unwrap();
    let sim = w.sim.clone();
    play.commit(47);
    assert_eq!(play.fill(&mut w.host, &sim), Ok(0));
    play.commit(1);
    assert_eq!(play.fill(&mut w.host, &sim), Ok(1));
    assert_eq!(
        (play.in_flight(), play.committed(), play.position()),
        (1, 0, 192)
    );
}

#[test]
fn stalled_set_cur_fails_open() {
    let (mut w, mut audio) = bound();
    w.speaker(|s| s.inject(Uac1Fault::StallRateSet));
    let e = open(&mut w, &mut audio, 48000).unwrap_err();
    assert!(e.is_stall());
    assert!(matches!(
        e,
        Error::Device(Fault::Transfer {
            during: Wait::EndpointRate,
            ..
        })
    ));
    // The next attempt works.
    assert!(open(&mut w, &mut audio, 48000).is_ok());
}

#[test]
fn unreadable_rate_disables_read_back() {
    let (mut w, mut audio) = bound();
    w.speaker(|s| s.inject(Uac1Fault::ZeroRateRead));
    let o = open(&mut w, &mut audio, 48000).unwrap();
    assert_eq!(o.device_rate, None);
    assert_eq!(audio.detected().sample_rate_read_errors, 3);
    // No GET_CUR any more.
    let before = w.requests().iter().filter(|s| s.request == 0x81).count();
    let _ = open(&mut w, &mut audio, 48000).unwrap();
    assert_eq!(
        w.requests().iter().filter(|s| s.request == 0x81).count(),
        before
    );
}

#[test]
fn close_cancels_and_resets_altsetting() {
    let (mut w, mut audio) = bound();
    let o = open(&mut w, &mut audio, 48000).unwrap();
    let dev = w.dev();
    let ring = w.alloc(4096 + 192);
    let mut play = Playback::new(
        &o,
        dev.handle,
        FrameRing {
            base: ring.bus_addr(),
            bytes: 4096,
            guard: 192,
        },
        8,
        0,
    )
    .unwrap();
    play.commit(1024);
    let sim = w.sim.clone();
    assert_eq!(play.fill(&mut w.host, &sim), Ok(8));
    sim.run(audio.close(&mut w.bus(), &o)).unwrap();
    play.reset();
    w.advance(Duration::from_millis(20));
    w.poll();
    assert!(w.host.take_completion(dev.handle, 0x01).is_none());
    assert_eq!(w.speaker(|s| (s.alt, s.received.len())), (0, 0));
    assert_eq!(w.alts[1], 0);
}

#[test]
fn disconnect_mid_stream() {
    let (mut w, mut audio) = bound();
    let o = open(&mut w, &mut audio, 48000).unwrap();
    let dev = w.dev();
    let ring = w.alloc(4096 + 192);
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
    play.commit(1024);
    let sim = w.sim.clone();
    play.fill(&mut w.host, &sim).unwrap();
    w.host.with(|m, _| m.detach(1));
    w.advance(Duration::from_millis(5));
    w.poll();
    let mut statuses = Vec::new();
    while let Some(c) = w.host.take_completion(dev.handle, 0x01) {
        statuses.push(play.complete(&c).unwrap().status);
    }
    assert_eq!(statuses, vec![Err(TransferError::Disconnected); 4]);
    assert_eq!(play.errors, 4);
    // The control path reports the device gone.
    let e = open(&mut w, &mut audio, 48000).unwrap_err();
    assert!(e.is_gone(), "{e:?}");
    let _ = BusAddr(0);
}
