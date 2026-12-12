//! Isochronous endpoints against the model's host, which services them by
//! (micro)frame number: no Start Transfer before XferNotReady, the frame
//! brought up to date and aligned to the interval, Update Transfer for
//! requests queued while the transfer runs, Bus Expiry retries and the End
//! Transfer after them, one `ISOCHRONOUS_FIRST` chain per interval with
//! the frame written back, missed intervals, the ring running dry, an
//! XferNotReady with nothing queued, and STAR 9001202023's probe of the
//! frame number's bits 15:14.

#![allow(
    clippy::std_instead_of_core,
    clippy::missing_panics_doc,
    clippy::many_single_char_names,
    clippy::cast_possible_truncation
)]

mod common;

use std::time::Duration;

use common::*;
use dwc3::Endpoint;
use dwc3::ep::{Completion, Request, Status};
use dwc3::gadget::{Handled, IsocStart, Kick};
use dwc3::quirks::Quirks;
use dwc3::wire::cmd::{DEPCMD_ENDTRANSFER, DEPCMD_STARTTRANSFER};
use dwc3::wire::hwparams::rev;
use dwc3::wire::trb::RING_BYTES;
use dwc3_model::{Fault, HostResult, ModelConfig};
use hw::{DmaBuffer, Segment};
use usb::wire::ch9::{EndpointDescriptor, Speed};

/// Physical endpoint of 0x82 (isochronous IN 2).
const IN_EP: u8 = 5;
/// Physical endpoint of 0x02 (isochronous OUT 2).
const OUT_EP: u8 = 4;

/// What the host got: `(frame, payload)` per service interval.
type Intervals = Vec<(u16, Option<Vec<u8>>)>;

/// An isochronous endpoint, its payload memory and what happened to it.
struct Iso {
    ep: Ep,
    buf: Dma,
    done: Vec<Completion>,
    starts: Vec<IsocStart>,
    queued: u32,
    /// Requests to queue in all (refilled from completions).
    total: u32,
    len: u32,
}

fn iso_ep(w: &World, g: &mut G, address: u8, mps: u16, interval: u8, total: u32) -> Iso {
    let desc = EndpointDescriptor {
        address,
        attributes: 1 | (1 << 2), // isochronous, asynchronous
        max_packet_size: mps,
        interval,
    };
    let mut ep: Ep = Endpoint::new(w.sim.alloc(RING_BYTES, 64), desc, 1).expect("isoc ep");
    w.sim.run(g.enable(&w.sim, &mut ep)).expect("enable isoc");
    assert!(
        !ep.is_started(),
        "isochronous endpoints are never prestarted"
    );
    Iso {
        ep,
        buf: w.sim.alloc(64 * 1024, 64),
        done: Vec::new(),
        starts: Vec::new(),
        queued: 0,
        total,
        len: u32::from(mps & 0x7ff),
    }
}

impl Iso {
    /// Queue request `queued` (IN: filled with its pattern) and kick.
    fn queue_one(&mut self, w: &World, g: &mut G) -> Kick {
        let i = self.queued;
        let off = (i as usize) * self.len as usize;
        if self.ep.is_in() {
            let data = pattern(self.len as usize, i as u8);
            self.buf.write_bytes(off, &data);
            self.buf.sync_for_device(off, data.len());
        }
        let seg = [Segment::new(
            self.buf.bus_addr().offset(off as u64),
            self.len,
        )];
        self.ep
            .queue(&w.sim, &Request::new(&seg, i))
            .expect("queue isoc");
        self.queued += 1;
        g.kick(&w.sim, &mut self.ep).expect("kick isoc")
    }

    /// Route one endpoint event the way an isochronous function would:
    /// refill from completions, start on XferNotReady, end when dry (or
    /// after a missed interval).
    fn on(&mut self, w: &World, g: &mut G, e: dwc3::DepEvt) {
        let before = self.done.len();
        let u = {
            let done = &mut self.done;
            self.ep.on_event(&e, &mut |c| done.push(c))
        };
        let missed = self.done[before..]
            .iter()
            .any(|c| c.status == Status::MissedIsoc);
        if u.start_isoc {
            let done = &mut self.done;
            let s = w
                .sim
                .run(g.start_isoc(&w.sim, &mut self.ep, &mut |c| done.push(c)))
                .expect("start isoc");
            self.starts.push(s);
        }
        for _ in before..self.done.len() {
            if self.queued < self.total && self.ep.is_started() && !missed {
                assert_eq!(self.queue_one(w, g), Kick::Updated);
            }
        }
        if u.end_transfer && (self.ep.in_flight() == 0 || missed) {
            w.sim
                .run(g.end_transfer(&w.sim, &mut self.ep))
                .expect("end transfer");
        }
    }
}

fn pump(w: &mut World, g: &mut G, f: &mut Function, iso: &mut Iso) {
    for h in events(&w.sim, g, &mut w.ev) {
        match h {
            Handled::Endpoint(e) if e.ep == iso.ep.number() => iso.on(w, g, e),
            h => f.route(&w.sim, g, h),
        }
    }
}

/// Service events until the host's isochronous transfer finishes.
fn run(w: &mut World, g: &mut G, f: &mut Function, iso: &mut Iso) -> Intervals {
    for _ in 0..4000 {
        w.sim.tick();
        pump(w, g, f, iso);
        if let Some(r) = w.sim.with_device(|m, _| m.take_result()) {
            let HostResult::Isoc { ep, intervals } = r else {
                panic!("{r:?}")
            };
            assert_eq!(ep, iso.ep.number());
            // Let the last completion and the End Transfer land.
            for _ in 0..4 {
                w.sim.advance(Duration::from_micros(125));
                pump(w, g, f, iso);
            }
            return intervals;
        }
        w.sim.advance(Duration::from_micros(125));
    }
    panic!("isochronous transfer did not finish: {:?}", iso.starts);
}

/// The endpoint commands issued on `ep`, in order.
fn commands(w: &World, ep: u8) -> Vec<u32> {
    w.sim.with_device(|m, _| {
        m.commands
            .iter()
            .filter(|c| c.0 == ep)
            .map(|c| c.1)
            .collect()
    })
}

fn starts(w: &World, ep: u8) -> usize {
    commands(w, ep)
        .iter()
        .filter(|c| **c == DEPCMD_STARTTRANSFER)
        .count()
}

fn no_violations(w: &World) {
    let v = w.sim.with_device(|m, _| m.violations().to_vec());
    assert_eq!(v, Vec::<String>::new(), "the model refused a sequence");
}

fn high_speed() -> (World, G, Function) {
    configured_with(
        ModelConfig::default(),
        &config_for(&ModelConfig::default()),
        Speed::High,
    )
}

#[test]
fn high_speed_in_starts_on_xfer_not_ready_and_follows_the_interval() {
    let (mut w, mut g, mut f) = high_speed();
    // bInterval 4: every 8 microframes.
    let mut iso = iso_ep(&w, &mut g, 0x82, 1024, 4, 6);
    assert_eq!(iso.ep.interval(), 8);
    for _ in 0..3 {
        assert_eq!(iso.queue_one(&w, &mut g), Kick::IsocWait);
    }
    assert_eq!(starts(&w, IN_EP), 0, "never prestarted");
    w.sim.with_device(|m, _| m.isoc_in(IN_EP, 6));
    let got = run(&mut w, &mut g, &mut f, &mut iso);
    no_violations(&w);
    assert_eq!(iso.starts.len(), 1);
    let IsocStart::Started { frame } = iso.starts[0] else {
        panic!("{:?}", iso.starts)
    };
    assert_eq!(frame % 8, 0, "aligned to the interval");
    assert_eq!(got.len(), 6);
    for (i, (fr, data)) in got.iter().enumerate() {
        assert_eq!(*fr, frame.wrapping_add(8 * i as u16));
        assert_eq!(
            data.as_deref(),
            Some(&pattern(1024, i as u8)[..]),
            "interval {i}"
        );
    }
    assert_eq!(iso.done.len(), 6);
    for (i, c) in iso.done.iter().enumerate() {
        assert_eq!(c.cookie, i as u32);
        assert_eq!(c.status, Status::Ok);
        assert_eq!(c.actual, 1024);
        assert_eq!(c.frame, Some(got[i].0), "request.frame_number");
    }
    // The ring ran dry: End Transfer, not started any more.
    assert!(!iso.ep.is_started());
    assert_eq!(starts(&w, IN_EP), 1);
    assert_eq!(commands(&w, IN_EP).last(), Some(&DEPCMD_ENDTRANSFER));
}

#[test]
fn superspeed_out_takes_one_packet_per_interval() {
    let cfg = ModelConfig::default();
    let (mut w, mut g, mut f) = configured_with(cfg.clone(), &config_for(&cfg), Speed::Super);
    // bInterval 1: every microframe, three more to schedule.
    let mut iso = iso_ep(&w, &mut g, 0x02, 1024, 1, 3);
    assert_eq!(iso.ep.interval(), 1);
    for _ in 0..3 {
        assert_eq!(iso.queue_one(&w, &mut g), Kick::IsocWait);
    }
    let packets = [pattern(1024, 7), pattern(512, 8), pattern(1000, 9)];
    w.sim.with_device(|m, _| m.isoc_out(OUT_EP, &packets));
    let got = run(&mut w, &mut g, &mut f, &mut iso);
    no_violations(&w);
    assert_eq!(got.len(), 3);
    assert!(got.iter().all(|(_, d)| d.is_some()));
    let mut actual = Vec::new();
    for (i, c) in iso.done.iter().enumerate() {
        assert_eq!(c.status, Status::Ok);
        actual.push(c.actual);
        let mut b = vec![0u8; c.actual as usize];
        iso.buf.sync_for_cpu(i * 1024, b.len());
        iso.buf.read_bytes(i * 1024, &mut b);
        assert_eq!(b, packets[i]);
    }
    assert_eq!(actual, [1024, 512, 1000]);
    let IsocStart::Started { frame } = iso.starts[0] else {
        panic!()
    };
    assert_eq!(got[0].0, frame);
    assert_eq!(got[2].0, frame.wrapping_add(2));
}

#[test]
fn xfer_not_ready_with_nothing_queued_waits_for_the_first_request() {
    let (mut w, mut g, mut f) = high_speed();
    let mut iso = iso_ep(&w, &mut g, 0x82, 512, 1, 2);
    w.sim.with_device(|m, _| m.isoc_in(IN_EP, 2));
    for _ in 0..20 {
        w.sim.advance(Duration::from_micros(125));
        pump(&mut w, &mut g, &mut f, &mut iso);
        if !iso.starts.is_empty() {
            break;
        }
    }
    assert_eq!(iso.starts, [IsocStart::NoRequests]);
    assert_eq!(starts(&w, IN_EP), 0);
    // DWC3_EP_PENDING_REQUEST: the first queue starts it.
    assert_eq!(iso.queue_one(&w, &mut g), Kick::IsocStart);
    let done = &mut iso.done;
    let s = w
        .sim
        .run(g.start_isoc(&w.sim, &mut iso.ep, &mut |c| done.push(c)))
        .expect("start");
    assert!(matches!(s, IsocStart::Started { .. }), "{s:?}");
    assert_eq!(iso.queue_one(&w, &mut g), Kick::Updated);
    let got = run(&mut w, &mut g, &mut f, &mut iso);
    no_violations(&w);
    assert!(got.iter().all(|(_, d)| d.is_some()), "{got:?}");
    assert_eq!(iso.done.len(), 2);
}

#[test]
fn bus_expiry_retries_then_ends_and_restarts_on_the_next_xfer_not_ready() {
    let (mut w, mut g, mut f) = high_speed();
    let mut iso = iso_ep(&w, &mut g, 0x82, 1024, 1, 2);
    for _ in 0..2 {
        iso.queue_one(&w, &mut g);
    }
    // Every one of Linux's five attempts comes back Bus Expiry.
    w.sim.with_device(|m, _| {
        for _ in 0..5 {
            m.inject(Fault::CommandStatus(IN_EP, 2));
        }
        m.isoc_in(IN_EP, 2);
    });
    let got = run(&mut w, &mut g, &mut f, &mut iso);
    no_violations(&w);
    assert_eq!(iso.starts.len(), 2, "{:?}", iso.starts);
    assert_eq!(iso.starts[0], IsocStart::Retry);
    assert!(matches!(iso.starts[1], IsocStart::Started { .. }));
    let cmds = commands(&w, IN_EP);
    let first_end = cmds.iter().position(|c| *c == DEPCMD_ENDTRANSFER).unwrap();
    assert_eq!(
        cmds[..first_end]
            .iter()
            .filter(|c| **c == DEPCMD_STARTTRANSFER)
            .count(),
        5
    );
    assert!(got.iter().all(|(_, d)| d.is_some()), "{got:?}");
    assert!(iso.done.iter().all(|c| c.status == Status::Ok));
}

#[test]
fn a_missed_interval_completes_with_exdev() {
    let (mut w, mut g, mut f) = high_speed();
    let mut iso = iso_ep(&w, &mut g, 0x82, 1024, 2, 3);
    for _ in 0..3 {
        iso.queue_one(&w, &mut g);
    }
    w.sim.with_device(|m, _| {
        m.inject(Fault::MissIsoc(IN_EP));
        m.isoc_in(IN_EP, 3);
    });
    let got = run(&mut w, &mut g, &mut f, &mut iso);
    no_violations(&w);
    assert_eq!(
        got[0].1, None,
        "the host saw nothing in the missed interval"
    );
    assert_eq!(iso.done[0].status, Status::MissedIsoc);
    assert_eq!(iso.done[0].frame, Some(got[0].0));
    assert_eq!(iso.done[1].status, Status::Ok);
    assert_eq!(iso.done[2].status, Status::Ok);
    assert_eq!(got[2].1.as_deref(), Some(&pattern(1024, 2)[..]));
}

/// DWC_usb31 1.60a, a high-speed isochronous IN endpoint, and an
/// XferNotReady whose bits 15:14 are wrong: the driver probes `'b00` and
/// `'b01` with test transfers on the bounce buffer and starts at the
/// right frame.
fn erratum(true_bits: u8) -> (World, Vec<IsocStart>, Vec<u32>, Intervals) {
    let cfg = ModelConfig {
        snpsid: 0x3331_0000,
        ver_number: rev::DWC31_160A,
        isoc_frame_bits: Some(1),
        ..ModelConfig::default()
    };
    let (mut w, mut g, mut f) = configured_with(cfg.clone(), &config_for(&cfg), Speed::High);
    let mut iso = iso_ep(&w, &mut g, 0x82, 1024, 1, 2);
    // Move the 16-bit microframe counter's top bits to `true_bits`.
    let target = Duration::from_micros(125 * (u64::from(true_bits) << 14) + 125 * 64);
    let now = Duration::from_nanos(hw::Clock::now(&w.sim).as_nanos());
    if let Some(d) = target.checked_sub(now) {
        w.sim.advance(d);
        pump(&mut w, &mut g, &mut f, &mut iso);
    }
    for _ in 0..2 {
        iso.queue_one(&w, &mut g);
    }
    w.sim.with_device(|m, _| m.isoc_in(IN_EP, 2));
    let got = run(&mut w, &mut g, &mut f, &mut iso);
    no_violations(&w);
    let cmds = commands(&w, IN_EP);
    (w, iso.starts, cmds, got)
}

#[test]
fn star_9001202023_probes_the_frame_bits() {
    // True bits 'b01: 'b00 expires, 'b01 passes and is ended; the next
    // XferNotReady starts with 'b01.
    let (_, s, cmds, got) = erratum(1);
    assert_eq!(s.len(), 2, "{s:?}");
    assert_eq!(s[0], IsocStart::Retry);
    let IsocStart::Started { frame } = s[1] else {
        panic!("{s:?}")
    };
    assert_eq!(frame >> 14, 1);
    assert_eq!(got[0].0, frame);
    assert!(got.iter().all(|(_, d)| d.is_some()), "{got:?}");
    // Two probes (one ended), then the real Start Transfer.
    assert_eq!(
        cmds.iter().filter(|c| **c == DEPCMD_STARTTRANSFER).count(),
        3
    );

    // True bits 'b00: both probes pass, each ended; the third
    // XferNotReady starts with 'b00.
    let (_, s, _, got) = erratum(0);
    assert_eq!(s.len(), 3, "{s:?}");
    let IsocStart::Started { frame } = s[2] else {
        panic!("{s:?}")
    };
    assert_eq!(frame >> 14, 0);
    assert!(got.iter().all(|(_, d)| d.is_some()), "{got:?}");

    // True bits 'b10: both probes expire; it starts at once with 'b10.
    let (_, s, _, got) = erratum(2);
    assert_eq!(s.len(), 1, "{s:?}");
    let IsocStart::Started { frame } = s[0] else {
        panic!("{s:?}")
    };
    assert_eq!(frame >> 14, 2);
    assert!(got.iter().all(|(_, d)| d.is_some()), "{got:?}");
}

#[test]
fn without_the_workaround_the_wrong_bits_start_two_seconds_late() {
    let cfg = ModelConfig {
        snpsid: 0x3331_0000,
        ver_number: rev::DWC31_160A,
        isoc_frame_bits: Some(1),
        ..ModelConfig::default()
    };
    let mut config = config_for(&cfg);
    config.props = config.props.with(Quirks::DIS_START_TRANSFER);
    let (mut w, mut g, mut f) = configured_with(cfg, &config, Speed::High);
    let mut iso = iso_ep(&w, &mut g, 0x82, 1024, 1, 1);
    iso.queue_one(&w, &mut g);
    w.sim.with_device(|m, _| m.isoc_in(IN_EP, 1));
    for _ in 0..40 {
        w.sim.advance(Duration::from_micros(125));
        pump(&mut w, &mut g, &mut f, &mut iso);
    }
    // Started (bits 15:14 taken from the event) but nothing serviced.
    assert_eq!(iso.starts.len(), 1);
    let IsocStart::Started { frame } = iso.starts[0] else {
        panic!("{:?}", iso.starts)
    };
    assert_eq!(frame >> 14, 1, "the erratum's bits");
    assert_eq!(iso.done, []);
    assert!(w.sim.with_device(|m, _| m.results().is_empty()));
}

#[test]
fn isochronous_endpoints_cannot_halt() {
    let (w, mut g, _f) = high_speed();
    let mut iso = iso_ep(&w, &mut g, 0x82, 1024, 1, 0);
    let e = w
        .sim
        .run(g.set_halt(&w.sim, &mut iso.ep, false))
        .unwrap_err();
    assert_eq!(e, dwc3::Invalid::EndpointType.into());
    let e = w
        .sim
        .run(g.clear_halt(&w.sim, &mut iso.ep, true))
        .unwrap_err();
    assert_eq!(e, dwc3::Invalid::EndpointType.into());
}
