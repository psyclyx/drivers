//! Bulk streams against the model's host: the stream-capable endpoint
//! configuration and its no-op transfer ended at enable, Start Transfer
//! with the stream id, `SID_SOFN` and `LST` in the TRBs, the host taking
//! the stream or rejecting it (NoStream), and the three ways a rejected
//! stream gets going again: a host that primes, Linux's End Transfer and
//! restart on cores before DWC_usb32 1.00a, and `DGCMD` Set Endpoint Prime
//! after; the NoStream an End Transfer causes is ignored.

#![allow(
    clippy::std_instead_of_core,
    clippy::missing_panics_doc,
    clippy::many_single_char_names
)]

mod common;

use std::time::Duration;

use common::*;
use dwc3::Endpoint;
use dwc3::ep::{Completion, Request, Status};
use dwc3::gadget::{Handled, Kick};
use dwc3::wire::cmd::{DEPCMD_ENDTRANSFER, DEPCMD_STARTTRANSFER, dgcmd};
use dwc3::wire::hwparams::rev;
use dwc3::wire::trb::RING_BYTES;
use dwc3_model::{HostResult, ModelConfig};
use hw::{DmaBuffer, Instant, Segment};
use usb::wire::ch9::{EndpointDescriptor, Speed};

/// Physical endpoint of 0x83 (bulk IN 3).
const IN_EP: u8 = 7;
/// Physical endpoint of 0x03 (bulk OUT 3).
const OUT_EP: u8 = 6;

struct Stream {
    ep: Ep,
    buf: Dma,
    done: Vec<Completion>,
    restart_at: Option<Instant>,
    kicks: Vec<Kick>,
}

fn stream_ep(w: &mut World, g: &mut G, f: &mut Function, address: u8) -> Stream {
    let desc = EndpointDescriptor {
        address,
        attributes: 2,
        max_packet_size: 1024,
        interval: 0,
    };
    let mut ep: Ep = Endpoint::new(w.sim.alloc(RING_BYTES, 64), desc, 4)
        .and_then(Endpoint::with_streams)
        .expect("stream ep");
    w.sim.run(g.enable(&w.sim, &mut ep)).expect("enable");
    assert!(ep.is_stream_capable());
    // The no-op transfer was ended at once.
    assert!(ep.end_pending());
    let mut s = Stream {
        ep,
        buf: w.sim.alloc(64 * 1024, 64),
        done: Vec::new(),
        restart_at: None,
        kicks: Vec::new(),
    };
    // Long enough for the restart the enable-time NoStream scheduled to
    // run (and find it ignorable): a NoStream while it is still pending
    // would not reschedule it in Linux either.
    for _ in 0..30 {
        w.sim.advance(Duration::from_micros(100));
        s.pump(w, g, f);
    }
    assert!(s.restart_at.is_none());
    assert!(!s.ep.end_pending() && !s.ep.is_started());
    s
}

impl Stream {
    fn on(&mut self, w: &World, g: &mut G, e: dwc3::DepEvt) {
        let u = {
            let done = &mut self.done;
            self.ep.on_event(&e, &mut |c| done.push(c))
        };
        if u.restart {
            let k = g.kick(&w.sim, &mut self.ep).expect("restart kick");
            self.kicks.push(k);
        }
        if u.nostream {
            // dwc3_nostream_work, Timeouts::nostream_restart from now.
            let t = hw::Clock::now(&w.sim) + fast().nostream_restart;
            self.restart_at = Some(t);
        }
    }

    fn pump(&mut self, w: &mut World, g: &mut G, f: &mut Function) {
        for h in events(&w.sim, g, &mut w.ev) {
            match h {
                Handled::Endpoint(e) if e.ep == self.ep.number() => self.on(w, g, e),
                h => f.route(&w.sim, g, h),
            }
        }
        if let Some(t) = self.restart_at
            && hw::Clock::now(&w.sim) >= t
        {
            self.restart_at = None;
            w.sim
                .run(g.restart_stream(&w.sim, &mut self.ep))
                .expect("restart stream");
        }
    }

    fn queue(&mut self, w: &World, g: &mut G, stream: u16, len: u32, is_last: bool) -> Kick {
        let cookie = u32::from(stream);
        if self.ep.is_in() {
            let d = pattern(len as usize, stream as u8);
            self.buf.write_bytes(0, &d);
            self.buf.sync_for_device(0, d.len());
        }
        let seg = [Segment::new(self.buf.bus_addr(), len)];
        let req = Request::new(&seg, cookie).on_stream(stream, is_last);
        self.ep.queue(&w.sim, &req).expect("queue");
        let k = g.kick(&w.sim, &mut self.ep).expect("kick");
        self.kicks.push(k);
        k
    }

    fn until_done(
        &mut self,
        w: &mut World,
        g: &mut G,
        f: &mut Function,
        n: usize,
    ) -> Vec<HostResult> {
        let mut out = Vec::new();
        for _ in 0..400 {
            w.sim.advance(Duration::from_micros(50));
            self.pump(w, g, f);
            while let Some(r) = w.sim.with_device(|m, _| m.take_result()) {
                out.push(r);
            }
            if self.done.len() >= n && !out.is_empty() {
                // Let a pending restart_stream run (it must be a no-op).
                for _ in 0..40 {
                    w.sim.advance(Duration::from_micros(50));
                    self.pump(w, g, f);
                }
                return out;
            }
        }
        panic!("stream transfers did not finish: {:?} {out:?}", self.done);
    }
}

fn superspeed(cfg: &ModelConfig) -> (World, G, Function) {
    configured_with(cfg.clone(), &config_for(cfg), Speed::Super)
}

fn no_violations(w: &World) {
    let v = w.sim.with_device(|m, _| m.violations().to_vec());
    assert_eq!(v, Vec::<String>::new(), "the model refused a sequence");
}

/// `(command, stream/frame parameter)` per command on `ep`.
fn commands(w: &World, ep: u8) -> Vec<u32> {
    w.sim.with_device(|m, _| {
        m.commands
            .iter()
            .filter(|c| c.0 == ep)
            .map(|c| c.1)
            .collect()
    })
}

fn count(cmds: &[u32], kind: u32) -> usize {
    cmds.iter().filter(|c| **c == kind).count()
}

#[test]
fn a_stream_the_host_wants_moves_and_ends_with_lst() {
    let cfg = ModelConfig::default();
    let (mut w, mut g, mut f) = superspeed(&cfg);
    let mut s = stream_ep(&mut w, &mut g, &mut f, 0x83);
    w.sim.with_device(|m, _| m.bulk_in_stream(IN_EP, 5));
    assert_eq!(s.queue(&w, &mut g, 5, 2048, true), Kick::Starting);
    // DWC3_EP_WAIT_TRANSFER_COMPLETE: nothing is queued behind is_last.
    let seg = [Segment::new(s.buf.bus_addr(), 16)];
    let e =
        s.ep.queue(&w.sim, &Request::new(&seg, 99).on_stream(6, true))
            .unwrap_err();
    assert_eq!(e, dwc3::Invalid::StreamTransfer.into());
    let r = s.until_done(&mut w, &mut g, &mut f, 1);
    no_violations(&w);
    assert_eq!(
        r,
        [HostResult::BulkIn {
            ep: IN_EP,
            data: pattern(2048, 5)
        }]
    );
    assert_eq!(s.done[0].status, Status::Ok);
    assert_eq!(s.done[0].actual, 2048);
    assert!(s.ep.stream_primed());
    assert!(!s.ep.is_started(), "LST ended the stream's transfer");
    // The next stream starts a new transfer.
    w.sim.with_device(|m, _| m.bulk_in_stream(IN_EP, 6));
    assert_eq!(s.queue(&w, &mut g, 6, 1024, true), Kick::Starting);
    let r = s.until_done(&mut w, &mut g, &mut f, 2);
    no_violations(&w);
    assert_eq!(
        r,
        [HostResult::BulkIn {
            ep: IN_EP,
            data: pattern(1024, 6)
        }]
    );
    let cmds = commands(&w, IN_EP);
    // No-op start and its end at enable, then one start per stream.
    assert_eq!(count(&cmds, DEPCMD_STARTTRANSFER), 3);
    assert_eq!(count(&cmds, DEPCMD_ENDTRANSFER), 1);
}

#[test]
fn an_out_stream_moves_into_the_device() {
    let cfg = ModelConfig::default();
    let (mut w, mut g, mut f) = superspeed(&cfg);
    let mut s = stream_ep(&mut w, &mut g, &mut f, 0x03);
    let data = pattern(2048, 0x33);
    w.sim
        .with_device(|m, _| m.bulk_out_stream(OUT_EP, 9, &data));
    s.queue(&w, &mut g, 9, 2048, true);
    let r = s.until_done(&mut w, &mut g, &mut f, 1);
    no_violations(&w);
    assert_eq!(
        r,
        [HostResult::BulkOut {
            ep: OUT_EP,
            sent: 2048
        }]
    );
    assert_eq!(s.done[0].actual, 2048);
    let mut b = vec![0u8; 2048];
    s.buf.sync_for_cpu(0, 2048);
    s.buf.read_bytes(0, &mut b);
    assert_eq!(b, data);
}

#[test]
fn a_priming_host_restarts_a_rejected_stream() {
    let cfg = ModelConfig::default();
    let (mut w, mut g, mut f) = superspeed(&cfg);
    let mut s = stream_ep(&mut w, &mut g, &mut f, 0x83);
    // Started before the host has a buffer: NoStream.
    s.queue(&w, &mut g, 3, 1024, true);
    s.pump(&mut w, &mut g, &mut f);
    assert!(!s.ep.stream_primed());
    assert!(s.restart_at.is_some(), "a forced restart is scheduled");
    w.sim.with_device(|m, _| m.bulk_in_stream(IN_EP, 3));
    s.until_done(&mut w, &mut g, &mut f, 1);
    no_violations(&w);
    assert_eq!(s.done[0].status, Status::Ok);
    // The prime came first: the restart was a no-op.
    let cmds = commands(&w, IN_EP);
    assert_eq!(count(&cmds, DEPCMD_STARTTRANSFER), 2);
    assert_eq!(count(&cmds, DEPCMD_ENDTRANSFER), 1);
}

#[test]
fn a_host_that_never_primes_gets_the_stream_restarted() {
    let cfg = ModelConfig {
        host_primes_streams: false,
        ..ModelConfig::default()
    };
    let (mut w, mut g, mut f) = superspeed(&cfg);
    let mut s = stream_ep(&mut w, &mut g, &mut f, 0x83);
    s.queue(&w, &mut g, 3, 1024, true);
    s.pump(&mut w, &mut g, &mut f);
    w.sim.with_device(|m, _| m.bulk_in_stream(IN_EP, 3));
    let r = s.until_done(&mut w, &mut g, &mut f, 1);
    no_violations(&w);
    assert_eq!(
        r,
        [HostResult::BulkIn {
            ep: IN_EP,
            data: pattern(1024, 3)
        }]
    );
    // dwc3_nostream_work before DWC_usb32 1.00a: End Transfer, then the
    // delayed start (EpUpdate::restart) restarts the stream.
    let cmds = commands(&w, IN_EP);
    assert_eq!(count(&cmds, DEPCMD_STARTTRANSFER), 3, "{cmds:?}");
    assert_eq!(count(&cmds, DEPCMD_ENDTRANSFER), 2, "{cmds:?}");
    assert!(s.kicks.contains(&Kick::Starting));
}

#[test]
fn dwc_usb32_primes_the_endpoint_instead() {
    let cfg = ModelConfig {
        snpsid: 0x3332_0000,
        ver_number: rev::DWC32_100A,
        host_primes_streams: false,
        ..ModelConfig::default()
    };
    let (mut w, mut g, mut f) = superspeed(&cfg);
    let mut s = stream_ep(&mut w, &mut g, &mut f, 0x83);
    s.queue(&w, &mut g, 4, 1024, true);
    s.pump(&mut w, &mut g, &mut f);
    w.sim.with_device(|m, _| m.bulk_in_stream(IN_EP, 4));
    s.until_done(&mut w, &mut g, &mut f, 1);
    no_violations(&w);
    assert_eq!(s.done[0].status, Status::Ok);
    let primes: Vec<_> = w.sim.with_device(|m, _| {
        m.generic
            .iter()
            .filter(|c| c.0 == dgcmd::SET_ENDPOINT_PRIME)
            .copied()
            .collect()
    });
    assert_eq!(primes, [(dgcmd::SET_ENDPOINT_PRIME, u32::from(IN_EP))]);
    let cmds = commands(&w, IN_EP);
    assert_eq!(count(&cmds, DEPCMD_STARTTRANSFER), 2, "{cmds:?}");
}
