//! `probe`'s audits over the driver, and a surprise removal at every
//! register access of bring-up and enumeration.
//!
//! * Fences and syncs: core bring-up, the soft connect, enumeration through
//!   ep0 (driver-answered and delegated requests, an OUT data stage through
//!   the bounce buffer), endpoint enable, bulk OUT and IN over the TRB
//!   rings, a dequeue (End Transfer and the cancelled TRBs skipped), and the
//!   soft disconnect. Every `DEPCMD` that may publish TRBs must follow a
//!   write fence, and every TRB, SETUP packet and event read must be synced
//!   for the CPU (and every TRB written synced for the device), against
//!   [`dwc3::regs::DWC3`].
//! * Removal: the register block is wrapped in `probe::Faulty` with a
//!   shared `Removal::after(k)` for every `k` up to the clean run's access
//!   count, all of `Controller`, `EventBuffer` and `Gadget` over the same
//!   handle. Each run, under `Sim::run_within`, must end `Gone`, or `Ok`
//!   having lost no read.

#![allow(
    clippy::std_instead_of_core,
    clippy::missing_panics_doc,
    clippy::many_single_char_names
)]

mod common;

use core::cell::RefCell;
use core::time::Duration;

use common::*;
use dwc3::ctrl::Controller;
use dwc3::event::EventBuffer;
use dwc3::gadget::{Handled, Reply};
use dwc3::regs::DWC3;
use dwc3_model::{Dwc3Model, HostResult, ModelConfig};
use hw::regmap::Width;
use hw::time::us;
use hw::{DmaBuffer, Kind, Mmio, Segment};
use probe::fault::{Faulty, Plan, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, Sim};
use usb::wire::ch9::{SetupPacket, Speed, descriptor};

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(DWC3).span(t, from.saturating_sub(6), to));
}

#[test]
fn bring_up_enumeration_and_bulk_pass_the_fence_and_sync_audits() {
    let mut w = world(ModelConfig::default());
    let mut g = bring_up(&mut w);
    let mut f = Function::new(&w.sim);
    for h in plug(&mut w, &mut g, Speed::High) {
        f.route(&w.sim, &mut g, h);
    }
    enumerate(&mut w, &mut g, &mut f);
    let s = SetupPacket::new(0x40, 0x42, 0, 0, 10);
    assert!(control(&mut w, &mut g, &mut f, s, &pattern(10, 1)).is_some());
    for i in 0..4u32 {
        f.receive(&w.sim, &mut g, 300, i);
        w.sim
            .with_device(|m, _| m.bulk_out(2, &pattern(100 + i as usize, 2), false));
        settle(&mut w, &mut g, &mut f);
        f.transmit(&w.sim, &mut g, &pattern(700, 3), 100 + i, i % 2 == 0);
        w.sim.with_device(|m, _| m.bulk_in(3));
        settle(&mut w, &mut g, &mut f);
    }
    f.receive(&w.sim, &mut g, 512, 50);
    let ep = f.out.as_mut().unwrap();
    w.sim.run(g.dequeue(&w.sim, ep, 50)).unwrap();
    settle(&mut w, &mut g, &mut f);
    assert_eq!(f.done.len(), 9);
    for e in [f.inp.as_mut(), f.out.as_mut()].into_iter().flatten() {
        w.sim.run(g.flush(&w.sim, e, &mut |_| {})).unwrap();
    }
    w.sim
        .run(g.disconnect(&w.sim, &mut w.ev, &mut |_| {}))
        .unwrap();

    let t = w.sim.records();
    let unfenced: Vec<_> = audit::fences(&t, DWC3).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "dwc3: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(&t, DWC3).collect();
    for u in &unsynced {
        eprintln!("{u}");
        if let audit::Unsynced::Read { read, .. } = u {
            show(&t, u, *read - 30, *read + 1);
        }
    }
    assert_eq!(unsynced, [], "dwc3: DMA accesses without cache maintenance");
}

/// The isochronous and stream data paths under the same audits: an
/// isochronous IN transfer started from XferNotReady, refilled with Update
/// Transfer and ended when dry, and a bulk stream from enable (its no-op
/// transfer ended) through Start Transfer with the stream id to `LST`.
#[test]
fn isochronous_and_stream_data_paths_pass_the_fence_and_sync_audits() {
    use dwc3::ep::{Endpoint, Request};
    use dwc3::gadget::Kick;
    use dwc3::wire::trb::RING_BYTES;
    use usb::wire::ch9::EndpointDescriptor;

    let cfg = ModelConfig::default();
    let (mut w, mut g, mut f) = configured_with(cfg.clone(), &config_for(&cfg), Speed::Super);
    let mk = |address, attributes| EndpointDescriptor {
        address,
        attributes,
        max_packet_size: 1024,
        interval: 1,
    };
    let mut iso: Ep = Endpoint::new(w.sim.alloc(RING_BYTES, 64), mk(0x82, 1), 1).unwrap();
    let mut st: Ep = Endpoint::new(w.sim.alloc(RING_BYTES, 64), mk(0x83, 2), 4)
        .and_then(Endpoint::with_streams)
        .unwrap();
    w.sim.run(g.enable(&w.sim, &mut iso)).unwrap();
    w.sim.run(g.enable(&w.sim, &mut st)).unwrap();
    let mut buf = w.sim.alloc(8 * 1024, 64);
    let d = pattern(4 * 1024, 9);
    buf.write_bytes(0, &d);
    buf.sync_for_device(0, d.len());
    let seg = |i: u64| [Segment::new(buf.bus_addr().offset(i * 1024), 1024)];
    let mut queued = 0u64;
    for _ in 0..2 {
        iso.queue(&w.sim, &Request::new(&seg(queued), 0)).unwrap();
        queued += 1;
        assert_eq!(g.kick(&w.sim, &mut iso).unwrap(), Kick::IsocWait);
    }
    w.sim.with_device(|m, _| {
        m.isoc_in(5, 3);
        m.bulk_in_stream(7, 2);
    });
    let s2 = [Segment::new(buf.bus_addr().offset(4096), 2048)];
    let mut stream_queued = false;
    let mut done = Vec::new();
    for _ in 0..200 {
        w.sim.advance(Duration::from_micros(125));
        for h in events(&w.sim, &mut g, &mut w.ev) {
            let Handled::Endpoint(e) = h else {
                f.route(&w.sim, &mut g, h);
                continue;
            };
            if e.ep == 5 {
                let before = done.len();
                let u = iso.on_event(&e, &mut |c| done.push(c));
                if u.start_isoc {
                    w.sim
                        .run(g.start_isoc(&w.sim, &mut iso, &mut |c| done.push(c)))
                        .unwrap();
                }
                for _ in before..done.len() {
                    if queued < 3 {
                        iso.queue(&w.sim, &Request::new(&seg(queued), 0)).unwrap();
                        queued += 1;
                        g.kick(&w.sim, &mut iso).unwrap();
                    }
                }
                if u.end_transfer && iso.in_flight() == 0 {
                    w.sim.run(g.end_transfer(&w.sim, &mut iso)).unwrap();
                }
            } else if e.ep == 7 {
                let u = st.on_event(&e, &mut |c| done.push(c));
                if u.restart {
                    g.kick(&w.sim, &mut st).unwrap();
                }
            }
        }
        if !stream_queued && !st.end_pending() {
            st.queue(&w.sim, &Request::new(&s2, 7).on_stream(2, true))
                .unwrap();
            g.kick(&w.sim, &mut st).unwrap();
            stream_queued = true;
        }
        if done.len() == 4 && !iso.is_started() && !iso.end_pending() {
            break;
        }
    }
    assert_eq!(done.len(), 4, "{done:?}");
    assert_eq!(
        w.sim.with_device(|m, _| m.violations().to_vec()),
        Vec::<String>::new()
    );

    let t = w.sim.records();
    let unfenced: Vec<_> = audit::fences(&t, DWC3).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "dwc3: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(&t, DWC3).collect();
    for u in &unsynced {
        eprintln!("{u}");
    }
    assert_eq!(unsynced, [], "dwc3: DMA accesses without cache maintenance");
}

/// Records the offset of every read made after the removal (the reads the
/// shared [`Removal`] answers with all ones).
struct LostReads<'a> {
    removal: &'a Removal,
    at: RefCell<Vec<usize>>,
    last_read: core::cell::Cell<u64>,
}

impl Plan for LostReads<'_> {
    fn read(&self, n: u64, offset: usize, _: Width, device: impl FnOnce() -> u64) -> u64 {
        self.last_read.set(n);
        if self.removal.is_gone() {
            self.at.borrow_mut().push(offset);
        }
        device()
    }
}

/// Far beyond every bound the scenario waits under.
const HANG: Duration = Duration::from_secs(60);

/// What the scenario returns: the device descriptor the host read and the
/// address it ended at.
type Up = (Vec<u8>, u8);

/// Bring-up, connect, the host's reset, GET_DESCRIPTOR (delegated, IN data
/// stage) and SET_ADDRESS (answered by the driver), all over `regs`.
async fn scenario<M: Mmio + Clone>(sim: &Sim<Dwc3Model>, regs: M) -> dwc3::Result<Up> {
    let cfg = config_for(&ModelConfig::default());
    let mut ctrl = Controller::new(regs.clone(), cfg)?;
    let mut ev = EventBuffer::new(
        regs.clone(),
        sim.alloc(dwc3::regs::EVENT_BUFFERS_SIZE, 64),
        ctrl.detected().imod_interval,
    )?;
    ctrl.init(sim, &mut ev).await?;
    ctrl.start(sim, &mut ev).await?;
    let mut g = ctrl.gadget(regs.clone(), sim.alloc(dwc3::gadget::EP0_MEM_BYTES, 64))?;
    g.connect(sim, &mut ev).await?;
    let now = hw::Clock::now(sim);
    sim.with_device(|m, _| m.attach(Speed::High, now));
    let mut reply = sim.alloc(64, 64);
    let mut desc = None;
    let mut asked = 0;
    for _ in 0..200 {
        hw::Sleep::sleep(sim, us(50)).await;
        let mut setups = Vec::new();
        {
            let batch = ev.batch(sim)?;
            for e in batch {
                if let Handled::Setup(s) = g.handle(sim, e).await? {
                    setups.push(s);
                }
            }
        }
        for s in setups {
            let d = device_descriptor(64);
            let n = d.len().min(usize::from(s.packet.length));
            reply.write_bytes(0, &d[..n]);
            reply.sync_for_device(0, n);
            let data = Segment::new(reply.bus_addr(), n as u32);
            g.reply(sim, Reply::In { data, zero: false }).await?;
        }
        if g.is_connected() && asked == 0 {
            sim.with_device(|m, _| {
                m.control(
                    SetupPacket::get_descriptor(descriptor::DEVICE, 0, 0, 18),
                    &[],
                );
                m.control(SetupPacket::set_address(9), &[]);
            });
            asked = 1;
        }
        while let Some(r) = sim.with_device(|m, _| m.take_result()) {
            match r {
                HostResult::Control(Some(d)) if desc.is_none() => desc = Some(d),
                HostResult::Control(Some(_)) => {
                    return Ok((
                        desc.unwrap_or_default(),
                        sim.with_device(|m, _| m.address()),
                    ));
                }
                _ => return Err(dwc3::Fault::Protocol.into()),
            }
        }
        if !g.is_connected() && asked == 1 {
            return Err(dwc3::Error::Gone);
        }
    }
    Err(dwc3::Fault::Protocol.into())
}

/// The result, the accesses made, the offsets of reads made after the
/// removal, and the index of the last read.
fn removed_after(k: u64) -> (dwc3::Result<Up>, u64, Vec<usize>, u64) {
    let sim = Sim::new(Dwc3Model::new(ModelConfig::default()), DMA_BASE);
    let removal = Removal::after(k);
    let lost = LostReads {
        removal: &removal,
        at: RefCell::new(Vec::new()),
        last_read: core::cell::Cell::new(0),
    };
    let regs = Faulty::new(sim.mmio(), (&lost, &removal));
    let r = sim
        .run_within(HANG, scenario(&sim, &regs))
        .unwrap_or_else(|| panic!("dwc3: gone after {k} accesses hung"));
    let at = lost.at.take();
    (r, removal.accesses(), at, lost.last_read.get())
}

/// Findings it pinned: the PHY bracket's restore of `GUSB2PHYCFG` after
/// an endpoint command read all ones and wrote it back, finishing `Ok`
/// (fixed: `Gadget::guard_exit` reports `Gone`).
#[test]
fn surprise_removal_at_every_access_is_gone() {
    let (clean, n, lost, last_read) = removed_after(u64::MAX);
    let clean = clean.expect("clean run");
    assert_eq!(clean.0.len(), 18);
    assert_eq!(clean.1, 9);
    assert_eq!(lost, []);
    assert!(n > 200, "the scenario made {n} accesses");
    eprintln!("dwc3: the clean scenario makes {n} register accesses, the last read at {last_read}");
    let mut finished = 0u64;
    for k in 0..=n {
        let (r, _, lost, _) = removed_after(k);
        match r {
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "gone after {k} of {n}: {e:?}"),
            Ok(v) => {
                assert_eq!(lost, [], "gone after {k} of {n}: Ok having read all ones");
                assert_eq!(v, clean, "gone after {k}: Ok, differently");
                // Only a removal after the last read (the batch's
                // acknowledging writes follow it) may go unnoticed.
                assert!(k > last_read, "gone after {k} (last read {last_read}): Ok");
                finished += 1;
            }
        }
    }
    assert!(finished <= n - last_read, "{finished} runs finished");
}
