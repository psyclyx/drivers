//! Cross-engine DMA ownership, shared interrupts and remote isolation.
mod common;
use ath10k::{
    Controller, Engine, Error, Escalation, Invalid, Service, State, Wait, ce, htt, regs,
    target::{FRAME, INDEX_BYTES},
    wdi,
    wmi::Firmware,
};
use ath10k_model::{Fault, Model, ModelConfig};
use common::*;
use hw::{Bound, BusAddr, DmaBuffer, Segment, dma::HostDma, time::us};
use probe::{Faulty, Removal};
use sim::Sim;

fn mem(addr: u64, bytes: usize) -> HostDma<Vec<u8>> {
    HostDma::new(vec![0; bytes], BusAddr(addr))
}

#[test]
fn cross_engine_aliases_fail_before_mmio_or_dma() {
    let sim = Sim::new(Model::new(ModelConfig::firmware()), BASE);
    let reserved = [0x10000, 0x80000, 0x90000, 0xa0000, 0xb0000, 0xc0000];
    for offset in reserved {
        let buffers = ce::Buffers {
            pipes: core::array::from_fn(|i| mem((i as u64 + 1) * 65536, 16384)),
            indices: mem(0x90000, INDEX_BYTES),
        };
        let mut ctl = Controller::new(sim.mmio(), buffers, config()).unwrap();
        let mut data = htt::Data::<_, 2>::new(
            htt::Buffers {
                bank: mem(0xa0000, SETTINGS.tx_bytes()),
                pool: mem(0xb0000, SETTINGS.rx.bytes()),
                index: mem(0xc0000, 4),
            },
            SETTINGS,
        )
        .unwrap();
        // Only the last four bytes overlap the reserved allocation.
        let mut fw = Firmware::new(mem(offset - 1020, 1024), htt::Format::Native);
        let mut scratch = Scratch::new();
        assert_eq!(
            sim.run(
                ctl.start(&sim, &mut fw, &mut data, &mut scratch.workspace(), |_| Ok(
                    ()
                ))
            ),
            Err(Invalid::Memory.into())
        );
        assert_eq!(ctl.state(), State::Attached);
        assert_eq!(sim.trace().len(), 0);
    }
}

#[test]
fn before_a_cancelled_boot_resumes_it_checks_the_same_owners() {
    let (sim, mut ctl, mut fw, mut first) = full_world_with_startup();
    let mut workspace = Scratch::new();
    assert!(
        sim.run_within(
            us(1),
            ctl.start(
                &sim,
                &mut fw,
                &mut first,
                &mut workspace.workspace(),
                |_| Ok(())
            )
        )
        .is_none()
    );
    assert_eq!(ctl.state(), State::Negotiating);
    let mut alternate = data(&sim, SETTINGS);
    let mut other = Fw::new(sim.alloc(1024, 64), htt::Format::Native);
    let start = sim.trace().len();
    for (arena, plane) in [(&mut fw, &mut alternate), (&mut other, &mut first)] {
        assert_eq!(
            sim.run(ctl.start(&sim, arena, plane, &mut workspace.workspace(), |_| Ok(()))),
            Err(Invalid::Memory.into())
        );
    }
    assert_eq!(sim.trace().len(), start);
    sim.run(ctl.start(
        &sim,
        &mut fw,
        &mut first,
        &mut workspace.workspace(),
        |_| Ok(()),
    ))
    .unwrap();
    assert_eq!(ctl.state(), State::Running);
    assert_clean(&sim);
}

fn full_world_with_startup() -> (S, C, Fw, Plane) {
    let (sim, ctl) = world_with(
        ModelConfig {
            startup: us(20),
            ..ModelConfig::firmware()
        },
        &config(),
    );
    let fw = Fw::new(sim.alloc(1024, 64), htt::Format::Native);
    let plane = data(&sim, SETTINGS);
    (sim, ctl, fw, plane)
}

fn packet(fragments: &[Segment]) -> htt::Packet<'_> {
    htt::Packet {
        fragments,
        len: 64,
        vdev: 1,
        tid: 4,
        mode: htt::Encapsulation::Ethernet,
        options: htt::Options::NONE,
        checksum: false,
        frequency: None,
    }
}

#[test]
fn doorbells_and_transient_payloads_stay_out_of_owned_memory() {
    let (sim, mut ctl) = world_with(ModelConfig::firmware(), &config());
    let arena = sim.alloc(1024, 64);
    let arena_addr = arena.bus_addr();
    let mut fw = Fw::new(arena, htt::Format::Native);
    let mut plane = data(&sim, SETTINGS);
    let mut io = Scratch::new();
    sim.run(ctl.start(&sim, &mut fw, &mut plane, &mut io.workspace(), |_| Ok(())))
        .unwrap();
    let mut ipa = wdi::Offload::new(wdi_buffers(&sim), WDI, &plane).unwrap();
    ipa.prepare_for(&ctl, &plane, &sim).unwrap();
    let regions = ipa.resources();
    let initial = sim.trace().len();
    for tx in [BASE, arena_addr, regions.receive.addr, regions.ce.addr] {
        let bells = wdi::Doorbells { tx, ..BELLS };
        assert_eq!(
            sim.run(ipa.bind(&mut ctl, &sim, &plane, bells, &mut io.rx, |_| Ok(()))),
            Err(Invalid::Memory.into())
        );
        assert_eq!(ipa.state(), wdi::State::Prepared);
    }
    assert_eq!(sim.trace().len(), initial);
    sim.run(ipa.bind(&mut ctl, &sim, &plane, BELLS, &mut io.rx, |_| Ok(())))
        .unwrap();
    let clean = sim.trace().len();
    for addr in [
        BASE,
        arena_addr,
        regions.receive.addr,
        regions.tx.addr,
        regions.pool.addr,
        BELLS.rx,
    ] {
        let frags = [Segment::new(addr, 64)];
        assert_eq!(
            plane.transmit(&mut ctl, &sim, packet(&frags)),
            Err(Invalid::Memory.into())
        );
        assert_eq!(plane.pending(), 0);
    }
    assert_eq!(sim.trace().len(), clean);
    assert_clean(&sim);
}

#[test]
fn selective_parent_snapshot_leaves_sibling_and_firmware_lines_asserted() {
    let (sim, mut ctl) = world();
    bring_up(&sim, &mut ctl);
    let irq = ctl.irq_handle();
    let foreign = 6;
    sim.with_device(|m, _| {
        m.set(regs::HOST_IS.at(foreign, regs::STRIDE).offset, 1);
        m.set(regs::HOST_IE.at(foreign, regs::STRIDE).offset, 1);
        m.raise(Engine::Command, 1, 0);
    });
    assert_eq!(sim.asserted_vectors(), [0, 2, 3, 6]);
    let mut ready = Vec::new();
    let selected = Engine::Control.bit() | Engine::Command.bit();
    let remaining = irq
        .take_owned(selected, |event| ready.push(ctl.on_irq(&sim, event)))
        .unwrap();
    assert_eq!(
        ready,
        [
            Escalation::Service(Engine::Control),
            Escalation::Service(Engine::Command)
        ]
    );
    assert_eq!(remaining, Engine::Event.bit() | 1 << foreign);
    assert_eq!(sim.asserted_vectors(), [2, 6]);
    assert_eq!(
        irq.take_owned(u16::MAX, |event| assert_eq!(event.engine, Engine::Event)),
        Ok(1 << foreign)
    );
    assert_eq!(sim.asserted_vectors(), [6]);
    sim.with_device(|m, _| m.vanish());
    assert!(!sim.irq_asserted());
    assert_eq!(sim.asserted_vectors(), []);
    assert_eq!(irq.take_owned(u16::MAX, |_| panic!()), Err(Error::Gone));
}

#[test]
fn interrupt_removal_including_posted_acknowledgement() {
    let exercise = |nth| {
        let sim = Sim::new(Model::new(ModelConfig::default()), BASE);
        let fault = Removal::after(nth);
        let m = Faulty::new(sim.mmio(), &fault);
        let ctl = Controller::new(&m, alloc(&sim, DEPTHS), config()).unwrap();
        let irq = ctl.irq_handle();
        sim.with_device(|model, _| {
            for id in [Engine::Control, Engine::Data] {
                model.set(regs::HOST_IE.at(id as usize, regs::STRIDE).offset, 1);
                model.raise(id, 1, 0x20);
            }
        });
        let mut handled = Vec::new();
        let result = irq.take_owned(u16::MAX, |event| handled.push(event.engine));
        if fault.lost_reads() != 0 {
            assert_eq!(result, Err(Error::Gone));
            assert!([Engine::Control, Engine::Data].starts_with(&handled));
        } else {
            assert_eq!(result, Ok(0));
            assert_eq!(handled, [Engine::Control, Engine::Data]);
        }
        fault.accesses()
    };
    let count = exercise(u64::MAX);
    assert_eq!(count, 11);
    for n in 0..=count {
        exercise(n);
    }
}

#[test]
fn crash_supersedes_host_activity_until_isolation() {
    let (sim, mut ctl, mut fw, mut plane) = operational();
    let payload = sim.alloc(64, 64);
    let fragments = [Segment::new(payload.bus_addr(), 64)];
    sim.with_device(|model, _| model.inject(Fault::Pause));
    let id = plane.transmit(&mut ctl, &sim, packet(&fragments)).unwrap();
    let saved = ctl.irq_handle().take_irq(Engine::Control).unwrap();
    sim.with_device(|m, _| m.vanish());
    sim.clear_trace();
    ctl.removed(&sim);
    assert_eq!(ctl.on_irq(&sim, saved), Escalation::Isolate);
    assert_eq!(ctl.state(), State::Removed);
    let mut scratch = [0; FRAME];
    assert_eq!(ctl.quiesce(&sim), Err(Error::Gone));
    assert_eq!(ctl.poll(&sim, &mut scratch).err(), Some(Error::Gone));
    assert_eq!(
        sim.run(ctl.send_wait(&sim, Service::Htt, b"test", &mut scratch, |_| Ok(()))),
        Err(Error::Gone)
    );
    assert_eq!(
        sim.run(
            ctl.wait_for(&sim, &mut scratch, Wait::Drain, fast().drain, |_| Ok(Some(
                ()
            )))
        ),
        Err(Error::Gone)
    );
    assert_eq!(plane.pending(), 1);
    assert_eq!(sim.trace().len(), 0);
    sim.with_device(|m, _| m.reset());
    let mut cancelled = Vec::new();
    ctl.after_reset(&sim);
    fw.after_reset();
    plane.after_reset(|tag| cancelled.push(tag));
    assert_eq!(cancelled, [id]);
    assert_eq!(ctl.state(), State::Stopped);
    sim.run(ctl.start(
        &sim,
        &mut fw,
        &mut plane,
        &mut Scratch::new().workspace(),
        |_| Ok(()),
    ))
    .unwrap();
    assert_clean(&sim);
}

#[test]
fn polling_interval_must_advance_nonzero_waits() {
    let (sim, _) = world();
    let mut cfg = config();
    cfg.timeouts.operation = Bound::new(us(4), us(0));
    assert_eq!(
        Controller::new(sim.mmio(), alloc(&sim, DEPTHS), cfg).err(),
        Some(Invalid::Timing.into())
    );
    cfg.timeouts.operation = Bound::new(us(0), us(0));
    assert!(Controller::new(sim.mmio(), alloc(&sim, DEPTHS), cfg).is_ok());
}

#[test]
fn pre_reset_engine_fault_does_not_stop_a_new_session() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    let old = c.irq_handle();
    s.with_device(|m, _| m.raise(Engine::Data, 1, 0x20));
    let fault = old.take_irq(Engine::Data).unwrap();
    assert_eq!(fault.misc, 0x20);
    c.quiesce(&s).unwrap();
    c.after_reset(&s);
    s.with_device(|m, _| *m = Model::new(ModelConfig::default()));
    bring_up(&s, &mut c);
    assert_eq!(c.on_irq(&s, fault), Escalation::None);
    assert_eq!(c.state(), State::Configured);
    assert_eq!(c.fault(), None);
    s.with_device(|m, _| m.raise(Engine::Data, 1, 0x20));
    let fresh = c.irq_handle().take_irq(Engine::Data).unwrap();
    assert_eq!(c.on_irq(&s, fresh), Escalation::Restart);
    assert_eq!(c.state(), State::Failed);
    c.quiesce(&s).unwrap();
    c.after_reset(&s);
}

#[test]
fn mask_writes_must_reach_the_ce_before_lifecycle_changes() {
    let (s, mut c) = world();
    s.with_device(|m, _| m.inject(Fault::Mask(Engine::Event)));
    let error = Error::Device(ath10k::Fault::Mask(Engine::Event as u8));
    assert_eq!(c.configure(&s), Err(error));
    assert_eq!(c.state(), State::Failed);
    s.with_device(|m, _| m.reset());
    c.after_reset(&s);
    bring_up(&s, &mut c);
    s.with_device(|m, _| m.inject(Fault::Mask(Engine::Data)));
    assert_eq!(
        c.quiesce(&s),
        Err(ath10k::Fault::Mask(Engine::Data as u8).into())
    );
    assert_eq!(c.state(), State::Failed);
    s.with_device(|m, _| m.inject(Fault::None));
    c.quiesce(&s).unwrap();
}

#[test]
fn stale_control_owner_cannot_poll_or_submit_after_recovery() {
    use ath10k::wmi::{Request, Sleep};
    let (s, mut c, mut fw, mut plane) = operational();
    let mut stale = fw.management().unwrap();
    let mut memory = Scratch::new();
    let mut io = memory.workspace();
    stale.submit(&mut c, &s, Request::Echo(11), io.tx).unwrap();
    assert!(stale.pending().is_some());
    s.with_device(|m, _| m.reset());
    c.after_reset(&s);
    fw.after_reset();
    plane.after_reset(|_| panic!());
    s.run(c.start(&s, &mut fw, &mut plane, &mut io, |_| Ok(())))
        .unwrap();
    let mut fresh = fw.management().unwrap();
    fresh.submit(&mut c, &s, Request::Echo(11), io.tx).unwrap();
    let bad = Error::Invalid(Invalid::State);
    s.clear_trace();
    assert_eq!(stale.poll(&mut c, &s, io.rx).err(), Some(bad));
    assert_eq!(
        s.run(stale.finish(&mut c, &s, io.rx, |_| panic!())),
        Err(bad)
    );
    assert_eq!(
        s.run(stale.issue(&mut c, &s, Request::Echo(11), &mut io, |_| panic!())),
        Err(bad)
    );
    assert_eq!(
        s.run(stale.suspend(&mut c, &s, Sleep::Wireless, &plane, &mut io, |_| panic!())),
        Err(bad)
    );
    assert_eq!(s.trace().len(), 0);
    s.run(fresh.finish(&mut c, &s, io.rx, |_| Ok(()))).unwrap();
    assert!(fresh.pending().is_none());
}

#[test]
fn unrelated_index_table_is_not_the_same_transport() {
    let (s, mut c, mut fw, mut plane) = operational();
    let mut first = fw.management().unwrap();
    let stale = c.irq_handle();
    s.with_device(|m, _| m.raise(Engine::Data, 1, 0x20));
    let capture = stale.take_irq(Engine::Data).unwrap();
    c.quiesce(&s).unwrap();
    s.with_device(|m, _| m.reset());
    let mut next = Controller::new(s.mmio(), alloc(&s, DEPTHS), config()).unwrap();
    let mut memory = Scratch::new();
    let mut io = memory.workspace();
    s.clear_trace();
    assert!(
        s.run(next.start(&s, &mut fw, &mut plane, &mut io, |_| panic!()))
            .is_err()
    );
    assert_eq!(s.trace().len(), 0);
    fw.after_reset();
    plane.after_reset(|_| panic!());
    s.run(next.start(&s, &mut fw, &mut plane, &mut io, |_| Ok(())))
        .unwrap();
    assert_eq!(next.on_irq(&s, capture), Escalation::None);
    assert!(
        first
            .submit(&mut next, &s, ath10k::wmi::Request::Echo(1), io.tx)
            .is_err()
    );
    next.quiesce(&s).unwrap();
}
