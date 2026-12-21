//! Cancellation, reset ownership, stale change bits and DMA handoff.

mod common;

use common::Harness;
use hw::{
    BusAddr,
    dma::HostDma,
    time::{ms, us},
};
use probe::fault::{DropWrites, Faulty, Removal};
use proptest::prelude::*;
use sim::{Access, Sim};
use xhci::{
    Command, CommandRing, Config, Controller, Dcbaa, Error, Fault, Invalid, Portsc, Quirks, Result,
    Timeouts, Wait,
    regs::{CONFIG, DCBAAP, Usbcmd, Usbsts},
};
use xhci_model::{
    DeviceSpeed, ModelConfig, Record, VirtualDevice, XhciModel, audit::assert_audit_clean,
};

fn writes(sim: &Sim<XhciModel>) -> Vec<u32> {
    sim.trace()
        .into_iter()
        .filter_map(|a| match a {
            Access::Write { value, .. } => Some(value as u32),
            _ => None,
        })
        .collect()
}

#[test]
fn interrupted_host_reset_keeps_the_quiet_period_and_never_reposts() {
    let h = Harness::new(
        ModelConfig {
            reset_delay: ms(3),
            cnr_delay: ms(4),
            ..ModelConfig::default()
        },
        Quirks::INTEL_HOST,
        1,
        16,
    );
    let s = &h.sim;
    s.run(h.ctrl.halt(s)).unwrap();
    s.clear_trace();
    let start = s.now();
    let mut request = h.ctrl.begin_reset(s).unwrap();
    let trace = s.trace();
    for _ in 0..3 {
        assert_eq!(s.run_within(us(300), request.finish(s)), None);
        assert_eq!(
            s.trace(),
            trace,
            "a register access within the quiet period"
        );
    }
    for delay in [ms(1), ms(2)] {
        assert_eq!(s.run_within(delay, request.finish(s)), None);
        assert!(h.ctrl.usbsts().is_set(Usbsts::CNR));
        assert_eq!(h.ctrl.usbcmd().is_set(Usbcmd::HCRST), delay == ms(1));
        let busy = Err(Invalid::Busy.into());
        assert_eq!(s.run(h.ctrl.reset(s)), busy);
        assert_eq!(s.run(h.ctrl.start(s)), busy);
        assert_eq!(s.run(h.ctrl.run(s, &h.intr, 40_000)), busy);
        assert_eq!(h.ctrl.program_checked(s, &h.dcbaa, &h.cmd_ring), busy);
    }
    s.run(request.finish(s)).unwrap();
    assert!(s.now() - start >= ms(7));
    assert_eq!(writes(s), [Usbcmd::HCRST.mask()]);
    s.with_device(|m, _| assert_eq!(m.records, [Record::Reset]));
    assert_audit_clean(s, h.ctrl.capabilities());
}

#[test]
fn wait_timeouts_keep_the_original_hcrst() {
    let h = Harness::with_timeouts(
        ModelConfig {
            reset_delay: ms(2),
            cnr_delay: ms(3),
            ..ModelConfig::default()
        },
        Quirks::NONE,
        1,
        16,
        &Timeouts {
            reset: hw::Bound::new(ms(1), us(100)),
            ..common::fast()
        },
    );
    let s = &h.sim;
    s.clear_trace();
    let mut request = h.ctrl.begin_reset(s).unwrap();
    assert!(matches!(
        s.run(request.finish(s)),
        Err(Error::Timeout {
            waiting_for: Wait::Reset,
            ..
        })
    ));
    s.advance(us(1100));
    assert!(matches!(
        s.run(request.finish(s)),
        Err(Error::Timeout {
            waiting_for: Wait::ControllerReady,
            ..
        })
    ));
    assert_eq!(s.run_within(us(100), h.ctrl.halt(s)), None);
    s.advance(ms(2));
    s.run(request.finish(s)).unwrap();
    assert_eq!(writes(s), [Usbcmd::HCRST.mask()]);
}

#[test]
fn halted_during_start_is_not_safe_to_reset_or_reprogram() {
    let mut h = Harness::default();
    let s = h.sim.clone();
    s.run(h.bring_up()).unwrap();
    s.run(h.ctrl.halt(&s)).unwrap();
    assert_eq!(s.run_within(us(1), h.ctrl.start(&s)), None);
    assert!(h.ctrl.usbsts().is_set(Usbsts::HCH));
    assert!(h.ctrl.usbcmd().is_set(Usbcmd::RS));
    s.clear_trace();
    assert_eq!(s.run(h.ctrl.reset(&s)), Err(Invalid::NotHalted.into()));
    assert_eq!(
        h.ctrl.program_checked(&s, &h.dcbaa, &h.cmd_ring),
        Err(Invalid::NotHalted.into())
    );
    assert_eq!(writes(&s), Vec::<u32>::new());
    s.run(h.ctrl.halt(&s)).unwrap();
    s.run(h.ctrl.reset(&s)).unwrap();
    assert_audit_clean(&s, h.ctrl.capabilities());
}

#[test]
fn stale_change_does_not_complete_a_fresh_port_reset() {
    for (id, speed, warm) in [(1, DeviceSpeed::High, false), (3, DeviceSpeed::Super, true)] {
        let mut h = Harness::new(
            ModelConfig {
                port_reset_duration: ms(99),
                ..ModelConfig::default()
            },
            Quirks::NONE,
            1,
            16,
        );
        let s = h.sim.clone();
        s.run(h.bring_up()).unwrap();
        h.attach(id, speed);
        s.advance(ms(100));
        let p = h.ctrl.port(id);
        let trigger = if warm { Portsc::WPR } else { Portsc::PR };
        p.write(p.read().neutral().with(trigger, 1));
        s.advance(ms(100));
        let before = p.read();
        assert!(before.is_set(Portsc::PRC) && before.is_set(Portsc::CSC));
        assert_eq!(before.is_set(Portsc::WRC), warm);
        s.clear_trace();
        let mut reset = if warm {
            p.begin_warm_reset(&s)
        } else {
            p.begin_reset(&s)
        }
        .unwrap();
        assert_eq!(s.run_within(ms(1), reset.finish(&s)), None);
        assert_eq!(p.begin_reset(&s).err(), Some(Invalid::Busy.into()));
        assert_eq!(s.run_within(ms(70), reset.finish(&s)), None);
        assert!(p.read().resetting());
        assert_eq!(writes(&s).len(), 1);
        s.advance(ms(30));
        assert_eq!(s.run_within(ms(1), reset.finish(&s)), None);
        let recovered = s.now() + ms(9);
        let v = s.run(reset.finish(&s)).unwrap();
        assert_eq!(s.now(), recovered);
        assert!(v.is_enabled() && v.is_set(Portsc::CSC));
        assert!(!v.resetting() && !v.is_set(Portsc::PRC) && !v.is_set(Portsc::WRC));
        let stores = writes(&s);
        assert_eq!(stores.len(), 2);
        assert_eq!(stores[0], before.neutral().with(trigger, 1).0);
        assert_eq!(
            stores[1] & Portsc::RW1CS,
            Portsc::PRC.mask() | if warm { Portsc::WRC.mask() } else { 0 }
        );
        assert_audit_clean(&s, h.ctrl.capabilities());
    }
}

#[test]
fn command_memory_must_fit_and_the_table_write_must_latch() {
    let h = Harness::new(
        ModelConfig {
            ac64: false,
            scratchpad_count: 0,
            ..ModelConfig::default()
        },
        Quirks::NONE,
        1,
        16,
    );
    let s = &h.sim;
    let dma = |base, len| HostDma::new(vec![0; len], BusAddr(base));
    let n = h.ctrl.capabilities().max_slots();
    let small = Dcbaa::new(dma(0x1000, 2048), n - 1).unwrap();
    let dcbaa = Dcbaa::new(dma(0x1000, 2048), n).unwrap();
    let mut ring = CommandRing::new(dma(0x2000, 256), 16, h.ctrl.quirks()).unwrap();
    s.clear_trace();
    assert_eq!(
        h.ctrl.program_checked(s, &small, &ring),
        Err(Invalid::SlotId(n).into())
    );
    let overflow = CommandRing::new(dma(0xffff_ff40, 256), 16, h.ctrl.quirks()).unwrap();
    assert_eq!(
        h.ctrl.program_checked(s, &dcbaa, &overflow),
        Err(Invalid::TransferRange {
            base: 0xffff_ff40,
            len: 256
        }
        .into())
    );
    ring.submit(s, Command::NoOp).unwrap();
    assert_eq!(
        h.ctrl.program_checked(s, &dcbaa, &ring),
        Err(Invalid::Busy.into())
    );
    assert_eq!(writes(s), Vec::<u32>::new());
    for off in [CONFIG.offset, DCBAAP.offset] {
        let mmio = Faulty::new(
            s.mmio(),
            DropWrites {
                offset: h.ctrl.capabilities().op_base() + off,
            },
        );
        let ctrl = Controller::new(mmio, Config::new(Quirks::NONE)).unwrap();
        assert_eq!(
            ctrl.program_checked(s, &h.dcbaa, &h.cmd_ring),
            Err(Fault::Protocol.into())
        );
        s.run(ctrl.reset(s)).unwrap();
    }
    let edge = CommandRing::new(dma(0xffff_ff00, 256), 16, h.ctrl.quirks()).unwrap();
    h.ctrl.program_checked(s, &dcbaa, &edge).unwrap();
    s.run(h.ctrl.reset(s)).unwrap();
}

fn removal(k: u64) -> u64 {
    let s = Sim::new(
        XhciModel::new(ModelConfig {
            legacy: None,
            reset_delay: us(10),
            cnr_delay: us(10),
            halt_delay: us(10),
            scratchpad_count: 0,
            ..ModelConfig::default()
        }),
        sim::DMA_BASE,
    );
    let plan = Removal::after(k);
    let r = s
        .run_within(ms(100), async {
            let ctrl = Controller::new(Faulty::new(s.mmio(), &plan), Config::new(Quirks::NONE))?;
            let mut reset = ctrl.begin_reset(&s)?;
            reset.finish(&s).await?;
            let dcbaa = Dcbaa::new(s.alloc(2048, 64), ctrl.capabilities().max_slots())?;
            let cmd = CommandRing::new(s.alloc(256, 64), 16, ctrl.quirks())?;
            ctrl.program_checked(&s, &dcbaa, &cmd)?;
            let ring = xhci::EventRing::new(s.alloc(256, 64), 16)?;
            let intr = xhci::Interrupter::new(
                ctrl.interrupter_window(ctrl.mmio(), 0),
                ring,
                s.alloc(64, 64),
                ctrl.quirks(),
            )?;
            intr.program(&s, false);
            ctrl.run(&s, &intr, 40_000).await?;
            s.with_device(|m, _| m.attach(3, VirtualDevice::new(DeviceSpeed::Super)));
            s.advance(ms(15));
            let v = ctrl.port(3).begin_warm_reset(&s)?.finish(&s).await?;
            assert!(v.is_enabled());
            ctrl.stop(&s, &intr, true).await?;
            assert_audit_clean(&s, ctrl.capabilities());
            Result::Ok(())
        })
        .unwrap();
    if k < plan.accesses() {
        assert_eq!(r, Err(Error::Gone), "k={k}");
    } else {
        r.unwrap();
    }
    plan.accesses()
}

#[test]
fn surprise_removal_through_host_and_port_reset() {
    let n = removal(u64::MAX);
    println!("host and port reset {n} accesses");
    for k in 0..n {
        removal(k);
    }
}

proptest! {
    #[test]
    fn reset_pulses_and_acks_preserve_unrelated_port_state(raw in any::<u32>(), warm in any::<bool>()) {
        let v = Portsc(raw);
        let active = raw & 0x8000_0010 != 0;
        let changes = raw & if warm { 0x0028_0000 } else { 0x0020_0000 };
        let neutral = raw & (Portsc::RO | Portsc::RWS);
        prop_assert_eq!(v.reset_request(warm), (!active).then_some(Portsc(neutral | if warm {1<<31} else {16})));
        prop_assert_eq!(v.reset_ack(warm), (!active && changes != 0).then_some(Portsc(neutral | changes)));
    }
}

#[test]
fn fault_requires_a_reset_before_programming_and_scratchpads_before_start() {
    let mut h = Harness::default();
    let s = &h.sim;
    s.with_device(|m, _| m.inject(xhci_model::Fault::RaiseHce));
    s.tick();
    s.clear_trace();
    let failed = Err(Fault::ControllerError.into());
    assert_eq!(h.ctrl.program_checked(s, &h.dcbaa, &h.cmd_ring), failed);
    assert_eq!(s.run(h.ctrl.run(s, &h.intr, 40_000)), failed);
    assert_eq!(s.run(h.ctrl.start(s)), failed);
    assert_eq!(writes(s), Vec::<u32>::new());
    s.run(h.ctrl.reset(s)).unwrap();
    assert_eq!(
        h.ctrl.program_checked(s, &h.dcbaa, &h.cmd_ring),
        Err(Invalid::BufferTooSmall { need: 16, have: 0 }.into())
    );
    h.dcbaa.set_scratchpad(BusAddr(0x1001));
    assert_eq!(
        h.ctrl.program_checked(s, &h.dcbaa, &h.cmd_ring),
        Err(Invalid::BufferMisaligned { align: 64 }.into())
    );
}
