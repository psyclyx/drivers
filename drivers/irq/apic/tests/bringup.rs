//! Attach, `setup_local_APIC`, the tear-down sequences and the x2APIC
//! mode switch against the model.

mod common;

use apic::regs::{
    APIC_ESR, APIC_LVT0, APIC_LVT1, APIC_LVTERR, APIC_LVTPC, APIC_LVTT, APIC_LVTTHMR, APIC_SPIV,
    APIC_TASKPRI, Lvt,
};
use apic::wire::x2apic_logical_id;
use apic::{
    Config, Error, ExtNmi, Ipi, LocalApic, Mode, Transport, Unsupported, X2ApicState, XApic, mode,
};
use apic_model::{ApicModel, ModelConfig, ModelMsr};
use common::*;
use hw::Level;
use sim::DMA_BASE;
use sim::{Access, Sim};

fn lvt(sim: &S, reg: hw::Reg<Lvt>) -> u32 {
    use hw::Mmio;
    sim.mmio().read32(reg.offset)
}

#[test]
fn attach_reads_and_writes_nothing() {
    let w = world(ModelConfig::default());
    assert_eq!(w.apic.version(), 0x14);
    assert_eq!(w.apic.maxlvt(), 5);
    assert!(w.apic.is_integrated() && w.apic.is_xapic() && !w.apic.is_x2apic());
    assert_eq!(w.apic.id(), 0);
    assert_eq!(w.io.version(), 0x20);
    assert_eq!(w.io.entries(), 24);
    assert!(w.io.has_eoi_register());
    assert_eq!((w.io.gsi_base(), w.io.gsi_end()), (0, 23));
    assert_eq!(w.io.pin_of(9), Some(9));
    assert_eq!(w.io.pin_of(24), None);
    // Only the I/O APIC index register is written.
    assert!(
        w.sim
            .trace()
            .iter()
            .all(|a| !matches!(a, Access::Write { offset, .. } if *offset < 0x1000))
    );
    assert!(w.cfg.tsc_deadline, "QEMU-like hypervisor CPU with deadline");
}

#[test]
fn setup_follows_setup_local_apic() {
    let w = world(ModelConfig::default());
    w.sim.clear_trace();
    assert!(w.apic.setup(&w.sim));
    let t = w.sim.trace();
    let spiv_writes = writes(&t, APIC_SPIV.offset);
    // Soft-disable first, then enable with the spurious vector.
    assert_eq!(spiv_writes.len(), 2);
    assert_eq!(spiv_writes[0].1 & 0x100, 0);
    assert_eq!(spiv_writes[1].1, 0x1ff);
    let disable = find_write(&t, APIC_SPIV.offset, |v| v & 0x100 == 0).unwrap();
    let tpr = find_write(&t, APIC_TASKPRI.offset, |v| v == 0x10).unwrap();
    let enable = find_write(&t, APIC_SPIV.offset, |v| v == 0x1ff).unwrap();
    let lint0 = find_write(&t, APIC_LVT0.offset, |_| true).unwrap();
    let lint1 = find_write(&t, APIC_LVT1.offset, |_| true).unwrap();
    let err = find_write(&t, APIC_LVTERR.offset, |v| v == 0xfe).unwrap();
    assert!(disable < tpr && tpr < enable && enable < lint0 && lint0 < lint1 && lint1 < err);
    // lapic_setup_esr: ESR cleared before and after the vector goes in.
    let esr = writes(&t, APIC_ESR.offset);
    assert_eq!(esr.len(), 2);
    assert!(find_write(&t, APIC_ESR.offset, |_| true).unwrap() < err);
    // Firmware left LINT0 masked: ExtINT stays masked; LINT1 is the BSP's NMI.
    assert_eq!(lvt(&w.sim, APIC_LVT0), 0x1_0700);
    assert_eq!(lvt(&w.sim, APIC_LVT1), 0x400);
    assert_eq!(lvt(&w.sim, APIC_LVTERR), 0xfe);
    assert!(w.apic.is_enabled());
    assert_eq!(w.apic.task_priority(), 0x10);
    assert_eq!(w.apic.processor_priority(), 0x10);
}

#[test]
fn lint_choices_follow_the_board() {
    // PIC mode: the BSP takes ExtINT on LINT0.
    let w = world_with(
        ModelConfig::default(),
        Config {
            pic_mode: true,
            ..config(&ModelConfig::default())
        },
    );
    w.apic.setup(&w.sim);
    assert_eq!(lvt(&w.sim, APIC_LVT0), 0x700);
    // An AP: LINT0 masked, LINT1 masked.
    let w = world_with(
        ModelConfig::default(),
        Config {
            bsp: false,
            ..config(&ModelConfig::default())
        },
    );
    w.apic.setup(&w.sim);
    assert_eq!(lvt(&w.sim, APIC_LVT0), 0x1_0700);
    assert_eq!(lvt(&w.sim, APIC_LVT1), 0x1_0400);
    // apic_extnmi=all on an AP.
    let w = world_with(
        ModelConfig::default(),
        Config {
            bsp: false,
            extnmi: ExtNmi::All,
            ..config(&ModelConfig::default())
        },
    );
    w.apic.setup(&w.sim);
    assert_eq!(lvt(&w.sim, APIC_LVT1), 0x400);
}

#[test]
fn stale_isr_is_eoid_and_irr_warned() {
    let w = world(ModelConfig::default());
    w.apic.setup(&w.sim);
    // Two interrupts in service (a crashed kernel's leftovers) and one pending.
    for v in [0x40, 0x80] {
        w.apic
            .try_send(&w.sim, Ipi::to(apic::Dest::SelfOnly, v))
            .unwrap();
    }
    assert_eq!(accept(&w.sim, 0), Some(0x80));
    assert_eq!(accept(&w.sim, 0), None, "0x40 is below the running 0x80");
    w.apic
        .try_send(&w.sim, Ipi::to(apic::Dest::SelfOnly, 0x90))
        .unwrap();
    assert_eq!(accept(&w.sim, 0), Some(0x90));
    w.apic
        .try_send(&w.sim, Ipi::to(apic::Dest::SelfOnly, 0x50))
        .unwrap();
    let eois = w.sim.with_device(|m, _| m.eois(0));
    assert!(w.apic.setup(&w.sim));
    assert_eq!(
        w.sim.with_device(|m, _| m.eois(0)) - eois,
        2,
        "one EOI per ISR bit"
    );
    assert!(w.apic.isr_bits().iter().all(|&x| x == 0));
    assert!(
        w.sim
            .logs()
            .iter()
            .any(|(l, s)| *l == Level::Warn && s.starts_with("stale IRR"))
    );
    assert_eq!(w.apic.highest_requested(), Some(0x50));
}

#[test]
fn clear_masks_every_lvt_error_first() {
    let w = world(ModelConfig::default());
    w.apic.setup(&w.sim);
    w.sim.clear_trace();
    w.apic.clear();
    let t = w.sim.trace();
    let first_err = find_write(&t, APIC_LVTERR.offset, |_| true).unwrap();
    for reg in [APIC_LVTT, APIC_LVT0, APIC_LVT1, APIC_LVTPC, APIC_LVTTHMR] {
        assert!(find_write(&t, reg.offset, |_| true).unwrap() > first_err);
        assert_eq!(lvt(&w.sim, reg), 0x1_0000, "{reg:?}");
    }
    assert_eq!(writes(&t, APIC_LVTERR.offset)[0].1, 0x1_00fe);
    assert_eq!(lvt(&w.sim, APIC_LVTERR), 0x1_0000);
    w.apic.soft_disable();
    assert!(!w.apic.is_enabled());
}

#[test]
fn virtual_wire_and_disconnect() {
    let w = world(ModelConfig::default());
    w.apic.init_virtual_wire();
    assert_eq!(w.apic.spiv().0, 0x3ff);
    assert_eq!(lvt(&w.sim, APIC_LVT0), 0x700);
    assert_eq!(lvt(&w.sim, APIC_LVT1), 0x400);
    w.apic.setup(&w.sim);
    w.apic.disconnect(false);
    assert_eq!(w.apic.spiv().0 & 0x1ff, 0x10f);
    assert_eq!(lvt(&w.sim, APIC_LVT0), 0x700);
    assert_eq!(lvt(&w.sim, APIC_LVT1), 0x400);
    w.apic.disconnect(true);
    assert_eq!(lvt(&w.sim, APIC_LVT0), 0x1_0000);
}

#[test]
fn x2apic_attach_and_setup_over_msrs() {
    let model = ModelConfig {
        cpus: 2,
        id_stride: 0x11,
        ..ModelConfig::default()
    };
    let w = world_x2(model, 1);
    assert!(w.apic.is_x2apic());
    assert_eq!(w.apic.id(), 0x11);
    assert_eq!(w.apic.logical_id(), x2apic_logical_id(0x11));
    assert_eq!(w.apic.logical_id(), 0x1_0002);
    assert!(w.apic.setup(&w.sim));
    w.apic.clear();
    w.apic.setup(&w.sim);
    assert!(w.apic.is_enabled());
    assert_eq!(
        w.sim.with_device(|m, _| m.gp_faults(1)),
        0,
        "no illegal MSR access"
    );
    assert!(!w.cfg.bsp);
    // Linux skips DFR/ID/LDR/LVR writes; DFR reads as all ones.
    assert_eq!(w.apic.regs().read32(0xe0), u32::MAX);
    w.apic.regs().write32(0xd0, 5);
    assert_eq!(w.sim.with_device(|m, _| m.gp_faults(1)), 0);
}

#[test]
fn mode_transitions_on_the_model() {
    let sim = Sim::new(ApicModel::new(ModelConfig::default()), DMA_BASE);
    let msr = ModelMsr::new(&sim, 0);
    let f = features(&ModelConfig::default());
    assert_eq!(mode::mode(&msr), Mode::XApic);
    assert_eq!(mode::base_address(&msr), 0xfee0_0000);
    assert_eq!(mode::check_x2apic(&msr, &f, true), X2ApicState::Off);
    assert_eq!(mode::enable_x2apic(&msr, &f), Ok(true));
    assert_eq!(mode::check_x2apic(&msr, &f, true), X2ApicState::On);
    // The xAPIC page is gone in x2APIC mode.
    assert_eq!(
        LocalApic::new(XApic(sim.mmio()), Config::LINUX).err(),
        Some(Error::Gone)
    );
    assert_eq!(mode::disable_x2apic(&msr, 0, false), Ok(true));
    assert_eq!(mode::mode(&msr), Mode::XApic);
    assert_eq!(sim.with_device(|m, _| m.gp_faults(0)), 0);
    assert!(LocalApic::new(XApic(sim.mmio()), Config::LINUX).is_ok());

    // Firmware locked x2APIC on.
    let locked = ModelConfig {
        start_x2apic: true,
        x2apic_locked: true,
        ..ModelConfig::default()
    };
    let sim = Sim::new(ApicModel::new(locked), DMA_BASE);
    let msr = ModelMsr::new(&sim, 0);
    assert_eq!(mode::check_x2apic(&msr, &f, true), X2ApicState::OnLocked);
    let is_locked = mode::x2apic_hw_locked(&msr, true);
    assert_eq!(
        mode::disable_x2apic(&msr, 0, is_locked),
        Err(Unsupported::X2ApicLocked.into())
    );
    assert_eq!(mode::mode(&msr), Mode::X2Apic);
    // No x2APIC at all.
    let none = ModelConfig {
        x2apic: false,
        ..ModelConfig::default()
    };
    let f = features(&none);
    let sim = Sim::new(ApicModel::new(none), DMA_BASE);
    let msr = ModelMsr::new(&sim, 0);
    assert_eq!(mode::check_x2apic(&msr, &f, false), X2ApicState::Disabled);
    assert_eq!(
        mode::enable_x2apic(&msr, &f),
        Err(Unsupported::NoX2Apic.into())
    );
}

#[test]
fn vanished_apic_is_gone() {
    let sim = Sim::new(ApicModel::new(ModelConfig::default()), DMA_BASE);
    sim.with_device(|m, _| m.vanish());
    assert_eq!(
        LocalApic::new(XApic(sim.mmio()), Config::LINUX).err(),
        Some(Error::Gone)
    );
    assert_eq!(
        apic::IoApic::new(
            hw::Window::new(sim.mmio(), apic_model::IOAPIC_BASE),
            0,
            false
        )
        .err(),
        Some(Error::Gone)
    );
}

/// Registers that are `Sync` (unlike `ArrayMmio`): the `LocalApic`
/// futures borrow the APIC, so they are `Send` iff its transport is `Sync`.
/// Reads answer an integrated xAPIC (version 0x14, six LVTs).
struct SyncRegs;
impl hw::Mmio for SyncRegs {
    fn read32(&self, offset: usize) -> u32 {
        if offset == apic::regs::APIC_LVR.offset {
            0x0005_0014
        } else {
            0
        }
    }
    fn write32(&self, _: usize, _: u32) {}
    fn read16(&self, _: usize) -> u16 {
        0
    }
    fn write16(&self, _: usize, _: u16) {}
    fn read8(&self, _: usize) -> u8 {
        0
    }
    fn write8(&self, _: usize, _: u8) {}
}

#[test]
fn control_futures_are_send() {
    use apic::{Dest, Ipi, NoMsr, Timer};
    let hal = hw::NopHal::<SyncRegs, hw::dma::HostDma<[u8; 0]>>::new();
    let apic = LocalApic::new(XApic(SyncRegs), Config::LINUX).unwrap();
    let send = apic.send(&hal, Ipi::to(Dest::Physical(1), 0x40));
    hw::testing::assert_send(&send);
    let start = apic.start_ap(&hal, 1, 0x08);
    hw::testing::assert_send(&start);
    let mut timer = Timer::new(XApic(SyncRegs), NoMsr, &Config::LINUX, true);
    let cal = timer.calibrate(&hal, Config::LINUX.timeouts.calibration);
    hw::testing::assert_send(&cal);
    // The README records these (debug build).
    std::println!(
        "send {} start_ap {} calibrate {}",
        size_of_val(&send),
        size_of_val(&start),
        size_of_val(&cal)
    );
    assert!(size_of_val(&start) <= 1024);
}
