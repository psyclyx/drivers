//! Attach and initialisation against the model: what `Controller::new`
//! reads, the register sequence `init` writes (Linux's `i2c_dw_init`
//! order), the access-mode detection, the board rows, the firmware
//! handoff and a vanished controller.

mod common;

use common::*;
use pure_hw::PciId;
use pure_i2c::{Adapter, Func};
use pure_i2c_designware::regs::{
    IC_CON, IC_ENABLE, IC_FS_SCL_HCNT, IC_FS_SCL_LCNT, IC_HS_SCL_HCNT, IC_INTR_MASK, IC_RX_TL,
    IC_SDA_HOLD, IC_SMBUS_INTR_MASK, IC_SS_SCL_HCNT, IC_SS_SCL_LCNT, IC_TX_TL,
};
use pure_i2c_designware::timing::{scl_hcnt, scl_lcnt};
use pure_i2c_designware::{
    AcpiCounts, AcpiParams, Chip, Config, Controller, Error, Flags, Invalid, Lpss, Unsupported,
};
use pure_i2c_designware_model::{DesignWareModel, Fault, ModelConfig};
use pure_sim::pci::ConfigBytes;
use pure_sim::{Access, BusAddr, Sim};

#[test]
fn attach_reads_and_writes_nothing() {
    let (sim, dw) = world(ModelConfig::default());
    let t = sim.trace();
    assert!(t.iter().all(|a| matches!(a, Access::Read { .. })), "{t:?}");
    let hw = dw.info();
    assert_eq!(hw.geometry.tx_fifo_depth, 64);
    assert_eq!(hw.geometry.rx_fifo_depth, 64);
    assert!(hw.geometry.restart_en && !hw.geometry.polling);
    assert_eq!(hw.comp_version, 0x3230_312a);
    // Broxton LPSS: SDA hold 42 ns at 133 MHz = 6 cycles, RX hold forced to 1.
    assert_eq!(hw.sda_hold, 0x0001_0006);
    // `i2c_dw_func`: I2C, 10-bit, the default SMBus set (block read
    // included), protocol mangling; no Quick, no PEC.
    let f = dw.functionality();
    assert!(f.contains(Func::I2C | Func::TEN_BIT_ADDR | Func::SMBUS_READ_BLOCK_DATA));
    assert!(f.contains(Func::PROTOCOL_MANGLING));
    assert!(!f.contains(Func::SMBUS_QUICK) && !f.contains(Func::SMBUS_PEC));
    assert_eq!(dw.config().board.chip, Chip::Lpss(Lpss::Bxt));
}

#[test]
fn init_programs_linux_sequence() {
    let (sim, mut dw) = world(ModelConfig::default());
    sim.clear_trace();
    bring_up(&sim, &mut dw);
    let t = sim.trace();
    let at = |reg: usize| find_write(&t, reg, |_| true).unwrap_or_else(|| panic!("{reg:#x}"));
    // i2c_dw_init: disable, SMBus mask, timings, SDA hold, TX_TL, RX_TL, CON.
    let order = [
        at(IC_ENABLE.offset),
        at(IC_SMBUS_INTR_MASK.offset),
        at(IC_SS_SCL_HCNT.offset),
        at(IC_SS_SCL_LCNT.offset),
        at(IC_FS_SCL_HCNT.offset),
        at(IC_FS_SCL_LCNT.offset),
        at(IC_HS_SCL_HCNT.offset),
        at(IC_SDA_HOLD.offset),
        at(IC_TX_TL.offset),
        at(IC_RX_TL.offset),
        at(IC_CON.offset),
        at(IC_INTR_MASK.offset),
    ];
    assert!(order.windows(2).all(|w| w[0] < w[1]), "{order:?}");
    // Broxton: 133 MHz, SDA fall 171 ns, SCL fall 208 ns.
    let w = |reg: usize| writes(&t, reg)[0].1 as u32;
    assert_eq!(w(IC_SS_SCL_HCNT.offset), scl_hcnt(133_000, 4000, 171, 0));
    assert_eq!(w(IC_SS_SCL_LCNT.offset), scl_lcnt(133_000, 4700, 208, 0));
    assert_eq!(w(IC_FS_SCL_HCNT.offset), scl_hcnt(133_000, 600, 171, 0));
    assert_eq!(w(IC_FS_SCL_LCNT.offset), scl_lcnt(133_000, 1300, 208, 0));
    assert_eq!(w(IC_HS_SCL_HCNT.offset), 0);
    assert_eq!(w(IC_SDA_HOLD.offset), 0x0001_0006);
    assert_eq!(w(IC_TX_TL.offset), 32);
    assert_eq!(w(IC_CON.offset), 0x65);
    assert_eq!(w(IC_INTR_MASK.offset), 0);
    assert_eq!(count_writes(&t, IC_ENABLE.offset), 1);
    sim.with_device(|d, _| {
        assert_eq!(d.stats().ignored_writes, 0);
        // The counts encode 400 kHz less the fall times they reserve
        // (171 + 208 ns): 2.29 us of counted period, about 437 kHz.
        let hz = d.scl_hz();
        assert!((400_000..450_000).contains(&hz), "{hz}");
    });
}

#[test]
fn standard_mode_and_firmware_counts() {
    // Baytrail: the table's counts, no clock, SDA hold 6.
    let byt = Config::for_pci(PciId::new(0x8086, 0x0f41)).unwrap();
    let model = DesignWareModel::new(ModelConfig::default()).with(EEPROM, eeprom());
    let (sim, mut dw) = world_with(model, &byt.with_bus_freq(100_000));
    bring_up(&sim, &mut dw);
    let t = sim.trace();
    let w = |reg: usize| writes(&t, reg)[0].1 as u32;
    assert_eq!(
        (w(IC_SS_SCL_HCNT.offset), w(IC_SS_SCL_LCNT.offset)),
        (0x200, 0x200)
    );
    assert_eq!(
        (w(IC_FS_SCL_HCNT.offset), w(IC_FS_SCL_LCNT.offset)),
        (0x55, 0x99)
    );
    assert_eq!(w(IC_SDA_HOLD.offset), 0x0001_0006);
    assert_eq!(w(IC_CON.offset), 0x63);
    // A platform controller without clock keeps what firmware left.
    let model = DesignWareModel::new(ModelConfig::default());
    let (sim, mut dw) = world_with(model, &Config::new(None, 400_000));
    bring_up(&sim, &mut dw);
    let t = sim.trace();
    let w = |reg: usize| writes(&t, reg)[0].1 as u32;
    assert_eq!(
        (w(IC_FS_SCL_HCNT.offset), w(IC_FS_SCL_LCNT.offset)),
        (0x3c, 0x82)
    );
    // ...and the SDA hold register's own value, RX hold forced.
    assert_eq!(w(IC_SDA_HOLD.offset), 0x0001_0001);
}

#[test]
fn acpi_parameters_override_computed_counts() {
    let p = AcpiParams {
        fmcn: Some(AcpiCounts {
            hcnt: 0x70,
            lcnt: 0xd0,
            sda_hold: 0x1c,
        }),
        ..AcpiParams::default()
    };
    let c = cfg().with_acpi(&p);
    let model = DesignWareModel::new(ModelConfig::default());
    let (sim, mut dw) = world_with(model, &c);
    bring_up(&sim, &mut dw);
    let t = sim.trace();
    let w = |reg: usize| writes(&t, reg)[0].1 as u32;
    assert_eq!(
        (w(IC_FS_SCL_HCNT.offset), w(IC_FS_SCL_LCNT.offset)),
        (0x70, 0xd0)
    );
    assert_eq!(w(IC_SDA_HOLD.offset), 0x0001_001c);
}

#[test]
fn high_speed_falls_back_when_not_synthesised() {
    let m = ModelConfig {
        max_speed_mode: 2,
        ..ModelConfig::default()
    };
    let (sim, mut dw) = world_with(DesignWareModel::new(m), &cfg().with_bus_freq(3_400_000));
    assert!(dw.info().timings.hs_fallback);
    assert_eq!(dw.info().timings.bus_freq_hz, 400_000);
    bring_up(&sim, &mut dw);
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l == "i2c-designware: High Speed not supported!")
    );
    let t = sim.trace();
    assert_eq!(writes(&t, IC_CON.offset)[0].1, 0x65);
    // On a high-speed part: HS counts and the HS speed bits.
    let (sim, mut dw) = world_with(
        DesignWareModel::new(ModelConfig::default()),
        &cfg().with_bus_freq(3_400_000),
    );
    bring_up(&sim, &mut dw);
    let t = sim.trace();
    assert_eq!(writes(&t, IC_CON.offset)[0].1, 0x67);
    assert_eq!(
        writes(&t, IC_HS_SCL_HCNT.offset)[0].1 as u32,
        scl_hcnt(133_000, 60, 171, 0)
    );
}

#[test]
fn bad_speed_and_component_types_are_refused() {
    let sim = Sim::new(DesignWareModel::new(ModelConfig::default()), BusAddr(0));
    assert_eq!(
        Controller::new(sim.mmio(), cfg().with_bus_freq(250_000)).err(),
        Some(Error::Invalid(Invalid::BusSpeed(250_000)))
    );
    for (ty, want) in [
        (0x4001_5744, Unsupported::ByteSwapped),
        (0x0000_0140, Unsupported::WordAccess),
        (0x1234_5678, Unsupported::ComponentType(0x1234_5678)),
    ] {
        let m = ModelConfig {
            comp_type: ty,
            ..ModelConfig::default()
        };
        let sim = Sim::new(DesignWareModel::new(m), BusAddr(0));
        assert_eq!(
            Controller::new(sim.mmio(), cfg()).err(),
            Some(Error::Unsupported(want))
        );
    }
}

#[test]
fn vanished_controller_is_gone() {
    let mut m = DesignWareModel::new(ModelConfig::default());
    m.vanish();
    let sim = Sim::new(m, BusAddr(0));
    assert_eq!(
        Controller::new(sim.mmio(), cfg()).err(),
        Some(Error::ControllerGone)
    );
    // Attached, then gone: init reports it.
    let (sim, mut dw) = world(ModelConfig::default());
    sim.with_device(|d, _| d.vanish());
    assert_eq!(sim.run(dw.init(&sim)), Err(Error::ControllerGone));
}

#[test]
fn firmware_left_the_bus_held_handoff_aborts() {
    // Firmware enabled the controller and left the master holding the bus
    // with an empty FIFO: init must abort before it can disable.
    let (sim, mut dw) = world(ModelConfig::default());
    sim.with_device(|d, mem| {
        use pure_sim::regfile::DwordRegs;
        d.write_dword(mem, 0x04, 0x50);
        d.write_dword(mem, 0x6c, 1);
        d.write_dword(mem, 0x10, 0x00);
    });
    sim.advance(ms(1));
    sim.with_device(|d, _| assert!(d.is_master_active()));
    sim.clear_trace();
    bring_up(&sim, &mut dw);
    let t = sim.trace();
    // ENABLE|ABORT written, then disabled.
    let abort = find_write(&t, IC_ENABLE.offset, |v| v == 3).expect("abort");
    let off = find_write(&t, IC_ENABLE.offset, |v| v == 0).expect("disable");
    assert!(abort < off);
    sim.with_device(|d, _| {
        assert!(!d.is_enabled() && !d.is_master_active());
        assert_eq!(d.stats().ignored_writes, 0);
    });
}

#[test]
fn board_rows_from_config_space() {
    let c = ConfigBytes::new().with_id(PciId::new(0x8086, 0x9d61));
    let cfg = Config::for_pci_config(&c).unwrap();
    assert_eq!(cfg.board.chip, Chip::Lpss(Lpss::Spt));
    assert_eq!(cfg.clk_khz, Some(120_000));
    assert_eq!(cfg.sda_hold_time, 28);
    let navi = Config::for_pci(PciId::new(0x1002, 0x7314)).unwrap();
    assert!(navi.flags().contains(Flags::POLLING));
    assert_eq!(navi.bus_freq_hz, 100_000);
    assert!(
        Config::for_pci_config(&ConfigBytes::new().with_id(PciId::new(0x1b36, 0x0001))).is_none()
    );
    // Navi parts attach but refuse transfers (amd_i2c_dw_xfer_quirk).
    let model = DesignWareModel::new(ModelConfig::default());
    let (sim, mut dw) = world_with(model, &navi);
    assert!(!dw.functionality().contains(Func::PROTOCOL_MANGLING));
    bring_up(&sim, &mut dw);
    let r = sim.run(pure_i2c::I2c::transfer(
        &mut dw,
        &sim,
        &mut [pure_i2c::Msg::write(EEPROM, &[0])],
    ));
    assert_eq!(r, Err(Error::Unsupported(Unsupported::AmdNaviTransfer)));
}

#[test]
fn polling_flag_keeps_the_hardware_mask_zero() {
    let mut c = cfg();
    c.board.flags |= Flags::POLLING;
    let (sim, mut dw) = world_with(
        DesignWareModel::new(ModelConfig::default()).with(EEPROM, eeprom()),
        &c,
    );
    bring_up(&sim, &mut dw);
    let mut b = [0u8; 4];
    sim.run(pure_i2c::Client::new(EEPROM).write_read(&mut dw, &sim, &[0], &mut b))
        .unwrap();
    assert_eq!(b, [0x5a, 0x5b, 0x58, 0x59]);
    let t = sim.trace();
    assert!(writes(&t, IC_INTR_MASK.offset).iter().all(|(_, v)| *v == 0));
    let _ = Fault::Hang;
}
