//! Configuration readback across both banks and multi-command SPEEDY writes.
use core::pin::pin;
use gpio::Bias;
use hw::exec::step;
use i2c_acpm::{Config as BusConfig, Controller as Adapter};
use i2c_acpm_model::Speedy;
use i2c_model::{PauseAfter, SimI2c};
use s2mpg14::{
    Chip::{self, S2mpg14 as Main, S2mpg15 as Sub},
    Controller, Error, Fault, Invalid, Mode, Rail,
    bank::{GPIO, PM, RTC},
    calendar::{Oscillator, Reset},
    pins::Pin,
    supply::{Voltage, Warning},
};
use s2mpg14_model::{bank, bus, config};
use sim::{DMA_BASE, FlatRegs, Sim};

const PORT: BusConfig = BusConfig { channel: 0 };
const WARNING: Warning = Warning {
    soft: false,
    enabled: true,
    count: false,
    mask_dvs: true,
    level: 13,
    debounce: 3,
};

fn setup(chip: Chip) -> (Sim<FlatRegs>, SimI2c, Controller) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(chip));
    let mut p = Controller::new(config(chip));
    h.run(p.start(&mut b, &h)).unwrap();
    (h, b, p)
}

#[test]
fn firmware_command_failures() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    for (chip, start, len) in [(Main, 0x97, 11), (Sub, 0xa6, 10)] {
        let mut fw = Speedy::default().with(0, bus(chip));
        let mut p = Controller::new(config(chip));
        let mut a = Adapter::new(&mut fw, PORT).unwrap();
        h.run(p.start(&mut a, &h)).unwrap();
        let table = &[0x48, 0x31, 0x26, 0x57, 0x88, 3, 5, 7, 9, 11, 13][..len];
        for n in 0..4 {
            let i = fw.commands.len();
            fw.failure = Some((i + n, 1));
            let end = start + len;
            bank(fw.buses.get_mut(&0).unwrap(), PM).reg[start..end].fill(0);
            let mut a = Adapter::new(&mut fw, PORT).unwrap();
            assert!(matches!(
                h.run(p.power_controls(&mut a, &h, table)),
                Err(Error::Device(Fault::Bus(_)))
            ));
            assert_eq!(fw.commands.len(), i + n + 1);
            let written = (8 * n).min(len);
            let got = &bank(fw.buses.get_mut(&0).unwrap(), PM).reg[start..end];
            assert_eq!(&got[..written], &table[..written]);
            assert!(got[written..].iter().all(|v| *v == 0));
            let mut a = Adapter::new(&mut fw, PORT).unwrap();
            h.run(p.power_controls(&mut a, &h, table)).unwrap();
            assert_eq!(
                &bank(fw.buses.get_mut(&0).unwrap(), PM).reg[start..end],
                table
            );
            let cmds = &fw.commands[i + n + 1..];
            assert_eq!(cmds.len(), 4);
            for (j, cmd) in cmds.iter().enumerate() {
                assert_eq!(cmd[0] as u8, start as u8 + 8 * (j as u8 & 1));
                assert_eq!(cmd[1] as u8, if j < 2 { 4 } else { 3 });
            }
        }
    }
}

#[test]
fn ignored_table_bytes() {
    for (chip, mux, ocp, n, m) in [(Main, 0x97, 0xad, 11, 5), (Sub, 0xa6, 0xb9, 10, 8)] {
        let (h, mut b, mut p) = setup(chip);
        for (reg, len) in [(mux, n), (ocp, m)] {
            for i in 0..len {
                let at = reg + i as u8;
                let hw = bank(&mut b.bus, PM);
                hw.reg[usize::from(at)] = 0;
                hw.ignore = Some(at);
                let table = &[0x35; 11][..len];
                let result = if reg == mux {
                    h.run(p.power_controls(&mut b, &h, table))
                } else {
                    h.run(p.protection(&mut b, &h, table))
                };
                assert_eq!(result, Err(Fault::Readback(at).into()));
            }
        }
    }
}

#[test]
fn comparator_fields_and_interruption() {
    for (chip, buck, base, clk, shift) in [
        (Main, 2, 0xbb, 0xc1, 4),
        (Main, 3, 0xbc, 0xc1, 2),
        (Main, 7, 0xbd, 0xc1, 0),
        (Sub, 2, 0xc7, 0xc9, 2),
    ] {
        for soft in [false, true] {
            let reg = base
                + if soft {
                    if chip == Main { 3 } else { 1 }
                } else {
                    0
                };
            let clk = clk + u8::from(soft && chip == Main);
            let shift = if soft && chip == Sub { 0 } else { shift };
            let w = Warning { soft, ..WARNING };
            let rail = Rail::Buck(buck);
            let (h, mut b, mut p) = setup(chip);
            for at in [clk, reg] {
                let page = bank(&mut b.bus, PM);
                page.reg[usize::from(clk)] = 0x55;
                page.ignore = Some(at);
                assert_eq!(
                    h.run(p.warning(&mut b, &h, rail, w)),
                    Err(Fault::Readback(at).into())
                );
                assert_eq!(bank(&mut b.bus, PM).reg[usize::from(reg)], 0);
            }
            for n in 1..=4 {
                let page = bank(&mut b.bus, PM);
                page.reg[usize::from(clk)] = 0x55;
                page.reg[usize::from(reg)] = 0;
                let mut pause = PauseAfter::new(b, n);
                assert!(step(pin!(p.warning(&mut pause, &h, rail, w))).is_pending());
                b = pause.into_inner();
                h.run(p.warning(&mut b, &h, rail, w)).unwrap();
                assert_eq!(h.run(p.warning_config(&mut b, &h, rail, soft)), Ok(w));
                let page = bank(&mut b.bus, PM);
                assert_eq!(page.reg[usize::from(clk)], 0x55 | (3 << shift));
                assert_eq!(page.reg[usize::from(reg)], 0xad);
            }
            let at = b.transfers;
            for invalid in [Warning { level: 32, ..w }, Warning { debounce: 4, ..w }] {
                assert_eq!(
                    h.run(p.warning(&mut b, &h, rail, invalid)),
                    Err(Invalid::Setting.into())
                );
            }
            assert_eq!(b.transfers, at);
        }
    }
}

#[test]
fn direct_rail_and_pin_latches() {
    let cfg = Pin {
        bias: Bias::Up,
        strong: true,
        output: Some(false),
        remote: 0,
    };
    for (chip, offset) in [(Main, 5), (Sub, 8)] {
        let (h, mut b, mut p) = setup(chip);
        let rail = Rail::Buck(1);
        let desc = chip.descriptor(rail).unwrap();
        bank(&mut b.bus, PM).ignore = Some(desc.control);
        assert_eq!(
            h.run(p.set_mode(&mut b, &h, rail, Mode::Normal)),
            Err(Fault::Readback(desc.control).into())
        );
        bank(&mut b.bus, PM).ignore = Some(desc.selector);
        let uv = desc.range.list(1).unwrap();
        let request = Voltage {
            min_uv: uv,
            max_uv: uv,
            rate: None,
        };
        assert_eq!(
            h.run(p.set_voltage(&mut b, &h, rail, request)),
            Err(Fault::Readback(desc.selector).into())
        );
        bank(&mut b.bus, GPIO).ignore = Some(offset);
        assert_eq!(
            h.run(p.pin(&mut b, &h, 0, cfg)),
            Err(Fault::Readback(offset).into())
        );
        h.run(p.pin(&mut b, &h, 0, cfg)).unwrap();
        bank(&mut b.bus, GPIO).ignore = Some(offset);
        assert_eq!(
            h.run(p.set(&mut b, &h, 0, true)),
            Err(Fault::Readback(offset).into())
        );
        assert_eq!(h.run(p.get(&mut b, &h, 0)), Ok(false));
    }
}

#[test]
fn timers_and_low_battery_fail_closed() {
    let (h, mut b, mut p) = setup(Main);
    let timers = Reset {
        smpl: Some(1),
        wtsr: Some(6),
        cold: Some(0),
        check_jig: false,
    };
    let osc = Oscillator {
        cap: 1,
        bias_up: true,
        xin: 4,
        xout: 1,
    };
    for r in [2, 3] {
        bank(&mut b.bus, RTC).ignore = Some(r);
        assert_eq!(
            h.run(p.reset_timers(&mut b, &h, timers)),
            Err(Fault::Readback(r).into())
        );
    }
    for r in [4, 0x1b] {
        bank(&mut b.bus, RTC).ignore = Some(r);
        assert_eq!(
            h.run(p.oscillator(&mut b, &h, osc)),
            Err(Fault::Readback(r).into())
        );
    }
    bank(&mut b.bus, PM).ignore = Some(0x16);
    assert_eq!(
        h.run(p.low_battery(&mut b, &h, 1, 1, 1)),
        Err(Fault::Readback(0x16).into())
    );
    let (h, mut b, mut p) = setup(Sub);
    bank(&mut b.bus, PM).ignore = Some(11);
    assert_eq!(
        h.run(p.secondary_watchdog(&mut b, &h, true)),
        Err(Fault::Readback(11).into())
    );
}
