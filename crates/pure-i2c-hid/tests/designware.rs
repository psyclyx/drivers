//! The same client over a real controller: bring-up and input reports
//! through `pure-i2c-designware` driving the DesignWare controller model,
//! whose `TargetBus` hosts the I2C-HID model. Nothing in the client
//! changes; only the adapter value does.

use core::time::Duration;

use pure_i2c::{Addr, Client};
use pure_i2c_designware::{Config as DwConfig, Controller};
use pure_i2c_designware_model::{DesignWareModel, ModelConfig as DwModelConfig};
use pure_i2c_hid::wire::ReportSizes;
use pure_i2c_hid::{Config, I2cHid, Input, PowerState, ReportType, ResetAck};
use pure_i2c_hid_model::{I2cHidModel, MOUSE_RDESC, ModelConfig, regs};
use pure_sim::{BusAddr, Sim, SimMmio};

const ADDR: Addr = Addr::new(0x2c);

type S = Sim<DesignWareModel>;
type Dw = Controller<SimMmio<DesignWareModel>>;

fn world() -> (S, Dw, I2cHid) {
    let model = DesignWareModel::new(DwModelConfig::default())
        .with(ADDR, I2cHidModel::new(ModelConfig::default()));
    let sim = Sim::new(model, BusAddr(0x1000_0000));
    let mut dw = Controller::new(sim.mmio(), DwConfig::new(Some(133_000), 400_000))
        .expect("designware attaches");
    sim.run(dw.init(&sim)).expect("designware init");
    let dev = I2cHid::new(Client::new(ADDR), Config::new(regs::HID_DESC)).unwrap();
    (sim, dw, dev)
}

/// The HID device's interrupt line, beside the controller.
fn attn(sim: &S) -> impl FnMut(&mut Dw) -> bool + Copy + '_ {
    move |_: &mut Dw| sim.with_device(|m, _| m.bus().irq_asserted(ADDR))
}

fn hid(sim: &S) -> impl FnOnce(&mut dyn FnMut(&mut I2cHidModel)) + '_ {
    move |f| {
        sim.with_device(|m, _| f(m.bus_mut().target_mut::<I2cHidModel>(ADDR).unwrap()));
    }
}

#[test]
fn bring_up_and_reports_over_designware() {
    let (sim, mut dw, mut dev) = world();
    let desc = sim.run(dev.probe(&mut dw, &sim)).expect("probe");
    assert_eq!(desc, ModelConfig::default().desc);
    let mut rdesc = [0u8; 256];
    let n = sim
        .run(dev.parse(&mut dw, &sim, attn(&sim), &mut rdesc))
        .expect("parse");
    assert_eq!(&rdesc[..n], MOUSE_RDESC);
    assert!(ReportSizes::scan(&rdesc[..n]).is_ok());
    sim.run(dev.start(&mut dw, &sim)).expect("start");

    for r in [[1u8, 1, 0x10, 0xf0], [1, 0, 1, 2], [1, 4, 0x7f, 0x81]] {
        hid(&sim)(&mut |m| m.queue_input(&r));
        let mut buf = [0u8; 64];
        let i = sim
            .run(dev.poll_input(
                &mut dw,
                &sim,
                attn(&sim),
                &mut buf,
                Duration::from_millis(20),
            ))
            .expect("input");
        assert_eq!(
            i,
            Input::Report {
                len: 4,
                clamped: false
            }
        );
        assert_eq!(i.report(&buf), Some(&r[..]));
    }

    // A feature report with an escaped id, both ways.
    let mut scratch = [0u8; 32];
    sim.run(dev.set_report(
        &mut dw,
        &sim,
        ReportType::Feature,
        0x20,
        &[5, 6, 7, 8],
        &mut scratch,
    ))
    .expect("set report");
    let mut buf = [0u8; 16];
    let n = sim
        .run(dev.get_report(&mut dw, &sim, ReportType::Feature, 0x20, &mut buf))
        .expect("get report");
    assert_eq!(&buf[..n], &[0x20, 5, 6, 7, 8]);

    sim.run(dev.set_power(&mut dw, &sim, PowerState::Sleep))
        .expect("sleep");
    let mut st = None;
    hid(&sim)(&mut |m| st = Some((m.power(), m.stats())));
    let (power, stats) = st.unwrap();
    assert_eq!(power, PowerState::Sleep);
    assert_eq!((stats.resets_done, stats.protocol_errors), (1, 0));
}

#[test]
fn reset_and_vanish_over_designware() {
    let (sim, mut dw, mut dev) = world();
    sim.run(dev.probe(&mut dw, &sim)).expect("probe");
    assert_eq!(
        sim.run(dev.reset(&mut dw, &sim, attn(&sim))),
        Ok(ResetAck::Acked)
    );
    hid(&sim)(&mut |m| m.vanish());
    let mut buf = [0u8; 64];
    assert_eq!(
        sim.run(dev.read_input(&mut dw, &sim, &mut buf)),
        Err(pure_i2c_hid::Error::ControllerGone)
    );
}
