//! `probe`'s audits over the client, and a surprise-removal sweep.
//!
//! The client makes no register access of its own: every byte it moves
//! goes through the adapter. So the register block audited (and taken
//! away) is the one a real system has under it: a DesignWare controller
//! (`halos-i2c-designware` over its model, whose bus hosts the I2C-HID
//! model), as in `tests/designware.rs`.
//!
//! * Fences and syncs: controller attach and init, then the client's
//!   bring-up (descriptor fetch, `SET_POWER ON`, `RESET` and its
//!   acknowledgement, report descriptor, start) and an input report;
//!   `probe::audit::fences` and `probe::audit::sync` must find nothing
//!   against [`i2c_designware::regs::DW_IC`] (the transfer uses no DMA, so
//!   this pins that it stays so).
//! * Removal: the controller's register block wrapped in `probe::Faulty`
//!   with `Removal::after(k)`, for every `k` up to the clean run's access
//!   count. Every run ends in an error of kind `Gone` (the adapter's
//!   or the client's) or `Ok` having lost no read, under `Sim::run_within`
//!   (Linux's bounds), without a panic.

use core::time::Duration;

use hw::Kind;
use i2c::{Addr, Client};
use i2c_designware::regs::DW_IC;
use i2c_designware::{Config as DwConfig, Controller};
use i2c_designware_model::{DesignWareModel, ModelConfig as DwModelConfig};
use i2c_hid::{Config, I2cHid, Input};
use i2c_hid_model::{I2cHidModel, ModelConfig, regs};
use probe::fault::{Faulty, Removal};
use sim::{DMA_BASE, Sim};

const ADDR: Addr = Addr::new(0x2c);
const REPORT: [u8; 4] = [1, 1, 0x10, 0xf0];

type S = Sim<DesignWareModel>;

/// What bring-up returns: the input report read, or how it failed.
type Up = Result<(Input, [u8; 64]), Kind>;

fn model() -> S {
    let model = DesignWareModel::new(DwModelConfig::default())
        .with(ADDR, I2cHidModel::new(ModelConfig::default()));
    Sim::new(model, DMA_BASE)
}

/// The HID device's interrupt line, beside the controller.
fn attn<D>(sim: &S) -> impl FnMut(&mut D) -> bool + Copy + '_ {
    move |_: &mut D| sim.with_device(|m, _| m.bus().irq_asserted(ADDR))
}

fn queue_report(sim: &S) {
    sim.with_device(|m, _| {
        m.bus_mut()
            .target_mut::<I2cHidModel>(ADDR)
            .unwrap()
            .queue_input(&REPORT);
    });
}

/// Every bound bring-up can wait on (Linux's) is far below this; a run
/// that outlives it is a hang.
const HANG: Duration = Duration::from_secs(600);

/// Controller attach and init, the client's identify, parse and start,
/// and one input report, over `regs`: the error kind, or the report read.
fn up<M: hw::Mmio>(sim: &S, regs: M) -> Up {
    let r = sim.run_within(HANG, async {
        let mut dw =
            Controller::new(regs, DwConfig::new(Some(133_000), 400_000)).map_err(|e| e.kind())?;
        dw.init(sim).await.map_err(|e| e.kind())?;
        let mut dev = I2cHid::new(Client::new(ADDR), Config::new(regs::HID_DESC)).unwrap();
        let k = |e: i2c_hid::Error<i2c_designware::Error>| e.kind();
        dev.identify(&mut dw, sim).await.map_err(k)?;
        let mut rdesc = [0u8; 256];
        dev.parse(&mut dw, sim, attn(sim), &mut rdesc)
            .await
            .map_err(k)?;
        dev.start(&mut dw, sim).await.map_err(k)?;
        queue_report(sim);
        let mut buf = [0u8; 64];
        let i = dev.read_input(&mut dw, sim, &mut buf).await.map_err(k)?;
        Ok((i, buf))
    });
    r.expect("i2c-hid: bring-up hung")
}

#[test]
fn bring_up_and_input_pass_the_fence_and_sync_audits() {
    let sim = model();
    let (i, buf) = up(&sim, sim.mmio()).expect("bring-up");
    assert_eq!(i.report(&buf), Some(&REPORT[..]));
    let t = sim.records();
    assert_eq!(probe::audit::fences(&t, DW_IC).collect::<Vec<_>>(), []);
    assert_eq!(probe::audit::sync(&t, DW_IC).collect::<Vec<_>>(), []);
}

fn removed_after(k: u64) -> (Up, u64, u64) {
    let sim = model();
    let removal = Removal::after(k);
    let r = up(&sim, Faulty::new(sim.mmio(), &removal));
    (r, removal.accesses(), removal.lost_reads())
}

/// The controller leaves after `k` register accesses, for every `k` of
/// attach, init, the client's bring-up and an input report: `Gone`, or
/// `Ok` with the intact run's report when no read was lost.
#[test]
fn surprise_removal_during_bring_up_is_gone() {
    let (clean, n, lost) = removed_after(u64::MAX);
    let clean = clean.expect("clean bring-up");
    assert_eq!(lost, 0);
    assert!(n > 50, "bring-up made {n} accesses");
    eprintln!("i2c-hid over designware: clean bring-up makes {n} register accesses");
    for k in 0..=n {
        let (r, _, lost) = removed_after(k);
        match r {
            Err(e) => assert_eq!(e, Kind::Gone, "gone after {k} of {n} accesses"),
            Ok(v) => {
                assert_eq!(
                    lost, 0,
                    "gone after {k} of {n}: Ok on {lost} all-ones reads"
                );
                assert_eq!(v, clean, "gone after {k} of {n}: a different report");
            }
        }
    }
}

/// Regression: an adapter whose registers read all ones fails a transfer
/// with its own `Gone` (`ErrorKind::Gone`), which the client wrapped as
/// `Device(Fault::Bus(Gone))`, kind `Device`: a vanished controller looked
/// like a bus fault to retry. It is the client's `Gone` now, as a NAK of
/// the address already was.
#[test]
fn a_vanished_adapter_is_gone_not_a_bus_fault() {
    let dw_cfg = DwConfig::new(Some(133_000), 400_000);
    // How many accesses attach and init make.
    let sim = model();
    let counted = Removal::after(u64::MAX);
    let mut dw = Controller::new(Faulty::new(sim.mmio(), &counted), dw_cfg).unwrap();
    sim.run(dw.init(&sim)).expect("init");
    // The same again, with the controller gone right after init.
    let sim = model();
    let removal = Removal::after(counted.accesses());
    let mut dw = Controller::new(Faulty::new(sim.mmio(), &removal), dw_cfg).unwrap();
    sim.run(dw.init(&sim)).expect("init");
    assert!(removal.is_gone());
    let mut dev = I2cHid::new(Client::new(ADDR), Config::new(regs::HID_DESC)).unwrap();
    assert_eq!(
        sim.run(dev.identify(&mut dw, &sim)),
        Err(i2c_hid::Error::Gone)
    );
}
