//! Every injected fault maps to the right error and leaves the controller
//! usable: NAKs, arbitration loss (retried), SDA stuck low (with and
//! without the controller's bus clear), a hung target (adapter timeout and
//! re-init), clock stretching, a busy bus, a master stuck active after
//! STOP, and a controller that leaves the bus.

mod common;

use common::*;
use i2c::{Addr, BusError, Client, ErrorKind, I2c, Msg};
use i2c_designware::regs::{IC_ENABLE, IC_TX_ABRT_SOURCE};
use i2c_designware::{AbortSource, Cause, Error, Fault as DwFault, Wait};
use i2c_designware_model::{DesignWareModel, Fault, ModelConfig};
use i2c_model::Eeprom;

fn read4(sim: &DwSim, dw: &mut Dw) -> Result<[u8; 4], Error> {
    let mut b = [0u8; 4];
    sim.run(Client::new(EEPROM).write_read(dw, sim, &[0], &mut b))?;
    Ok(b)
}

const GOOD: [u8; 4] = [0x5a, 0x5b, 0x58, 0x59];

#[test]
fn absent_target_is_address_noack() {
    let (sim, mut dw) = world(ModelConfig::default());
    bring_up(&sim, &mut dw);
    let r = sim.run(dw.transfer(&sim, &mut [Msg::write(Addr::new(0x51), &[1])]));
    let e = r.unwrap_err();
    let Error::Device(DwFault::Abort(src)) = e else {
        panic!("{e:?}")
    };
    assert!(src.has(Cause::SevenBitAddrNoAck));
    assert_eq!(src.flush_count(), 1);
    assert_eq!(e.bus_kind(), ErrorKind::NoAck);
    // NOACK aborts are logged at debug level only (Linux: dev_dbg).
    assert!(
        sim.logs()
            .iter()
            .any(|(l, m)| *l == hw::Level::Debug && m.contains("not acknowledged"))
    );
    // IC_TX_ABRT_SOURCE was read before IC_CLR_TX_ABRT, and the next
    // transfer works.
    let t = sim.trace();
    assert!(t.iter().any(
        |a| matches!(a, sim::Access::Read { offset, .. } if *offset == IC_TX_ABRT_SOURCE.offset)
    ));
    assert_eq!(read4(&sim, &mut dw), Ok(GOOD));
}

#[test]
fn injected_nak_on_address_and_data() {
    let (sim, mut dw) = world(ModelConfig::default());
    bring_up(&sim, &mut dw);
    sim.with_device(|d, _| d.inject(Fault::NakAddress));
    assert_eq!(
        read4(&sim, &mut dw).unwrap_err().bus_kind(),
        ErrorKind::NoAck
    );
    sim.with_device(|d, _| d.inject(Fault::NakData { after: 2 }));
    let r = sim.run(dw.transfer(&sim, &mut [Msg::write(EEPROM, &[0x40, 1, 2, 3, 4])]));
    let e = r.unwrap_err();
    assert_eq!(
        e,
        Error::Device(DwFault::Abort(AbortSource(1 << 3 | 2 << 23)))
    );
    assert_eq!(e.bus_kind(), ErrorKind::DataNak);
    sim.with_device(|d, _| {
        // Offset and one data byte landed; the NAKed byte and the rest did not.
        let ee = d.bus().target::<Eeprom>(EEPROM).unwrap();
        assert_eq!(ee.data[0x40], 1);
        assert_eq!(ee.data[0x41], 0x41 ^ 0x5a);
    });
    assert_eq!(read4(&sim, &mut dw), Ok(GOOD));
}

#[test]
fn arbitration_loss_is_retried() {
    let (sim, mut dw) = world(ModelConfig::default());
    bring_up(&sim, &mut dw);
    sim.with_device(|d, _| d.inject(Fault::ArbitrationLost { times: 2 }));
    assert_eq!(read4(&sim, &mut dw), Ok(GOOD));
    sim.with_device(|d, _| assert_eq!(d.stats().aborts, 2));
    // Persistent: 1 + `retries` attempts, then -EAGAIN.
    sim.with_device(|d, _| d.inject(Fault::ArbitrationLost { times: 100 }));
    let e = read4(&sim, &mut dw).unwrap_err();
    assert_eq!(e.bus_kind(), ErrorKind::ArbitrationLost);
    assert!(e.bus_kind().is_retryable());
    sim.with_device(|d, _| {
        assert_eq!(d.stats().aborts, 2 + 4);
        d.clear_faults();
    });
    assert_eq!(read4(&sim, &mut dw), Ok(GOOD));
    assert!(
        sim.logs()
            .iter()
            .any(|(_, m)| m.contains("lost arbitration"))
    );
}

#[test]
fn sda_stuck_without_bus_clear_looks_like_arbitration_loss() {
    let (sim, mut dw) = world(ModelConfig::default());
    bring_up(&sim, &mut dw);
    sim.with_device(|d, _| d.inject(Fault::SdaStuck { recoverable: true }));
    let e = read4(&sim, &mut dw).unwrap_err();
    assert_eq!(e.bus_kind(), ErrorKind::ArbitrationLost);
    // GPIO recovery is the caller's; afterwards `recover` re-inits.
    sim.with_device(|d, _| d.release_sda());
    sim.run(dw.recover(&sim)).unwrap();
    assert_eq!(read4(&sim, &mut dw), Ok(GOOD));
}

#[test]
fn sda_stuck_with_bus_clear_recovers_in_the_controller() {
    let m = ModelConfig {
        bus_clear: true,
        ..ModelConfig::default()
    };
    let (sim, mut dw) = world(m);
    bring_up(&sim, &mut dw);
    assert!(
        dw.info()
            .master_cfg
            .is_set(i2c_designware::regs::Con::BUS_CLEAR_CTRL)
    );
    sim.with_device(|d, _| d.inject(Fault::SdaStuck { recoverable: true }));
    let e = read4(&sim, &mut dw).unwrap_err();
    let Error::Device(DwFault::Abort(src)) = e else {
        panic!("{e:?}")
    };
    assert!(src.has(Cause::SdaStuckAtLow));
    assert_eq!(e.bus_kind(), ErrorKind::Io);
    let t = sim.trace();
    assert!(find_write(&t, IC_ENABLE.offset, |v| v == 0b1001).is_some());
    sim.with_device(|d, _| assert_eq!(d.stats().bus_clears, 1));
    assert_eq!(read4(&sim, &mut dw), Ok(GOOD));
    // Not recoverable: BusStuck, the caller's GPIO recovery is next.
    sim.with_device(|d, _| d.inject(Fault::SdaStuck { recoverable: false }));
    assert_eq!(read4(&sim, &mut dw), Err(Error::from(DwFault::BusStuck)));
    assert_eq!(Error::from(DwFault::BusStuck).bus_kind(), ErrorKind::Busy);
    sim.with_device(|d, _| d.release_sda());
    sim.run(dw.recover(&sim)).unwrap();
    assert_eq!(read4(&sim, &mut dw), Ok(GOOD));
}

#[test]
fn hung_target_times_out_and_reinitialises() {
    let (sim, mut dw) = world_with(
        DesignWareModel::new(ModelConfig::default()).with(EEPROM, eeprom()),
        fast_cfg(),
    );
    bring_up(&sim, &mut dw);
    sim.with_device(|d, _| d.inject(Fault::Hang));
    let t0 = sim.now();
    let e = read4(&sim, &mut dw).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::Transfer,
            ..
        }
    ));
    assert_eq!(e.bus_kind(), ErrorKind::Timeout);
    assert!(sim.now().since(t0) >= fast().transfer.limit);
    assert!(sim.logs().iter().any(|(_, m)| m == "controller timed out"));
    // A target holding SCL keeps the master active without a hold flag,
    // so Linux's disable cannot complete either: it warns and carries on.
    assert!(
        sim.logs()
            .iter()
            .any(|(_, m)| m == "timeout in disabling adapter")
    );
    sim.with_device(|d, _| assert!(d.is_master_active()));
    // The caller's GPIO recovery (i2c_recover_bus) frees the bus; then
    // `recover` re-initialises.
    sim.with_device(|d, _| d.release_scl());
    sim.run(dw.recover(&sim)).unwrap();
    sim.with_device(|d, _| assert!(!d.is_enabled() && !d.is_master_active()));
    assert_eq!(read4(&sim, &mut dw), Ok(GOOD));
}

#[test]
fn clock_stretching_is_tolerated_until_the_adapter_timeout() {
    let (sim, mut dw) = world_with(
        DesignWareModel::new(ModelConfig::default()).with(EEPROM, eeprom()),
        fast_cfg(),
    );
    bring_up(&sim, &mut dw);
    sim.with_device(|d, _| d.inject(Fault::Stretch(us(500))));
    let t0 = sim.now();
    assert_eq!(read4(&sim, &mut dw), Ok(GOOD));
    assert!(
        sim.now().since(t0) >= ms(3),
        "stretched: {:?}",
        sim.now().since(t0)
    );
    sim.with_device(|d, _| {
        d.clear_faults();
        d.inject(Fault::Stretch(ms(10)));
    });
    let e = read4(&sim, &mut dw).unwrap_err();
    assert_eq!(e.bus_kind(), ErrorKind::Timeout);
    sim.with_device(|d, _| d.clear_faults());
    assert_eq!(read4(&sim, &mut dw), Ok(GOOD));
}

#[test]
fn busy_bus_times_out_before_touching_it() {
    let (sim, mut dw) = world(ModelConfig::default());
    bring_up(&sim, &mut dw);
    sim.with_device(|d, _| d.inject(Fault::BusBusy));
    let e = read4(&sim, &mut dw).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::BusIdle,
            ..
        }
    ));
    // No log of its own: the wait reports itself, with the IC_STATUS it saw.
    assert!(sim.events().iter().any(|e| e.contains("BusIdle timed out")));
    let Error::Timeout { timeout, .. } = e else {
        unreachable!()
    };
    assert!(timeout.last.is_some_and(|s| s & 1 != 0), "ACTIVITY set");
    sim.with_device(|d, _| {
        assert_eq!(d.stats().starts, 0, "nothing started on a busy bus");
        d.clear_faults();
    });
    sim.run(dw.recover(&sim)).unwrap();
    assert_eq!(read4(&sim, &mut dw), Ok(GOOD));
}

#[test]
fn master_active_after_stop_is_reinitialised() {
    let (sim, mut dw) = world(ModelConfig::default());
    bring_up(&sim, &mut dw);
    sim.with_device(|d, _| d.inject(Fault::StuckActive));
    // The data is good; the controller is recovered behind it.
    assert_eq!(read4(&sim, &mut dw), Ok(GOOD));
    assert!(
        sim.logs()
            .iter()
            .any(|(_, m)| m == "controller active after xfer, recovering")
    );
    sim.with_device(|d, _| {
        d.clear_faults();
        assert!(!d.is_enabled());
    });
    assert_eq!(read4(&sim, &mut dw), Ok(GOOD));
}

#[test]
fn vanish_mid_life_is_controller_gone() {
    let (sim, mut dw) = world(ModelConfig::default());
    bring_up(&sim, &mut dw);
    sim.with_device(|d, _| d.vanish());
    let e = read4(&sim, &mut dw).unwrap_err();
    assert_eq!(e, Error::Gone);
    assert_eq!(e.bus_kind(), ErrorKind::Gone);
    assert_eq!(sim.run(dw.disable(&sim)), Err(Error::Gone));
}

#[test]
fn vanish_during_a_transfer_is_controller_gone() {
    let (sim, mut dw) = world(small_fifo());
    bring_up(&sim, &mut dw);
    let mut out = [0u8; 64];
    let mut msgs = [Msg::write(EEPROM, &[0]), Msg::read(EEPROM, &mut out)];
    sim.run(dw.begin(&sim, &msgs)).unwrap();
    let _ = dw.service(&mut msgs);
    sim.advance(us(100));
    sim.with_device(|d, _| d.vanish());
    assert_eq!(dw.service(&mut msgs), i2c_designware::Progress::Gone);
    assert_eq!(sim.run(dw.end(&sim)), Err(Error::Gone));
}

#[test]
fn stop_and_restart_disable() {
    let (sim, mut dw) = world(ModelConfig::default());
    bring_up(&sim, &mut dw);
    sim.run(dw.disable(&sim)).unwrap();
    sim.with_device(|d, _| assert!(!d.is_enabled()));
    // A transfer after stop re-enables by itself (i2c_dw_xfer_init).
    assert_eq!(read4(&sim, &mut dw), Ok(GOOD));
}

/// Probe, init, and transfers through every recovery path over a register
/// block that leaves the bus after `gone_after` accesses: a read, a long
/// read through small FIFOs (`service` refilling), SDA stuck with the
/// controller's bus clear (`ABRT_SDA_STUCK_AT_LOW`, recovered), SDA stuck
/// for good (`BusStuck`), the caller's `recover`, a hung target (the
/// adapter timeout, the abort-and-disable kill path), `recover` again, and
/// a final read and `disable`. Each step's expected outcome on a present
/// device is checked; anything else (a different error, data that is not
/// the EEPROM's) comes back as that error's kind, or `Io` for bad data.
fn bring_up_over_faulty(gone_after: u64) -> (u64, Result<(), ErrorKind>) {
    use probe::fault::{Faulty, GoneAfter};
    let model = DesignWareModel::new(ModelConfig {
        bus_clear: true,
        ..small_fifo()
    })
    .with(EEPROM, eeprom());
    let sim = DwSim::new(model, sim::DMA_BASE);
    let regs = Faulty::new(
        sim.mmio(),
        GoneAfter {
            accesses: gone_after,
        },
    );
    let r = (|| -> Result<(), ErrorKind> {
        let k = |e: Error| e.bus_kind();
        let mut dw = i2c_designware::Controller::new(&regs, fast_cfg()).map_err(k)?;
        sim.run(dw.init(&sim)).map_err(k)?;
        let read = |dw: &mut i2c_designware::Controller<_>, n: usize| -> Result<(), ErrorKind> {
            let mut b = vec![0u8; n];
            sim.run(Client::new(EEPROM).write_read(dw, &sim, &[0], &mut b))
                .map_err(k)?;
            let good = b.iter().enumerate().all(|(i, v)| *v == (i as u8) ^ 0x5a);
            if good { Ok(()) } else { Err(ErrorKind::Io) }
        };
        let expect = |r: Result<(), ErrorKind>, want: ErrorKind| match r {
            Err(e) if e == want => Ok(()),
            Err(e) => Err(e),
            Ok(()) => Err(ErrorKind::Io),
        };
        read(&mut dw, 4)?;
        read(&mut dw, 40)?;
        sim.with_device(|d, _| d.inject(Fault::SdaStuck { recoverable: true }));
        expect(read(&mut dw, 4), ErrorKind::Io)?;
        read(&mut dw, 4)?;
        sim.with_device(|d, _| d.inject(Fault::SdaStuck { recoverable: false }));
        expect(read(&mut dw, 4), ErrorKind::Busy)?;
        sim.with_device(|d, _| d.release_sda());
        sim.run(dw.recover(&sim)).map_err(k)?;
        sim.with_device(|d, _| d.inject(Fault::Hang));
        expect(read(&mut dw, 4), ErrorKind::Timeout)?;
        sim.with_device(|d, _| d.release_scl());
        sim.run(dw.recover(&sim)).map_err(k)?;
        read(&mut dw, 4)?;
        sim.run(dw.disable(&sim)).map_err(k)?;
        Ok(())
    })();
    (regs.accesses(), r)
}

/// Surprise removal at every register access of probe, init, transfers,
/// the bus clear, the kill path and recovery: always `Gone` (never data
/// from an absent controller, a timeout or a panic).
#[test]
fn gone_after_every_access_is_reported_as_gone() {
    let (total, r) = bring_up_over_faulty(u64::MAX);
    assert_eq!(r, Ok(()));
    let wrong: Vec<_> = (0..total)
        .filter_map(|k| {
            let (_, r) = bring_up_over_faulty(k);
            (r != Err(ErrorKind::Gone)).then_some((k, r))
        })
        .collect();
    assert!(wrong.is_empty(), "{total} accesses, not Gone: {wrong:?}");
}
