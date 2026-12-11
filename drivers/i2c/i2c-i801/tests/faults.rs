//! Fault injection: every error path of `i801_access`, the kill
//! sequence, the arbitration retries, a controller that leaves the bus.

mod common;

use common::*;
use i2c::{BusError, Client, ErrorKind, SmbusError};
use i2c_i801::regs::{SMBHSTCNT, SMBHSTSTS};
use i2c_i801::{Error, Features, Wait};
use i2c_i801_model::{Fault, I801Model};
use sim::{DMA_BASE, Sim};

fn bus_err<T: core::fmt::Debug>(r: Result<T, SmbusError<Error>>) -> Error {
    match r {
        Err(SmbusError::Bus(e)) => e,
        other => panic!("expected a bus error, got {other:?}"),
    }
}

#[test]
fn vanished_before_attach_is_controller_gone() {
    let mut m = q35_model();
    m.vanish();
    let sim = Sim::new(m, DMA_BASE);
    let pci = i2c_i801_model::SimPci(sim.clone());
    assert!(
        i2c_i801::Config::for_pci(hw::PciKey::read_from(&pci)).is_none(),
        "id reads all ones"
    );
    let cfg = i2c_i801::Config::for_pci(hw::PciKey::new(i2c_i801_model::ICH9_SMBUS)).unwrap();
    let r = i2c_i801::Controller::new(sim.mmio(), pci, cfg);
    assert_eq!(r.err(), Some(Error::Gone));
}

#[test]
fn vanished_after_bring_up_is_controller_gone() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    sim.with_device(|d, _| d.vanish());
    let e = bus_err(sim.run(spd0().read_byte_data(&mut smbus, &sim, 0)));
    assert_eq!(e, Error::Gone);
    assert_eq!(e.bus_kind(), ErrorKind::Gone);
}

#[test]
fn nak_is_no_response() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    let c = Client::new(i2c::Addr::new(0x33));
    let e = bus_err(sim.run(c.read_word_data(&mut smbus, &sim, 0)));
    assert_eq!(e, Error::Device(i2c_i801::Fault::NoResponse));
    // The next transaction is clean.
    assert_eq!(
        sim.run(spd0().read_byte_data(&mut smbus, &sim, 3)).unwrap(),
        3
    );
}

#[test]
fn hung_transaction_is_killed_and_the_bus_recovers() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    sim.with_device(|d, _| d.inject(Fault::Hang));
    let t0 = sim.now();
    let e = bus_err(sim.run(spd0().read_byte_data(&mut smbus, &sim, 0)));
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::Transaction,
            ..
        }
    ));
    let waited = sim.now() - t0;
    assert!(waited >= ms(200) && waited < ms(210), "{waited:?}");
    assert_eq!(sim.with_device(|d, _| d.stats().killed), 1);
    // KILL, then 0.
    let w = writes(&sim.trace(), SMBHSTCNT.offset);
    let k = w.iter().rposition(|x| x.1 == 0x02).unwrap();
    assert_eq!(w[k + 1].1, 0x00);
    sim.with_device(|d, _| d.clear_faults());
    assert_eq!(
        sim.run(spd0().read_byte_data(&mut smbus, &sim, 9)).unwrap(),
        9
    );
}

#[test]
fn hang_through_kill_still_returns_after_two_bounds() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    sim.with_device(|d, _| d.inject(Fault::HangThroughKill));
    let t0 = sim.now();
    let e = bus_err(sim.run(spd0().read_byte_data(&mut smbus, &sim, 0)));
    assert_eq!(e.bus_kind(), ErrorKind::Timeout);
    assert!(sim.now() - t0 < ms(420));
    // Both waits ran out, each reported as a labelled event.
    let ev = sim.events();
    assert!(
        ev.iter().any(|e| e.contains("Transaction timed out")),
        "{ev:?}"
    );
    assert!(ev.iter().any(|e| e.contains("Kill timed out")), "{ev:?}");
    if let Error::Timeout { timeout, .. } = e {
        assert!(timeout.last.is_some(), "the status the wait gave up on");
    }
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("failed terminating"))
    );
    // Still busy: the next attempt is refused without touching the bus.
    let e = bus_err(sim.run(spd0().read_byte_data(&mut smbus, &sim, 0)));
    assert_eq!(e, Error::Device(i2c_i801::Fault::Busy));
}

#[test]
fn byte_by_byte_hang_waits_for_byte_done() {
    let (sim, mut smbus) = world_no_buffer();
    bring_up(&sim, &mut smbus);
    sim.with_device(|d, _| d.inject(Fault::Hang));
    let mut out = [0u8; 32];
    let e = bus_err(sim.run(spd0().read_block_data(&mut smbus, &sim, 0, &mut out)));
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::ByteDone,
            ..
        }
    ));
}

#[test]
fn lost_arbitration_is_retried_like_the_core() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    sim.with_device(|d, _| d.inject(Fault::LoseArbitration(3)));
    assert_eq!(
        sim.run(spd0().read_byte_data(&mut smbus, &sim, 4)).unwrap(),
        4
    );
    assert_eq!(sim.with_device(|d, _| d.stats().started), 4);
    sim.with_device(|d, _| {
        d.clear_faults();
        d.inject(Fault::LoseArbitration(10));
    });
    let e = bus_err(sim.run(spd0().read_byte_data(&mut smbus, &sim, 4)));
    assert_eq!(e, Error::Device(i2c_i801::Fault::ArbitrationLost));
    assert!(e.bus_kind().is_retryable());
    assert_eq!(
        sim.with_device(|d, _| d.stats().started),
        4 + 4,
        "1 + retries"
    );
}

#[test]
fn busy_host_is_refused_before_anything_is_written() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    sim.with_device(|d, _| d.inject(Fault::BusyIdle));
    sim.clear_trace();
    let e = bus_err(sim.run(spd0().read_byte_data(&mut smbus, &sim, 0)));
    assert_eq!(e, Error::Device(i2c_i801::Fault::Busy));
    assert_eq!(sim.trace().len(), 1, "one status read");
}

#[test]
fn illegal_block_count_through_the_buffer() {
    for bad in [0u8, 33, 0xff] {
        let (sim, mut smbus) = world();
        bring_up(&sim, &mut smbus);
        sim.with_device(|d, _| d.inject(Fault::BlockCount(bad)));
        let mut out = [0u8; 32];
        let e = bus_err(sim.run(spd0().read_block_data(&mut smbus, &sim, 0, &mut out)));
        assert_eq!(e, Error::Device(i2c_i801::Fault::BadBlockLength(bad)));
        assert_eq!(e.bus_kind(), ErrorKind::Protocol);
        assert!(
            sim.logs()
                .iter()
                .any(|(_, l)| l.contains("illegal SMBus block read size"))
        );
        // The bus is usable afterwards.
        assert_eq!(
            sim.run(spd0().read_byte_data(&mut smbus, &sim, 1)).unwrap(),
            1
        );
    }
}

#[test]
fn illegal_block_count_byte_by_byte_is_drained() {
    for bad in [0u8, 40] {
        let (sim, mut smbus) = world_no_buffer();
        bring_up(&sim, &mut smbus);
        sim.with_device(|d, _| d.inject(Fault::BlockCount(bad)));
        let mut out = [0u8; 32];
        let e = bus_err(sim.run(spd0().read_block_data(&mut smbus, &sim, 0, &mut out)));
        assert_eq!(
            e,
            Error::Device(i2c_i801::Fault::BadBlockLength(bad)),
            "count {bad}"
        );
        // The recovery acknowledged bytes until the host let go, then INTR.
        assert!(
            writes(&sim.trace(), SMBHSTSTS.offset)
                .iter()
                .any(|w| w.1 == 0x02)
        );
        assert_eq!(sim.with_device(|d, _| d.status()) & 1, 0, "not busy");
        assert_eq!(
            sim.run(spd0().read_byte_data(&mut smbus, &sim, 2)).unwrap(),
            2
        );
    }
}

#[test]
fn corrupt_pec_is_reported_and_cleared() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    sim.with_device(|d, _| d.inject(Fault::CorruptPec));
    let c = Client::new(ECHO).with_pec(true);
    let e = bus_err(sim.run(c.read_byte_data(&mut smbus, &sim, 0)));
    assert_eq!(e, Error::Device(i2c_i801::Fault::Pec));
    assert_eq!(e.bus_kind(), ErrorKind::Pec);
    sim.with_device(|d, _| d.clear_faults());
    sim.run(c.read_byte_data(&mut smbus, &sim, 0)).unwrap();
}

#[test]
fn unsupported_features_are_refused_up_front() {
    let (sim, mut smbus) = world_with(
        I801Model::q35(),
        config().with_disabled(Features::I2C_BLOCK_READ),
    );
    bring_up(&sim, &mut smbus);
    sim.clear_trace();
    let mut out = [0u8; 4];
    let e = bus_err(sim.run(spd0().read_i2c_block_data(&mut smbus, &sim, 0, &mut out)));
    assert!(matches!(e, Error::Unsupported(_)));
    assert!(sim.trace().is_empty(), "nothing touched");
    // The emulated fallback reads words and bytes instead.
    let n = sim
        .run(spd0().read_i2c_block_data_or_emulated(&mut smbus, &sim, 0, &mut out))
        .unwrap();
    assert_eq!(n, 4);
}
