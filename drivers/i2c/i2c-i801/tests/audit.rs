//! `probe`'s audits over the driver: the fence and sync auditors over
//! `i801_probe` and a run of transactions, and a surprise-removal sweep
//! that takes the function (register block and configuration space
//! together) away after every access of that run.
//!
//! The i801 has no DMA, so the fence and sync audits hold trivially; they
//! stay as the regression for a future block-buffer DMA path.

mod common;

use core::time::Duration;

use common::*;
use i2c::{BusError, Client, ErrorKind, SmbusError};
use i2c_i801::regs::I801;
use i2c_i801::{Error, Features};
use i2c_i801_model::{Fault, SimPci};
use probe::fault::{Faulty, FaultyConfig, Removal};
use sim::{DMA_BASE, Sim};

/// Every bound the run can wait on is far below this; a run that outlives
/// it is a hang.
const HANG: Duration = Duration::from_secs(60);

#[test]
fn bring_up_and_transactions_pass_the_fence_and_sync_audits() {
    let (sim, mut smbus) = world();
    bring_up(&sim, &mut smbus);
    smbus.enable_host_notify();
    assert_eq!(
        sim.run(spd0().read_byte_data(&mut smbus, &sim, 3)).unwrap(),
        3
    );
    let mut out = [0u8; 32];
    sim.run(spd0().read_i2c_block_data(&mut smbus, &sim, 0x10, &mut out))
        .unwrap();
    let echo = Client::new(ECHO).with_pec(true);
    sim.run(echo.write_byte_data(&mut smbus, &sim, 1, 0x55))
        .unwrap();
    let t = sim.records();
    assert_eq!(probe::audit::fences(&t, I801).collect::<Vec<_>>(), []);
    assert_eq!(probe::audit::sync(&t, I801).collect::<Vec<_>>(), []);
}

/// `i801_probe` and a run of transactions with the function gone after
/// `k` accesses (register block and configuration space counted
/// together): attach, `init_pci`, Host Notify, byte/word reads, a PEC
/// write and read, an I2C block read (through the block buffer, or byte by
/// byte with `no_buffer`), a hung transaction that ends in the kill
/// sequence, Host Notify off, and a read after it. Returns the outcome
/// (`Io` for a value that differs from the EEPROM's, i.e. garbage from an
/// absent controller), the accesses made and the reads lost.
fn removed_after(no_buffer: bool, at: u64) -> (Result<(), ErrorKind>, u64, u64) {
    let sim = Sim::new(q35_model(), DMA_BASE);
    let removal = Removal::after(at);
    let regs = Faulty::new(sim.mmio(), &removal);
    let pci = FaultyConfig::new(SimPci(sim.clone()), &removal);
    let cfg = if no_buffer {
        config().with_disabled(Features::BLOCK_BUFFER)
    } else {
        config()
    };
    let kind = |e: SmbusError<Error>| e.bus_kind();
    let want = |got: usize, want: usize| {
        if got == want {
            Ok(())
        } else {
            Err(ErrorKind::Io)
        }
    };
    let r = sim.run_within(HANG, async {
        let mut smbus = i2c_i801::Controller::new(&regs, pci, cfg).map_err(|e| e.bus_kind())?;
        smbus.init_pci(&sim).map_err(|e| e.bus_kind())?;
        smbus.enable_host_notify();
        let byte = spd0().read_byte_data(&mut smbus, &sim, 3).await;
        want(byte.map_err(kind)?.into(), 3)?;
        let word = spd0().read_word_data(&mut smbus, &sim, 4).await;
        want(word.map_err(kind)?.into(), 0x0504)?;
        let echo = Client::new(ECHO).with_pec(true);
        echo.write_byte_data(&mut smbus, &sim, 1, 0x55)
            .await
            .map_err(kind)?;
        echo.read_byte_data(&mut smbus, &sim, 7)
            .await
            .map_err(kind)?;
        let mut out = [0u8; 32];
        let len = spd0()
            .read_i2c_block_data(&mut smbus, &sim, 0x10, &mut out)
            .await;
        want(len.map_err(kind)?, 32)?;
        for (i, b) in out.iter().enumerate() {
            want((*b).into(), 0x10 + i)?;
        }
        sim.with_device(|d, _| d.inject(Fault::Hang));
        match spd0().read_byte_data(&mut smbus, &sim, 0).await {
            Err(e) if e.bus_kind() == ErrorKind::Timeout => {}
            Err(e) => return Err(e.bus_kind()),
            Ok(_) => return Err(ErrorKind::Io),
        }
        sim.with_device(|d, _| d.clear_faults());
        smbus.disable_host_notify();
        let byte = spd0().read_byte_data(&mut smbus, &sim, 9).await;
        want(byte.map_err(kind)?.into(), 9)?;
        Ok(())
    });
    let r =
        r.unwrap_or_else(|| panic!("i801: run with the function gone after {at} accesses hung"));
    (r, removal.accesses(), removal.lost_reads())
}

fn sweep(no_buffer: bool) {
    let (r, clean, lost) = removed_after(no_buffer, u64::MAX);
    assert_eq!(r, Ok(()));
    assert_eq!(lost, 0);
    assert!(clean > 50, "{clean} accesses");
    eprintln!("i801 (no_buffer {no_buffer}): clean run makes {clean} accesses");
    for k in 0..=clean {
        let (r, _, lost) = removed_after(no_buffer, k);
        match r {
            Err(ErrorKind::Gone) => {}
            Ok(()) => assert_eq!(
                lost, 0,
                "i801: gone after {k} of {clean}, {lost} reads of all ones, and Ok"
            ),
            Err(e) => panic!("i801 (no_buffer {no_buffer}): gone after {k} of {clean}: {e:?}"),
        }
    }
}

/// Surprise removal at every access of probe, transactions, the kill
/// sequence and the recovery after it, through the block buffer: `Gone`,
/// or `Ok` having lost no read (never a value read from an absent
/// controller, a timeout, a hang or a panic).
#[test]
fn surprise_removal_at_every_access_is_gone() {
    sweep(false);
}

/// The same, byte by byte (`disable_features=0x2`).
#[test]
fn surprise_removal_at_every_access_byte_by_byte_is_gone() {
    sweep(true);
}
