//! `probe`'s audits over the driver: the fence and sync auditors over
//! `i2c_dw_probe`'s init and transfers, and a surprise-removal sweep that
//! takes the controller away after every access of probe, init,
//! transfers and every recovery path.
//!
//! The controller does no DMA here (the LPSS iDMA is the caller's), so
//! the fence and sync audits hold trivially; they stay as the regression
//! for a DMA path.

mod common;

use core::time::Duration;

use common::*;
use i2c::{BusError, Client, ErrorKind};
use i2c_designware::Error;
use i2c_designware::regs::DW_IC;
use i2c_designware_model::{DesignWareModel, Fault, ModelConfig};
use probe::fault::{Faulty, Removal};

/// Every bound the run can wait on is far below this; a run that outlives
/// it is a hang.
const HANG: Duration = Duration::from_secs(60);

#[test]
fn init_and_transfers_pass_the_fence_and_sync_audits() {
    let (sim, mut dw) = world(small_fifo());
    bring_up(&sim, &mut dw);
    let mut b = [0u8; 40];
    sim.run(Client::new(EEPROM).write_read(&mut dw, &sim, &[0], &mut b))
        .unwrap();
    let mut m = [i2c::Msg::write(EEPROM, &[0x10, 1, 2, 3])];
    sim.run(i2c::I2c::transfer(&mut dw, &sim, &mut m)).unwrap();
    sim.run(dw.disable(&sim)).unwrap();
    let t = sim.records();
    assert_eq!(probe::audit::fences(&t, DW_IC).collect::<Vec<_>>(), []);
    assert_eq!(probe::audit::sync(&t, DW_IC).collect::<Vec<_>>(), []);
}

/// Probe, init, and transfers through every recovery path with the
/// controller gone after `k` register accesses: a read, a long read
/// through small FIFOs (`service` refilling), SDA stuck with the
/// controller's bus clear (`ABRT_SDA_STUCK_AT_LOW`, recovered), SDA stuck
/// for good (`BusStuck`), the caller's `recover`, a hung target (the
/// adapter timeout, the abort-and-disable kill path), `recover` again, and
/// a final read and `disable`. Each step's expected outcome on a present
/// device is checked; anything else (a different error, data that is not
/// the EEPROM's) comes back as that error's kind, or `Io` for bad data.
/// Returns the outcome, the accesses made and the reads lost.
fn removed_after(k: u64) -> (Result<(), ErrorKind>, u64, u64) {
    let model = DesignWareModel::new(ModelConfig {
        bus_clear: true,
        ..small_fifo()
    })
    .with(EEPROM, eeprom());
    let sim = DwSim::new(model, sim::DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let kind = |e: Error| e.bus_kind();
    let expect = |r: Result<(), ErrorKind>, want: ErrorKind| match r {
        Err(e) if e == want => Ok(()),
        Err(e) => Err(e),
        Ok(()) => Err(ErrorKind::Io),
    };
    let r = sim.run_within(HANG, async {
        let mut dw = i2c_designware::Controller::new(&regs, fast_cfg()).map_err(kind)?;
        dw.init(&sim).await.map_err(kind)?;
        macro_rules! read {
            ($n:expr) => {{
                let mut b = [0u8; $n];
                match Client::new(EEPROM)
                    .write_read(&mut dw, &sim, &[0], &mut b)
                    .await
                {
                    Err(e) => Err(kind(e)),
                    Ok(_) if b.iter().enumerate().all(|(i, v)| *v == (i as u8) ^ 0x5a) => Ok(()),
                    Ok(_) => Err(ErrorKind::Io),
                }
            }};
        }
        read!(4)?;
        read!(40)?;
        sim.with_device(|d, _| d.inject(Fault::SdaStuck { recoverable: true }));
        expect(read!(4), ErrorKind::Io)?;
        read!(4)?;
        sim.with_device(|d, _| d.inject(Fault::SdaStuck { recoverable: false }));
        expect(read!(4), ErrorKind::Busy)?;
        sim.with_device(|d, _| d.release_sda());
        dw.recover(&sim).await.map_err(kind)?;
        sim.with_device(|d, _| d.inject(Fault::Hang));
        expect(read!(4), ErrorKind::Timeout)?;
        sim.with_device(|d, _| d.release_scl());
        dw.recover(&sim).await.map_err(kind)?;
        read!(4)?;
        dw.disable(&sim).await.map_err(kind)?;
        Ok(())
    });
    let r = r.unwrap_or_else(|| {
        panic!("designware: run with the controller gone after {k} accesses hung")
    });
    (r, removal.accesses(), removal.lost_reads())
}

/// Surprise removal at every register access of probe, init, transfers,
/// the bus clear, the kill path and recovery: `Gone`, or `Ok` having lost
/// no read (never data from an absent controller, a timeout, a hang or a
/// panic).
#[test]
fn surprise_removal_at_every_access_is_gone() {
    let (r, clean, lost) = removed_after(u64::MAX);
    assert_eq!(r, Ok(()));
    assert_eq!(lost, 0);
    assert!(clean > 100, "{clean} accesses");
    eprintln!("designware: clean run makes {clean} register accesses");
    for k in 0..=clean {
        let (r, _, lost) = removed_after(k);
        match r {
            Err(ErrorKind::Gone) => {}
            Ok(()) => assert_eq!(
                lost, 0,
                "designware: gone after {k} of {clean}, {lost} reads of all ones, and Ok"
            ),
            Err(e) => panic!("designware: gone after {k} of {clean}: {e:?}"),
        }
    }
}
