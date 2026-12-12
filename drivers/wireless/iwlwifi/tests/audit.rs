//! `probe` audits over the driver's bring-up and data path, and a surprise
//! removal at every register access of bring-up.
//!
//! * Fences and syncs: each generation is brought up, an echo command
//!   answered, a TX queue allocated, a frame sent and echoed back and
//!   reclaimed, the ICT table enabled (MSI), the device stopped;
//!   `probe::audit::fences` and `probe::audit::sync` must find nothing
//!   against [`iwlwifi::regs::IWL`].
//! * Removal: BAR0 wrapped in `probe::Faulty` with `Removal::after(k)` for
//!   every `k` up to the access count of a clean attach + `start_hw` +
//!   `start_fw` + echo command; every run must end `Gone` (or `Ok` having
//!   lost no reads), within bounded virtual time, without a panic.

mod common;

use core::time::Duration;

use common::*;
use hw::{DmaBuffer, Kind, Segment};
use iwlwifi::UcodeType;
use iwlwifi::ctrl::{Config, Controller};
use iwlwifi::irq::{Ict, IntMode};
use iwlwifi::regs::IWL;
use iwlwifi::wire::cmd::{CmdId, op};
use iwlwifi_model::{IwlModel, ModelConfig, pci_config};
use probe::fault::{Faulty, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, Sim};

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(IWL).span(t, from.saturating_sub(6), to));
}

fn scenario(m: ModelConfig, int_mode: IntMode) -> Vec<Stamped> {
    let fw = firmware_of(&m);
    let m = model(m, &fw);
    let cfg = Config {
        int_mode,
        ..config_for(&m)
    };
    let mut w = world_with(m, cfg, fw);
    w.bring_up();
    if int_mode == IntMode::Msi {
        let mut ict = Ict::new(w.sim.alloc(4096, 4096)).unwrap();
        ict.reset();
        w.ctrl.enable_ict(&w.sim, ict.bus_addr());
    }
    let mut resp = [0u8; 32];
    w.sim
        .run(w.ctrl.send_cmd(
            &w.sim,
            CmdId::legacy(op::ECHO_CMD),
            &[9; 32],
            &mut resp,
            nothing_else,
        ))
        .expect("echo");
    let (mut q, first) = if w.ctrl.info().boot.host_loads() {
        let (q, ssn) = txq_gen1(&mut w, 4, 1, 0);
        (q, u32::from(ssn))
    } else {
        let mut q = txq(&w, 64);
        let cmd_ver = if w.ctrl.info().rx == iwlwifi::family::RxFormat::Mq {
            0
        } else {
            3
        };
        w.sim
            .run(
                w.ctrl
                    .alloc_txq(&w.sim, &mut q, 1, 0, cmd_ver, nothing_else),
            )
            .expect("queue");
        (q, 0)
    };
    let mut frame = w.sim.alloc(256, 64);
    frame.write_bytes(0, &[0x77; 256]);
    frame.sync_for_device(0, 256);
    // A TX command whose `len` says 256, station 1, no cipher.
    let mut tx_cmd = [0x42u8; 60];
    tx_cmd[..2].copy_from_slice(&256u16.to_le_bytes());
    tx_cmd[16] = 1;
    tx_cmd[17] = 0;
    q.transmit(&w.sim, &tx_cmd, 256, &[Segment::new(frame.bus_addr(), 256)])
        .expect("transmit");
    let mut ssn = 0;
    w.ctrl
        .poll(&w.sim, |ib| {
            let p = payload(&ib);
            if header(&ib).opcode == op::TX_CMD {
                ssn = u16::from_le_bytes([p[44], p[45]]) & 0xfff;
            }
        })
        .unwrap();
    assert_eq!(q.reclaim(&w.sim, ssn), Some((first, 1)));
    w.sim.run(w.ctrl.stop_device(&w.sim)).expect("stop");
    w.sim.records()
}

fn audit_clean(m: &ModelConfig, mode: IntMode) {
    let t = scenario(m.clone(), mode);
    let unfenced: Vec<_> = audit::fences(&t, IWL).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "iwlwifi ({:?}): register writes not ordered after DMA writes",
        m.generation
    );
    let unsynced: Vec<_> = audit::sync(&t, IWL).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(&t, u, from, to);
    }
    assert_eq!(
        unsynced,
        [],
        "iwlwifi ({:?}): DMA accesses without cache maintenance",
        m.generation
    );
}

#[test]
fn bring_up_commands_and_data_path_are_fenced_and_synced() {
    audit_clean(&ModelConfig::ax200(), IntMode::MsiX);
    audit_clean(&ModelConfig::ax210(), IntMode::MsiX);
    audit_clean(&ModelConfig::bz(), IntMode::MsiX);
    audit_clean(&ModelConfig::ax210(), IntMode::Msi);
    audit_clean(&ModelConfig::ac7260(), IntMode::Msi);
    audit_clean(&ModelConfig::ac8260(), IntMode::Msi);
    audit_clean(&ModelConfig::ac9260(), IntMode::MsiX);
    audit_clean(&ModelConfig::ac9260(), IntMode::Msi);
}

/// Every bound a bring-up can wait on is far below this; a run that
/// outlives it is a hang.
const HANG: Duration = Duration::from_secs(600);

fn removed_after(m: &ModelConfig, k: u64) -> (Result<(), iwlwifi::Error>, u64, u64) {
    let fw = firmware_of(m);
    let m = model(m.clone(), &fw);
    let cfg = config_for(&m);
    let pci = pci_config(&m);
    let sim = Sim::new(IwlModel::new(m), DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let mut dram = sim.alloc(256 * 1024, 4096);
    let bc = sim.alloc(32 * 640, 1024);
    let r = sim.run_within(HANG, async {
        let (cmdq, rxq, boot) = parts(&sim, &cfg);
        let mut ctrl = Controller::new(&regs, cmdq, rxq, boot, cfg)?;
        ctrl.init_pci(&pci);
        if ctrl.info().boot.host_loads() {
            ctrl.set_byte_count_tables(bc.bus_addr())?;
        }
        ctrl.start_hw(&sim).await?;
        let file = ctrl.parse_firmware(&fw.file)?;
        ctrl.start_fw(&sim, &file, UcodeType::Regular, &mut dram, |_| {})
            .await?;
        let mut resp = [0u8; 8];
        ctrl.send_cmd(
            &sim,
            CmdId::legacy(op::ECHO_CMD),
            &[1; 8],
            &mut resp,
            |_| {},
        )
        .await?;
        Ok(())
    });
    let r = r.unwrap_or_else(|| {
        panic!("iwlwifi: bring-up with the device gone after {k} accesses hung")
    });
    (r, removal.accesses(), removal.lost_reads())
}

fn sweep(m: &ModelConfig) {
    let (r, clean, lost) = removed_after(m, u64::MAX);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    assert!(clean > 100, "bring-up made {clean} accesses");
    for k in 0..clean {
        let (r, _, lost) = removed_after(m, k);
        match r {
            Err(e) => assert_eq!(
                e.kind(),
                Kind::Gone,
                "iwlwifi ({:?}): gone after {k} of {clean} accesses: {e:?}",
                m.generation
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "iwlwifi ({:?}): gone after {k} of {clean} accesses, {lost} reads of all ones, and Ok",
                m.generation
            ),
        }
    }
}

#[test]
fn surprise_removal_during_bring_up_is_gone_ax210() {
    sweep(&ModelConfig::ax210());
}

#[test]
fn surprise_removal_during_bring_up_is_gone_ax200() {
    sweep(&ModelConfig::ax200());
}

#[test]
fn surprise_removal_during_bring_up_is_gone_bz() {
    sweep(&ModelConfig::bz());
}

#[test]
fn surprise_removal_during_bring_up_is_gone_ac7260() {
    sweep(&ModelConfig::ac7260());
}

#[test]
fn surprise_removal_during_bring_up_is_gone_ac8260() {
    sweep(&ModelConfig::ac8260());
}

#[test]
fn surprise_removal_during_bring_up_is_gone_ac9260() {
    sweep(&ModelConfig::ac9260());
}
