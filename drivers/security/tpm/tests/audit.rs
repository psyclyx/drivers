//! `probe`'s audits over the driver: the fence and sync auditors over
//! bring-up and a command round trip on both register interfaces, and a
//! surprise-removal sweep that takes the TPM away after every access of
//! attach, bring-up and the first command.

mod common;

use core::time::Duration;

use common::*;
use hw::Mmio;
use hw::error::Kind;
use probe::fault::{Faulty, GoneAfter};
use sim::{DMA_BASE, Sim};
use tpm::crb::{Crb, CrbLayout, CrbRegion, StartMethod};
use tpm::ctrl::{Controller, Interface, Startup};
use tpm::tis::Tis;
use tpm::wire::cmd::pt;
use tpm::wire::resp::Banks;
use tpm::{Result, regs};
use tpm_model::{InterfaceKind, ModelConfig, TpmModel};

/// Every bound in `fast()` is well under this.
const LIMIT: Duration = Duration::from_secs(5);

/// What bring-up returns: the startup report, the banks and one property.
type Up = (Startup, Banks, Option<u32>);

/// `tpm_chip_bootstrap` and a first command over an attached controller.
fn bootstrap<X: Interface>(sim: &S, ctrl: &mut Controller<X>) -> Result<Up> {
    let mut b = buf();
    sim.run_within(LIMIT, ctrl.init(sim)).expect("hung")?;
    sim.run_within(LIMIT, ctrl.start(sim)).expect("hung")?;
    sim.run_within(LIMIT, ctrl.identify(sim, &mut b))
        .expect("hung")?;
    let st = sim
        .run_within(LIMIT, ctrl.auto_startup(sim, &mut b))
        .expect("hung")?;
    let banks = sim
        .run_within(LIMIT, ctrl.get_pcr_allocation(sim, &mut b))
        .expect("hung")?;
    let v = sim
        .run_within(LIMIT, ctrl.get_tpm_pt(sim, &mut b, pt::MANUFACTURER))
        .expect("hung")?;
    Ok((st, banks, v))
}

/// Attach (`tpm_tis_core_init` checks the chip is there) and bootstrap.
fn up_tis<R: Mmio>(sim: &S, regs: R) -> Result<Up> {
    let mut ctrl = Controller::new(Tis::new(regs), fast())?;
    bootstrap(sim, &mut ctrl)
}

/// `crb_map_io`, attach and bootstrap.
fn up_crb<R: Mmio>(sim: &S, regs: R) -> Result<Up> {
    let (pa, len) = sim.with_device(|m, _| (m.crb().config().region_pa, m.region_len()));
    let start = StartMethod::CommandBuffer;
    let layout = sim
        .run_within(
            LIMIT,
            CrbLayout::identify(sim, &fast(), &regs, CrbRegion::canonical(pa, len), start),
        )
        .expect("hung")?;
    let mut ctrl = Controller::new(Crb::new(regs, layout, start, false), fast())?;
    bootstrap(sim, &mut ctrl)
}

fn sim_for(cfg: ModelConfig) -> S {
    Sim::new(TpmModel::new(cfg), DMA_BASE)
}

#[test]
fn bring_up_and_a_command_pass_the_fence_and_sync_audits() {
    for (cfg, map) in [
        (ModelConfig::tis(), regs::TIS),
        // The CRB maps are relative to the head and the tail; an empty
        // map checks every write as a doorbell.
        (ModelConfig::crb(), &[][..]),
    ] {
        let crb = cfg.interface == InterfaceKind::Crb;
        let sim = sim_for(cfg);
        let r = if crb {
            up_crb(&sim, sim.mmio())
        } else {
            up_tis(&sim, sim.mmio())
        };
        r.unwrap();
        let t = sim.records();
        let unfenced: Vec<_> = probe::audit::fences(&t, map).collect();
        for f in &unfenced {
            println!("{f}\n{}", probe::decode::with(map).span(&t, f.dma, f.write));
        }
        assert_eq!(unfenced, []);
        assert_eq!(probe::audit::sync(&t, map).collect::<Vec<_>>(), []);
    }
}

/// The CRB command buffer is register memory: `crb_send`'s `wmb()` sits
/// between the copy and `CTRL_START`, so the TPM never starts on a
/// half-written command (on a weakly ordered machine the device-memory
/// stores could otherwise pass the doorbell).
#[test]
fn crb_send_fences_the_command_before_start() {
    let sim = sim_for(ModelConfig::crb());
    up_crb(&sim, sim.mmio()).unwrap();
    let t = sim.records();
    let starts: Vec<usize> = t
        .iter()
        .enumerate()
        .filter(|(_, s)| {
            matches!(s.record, probe::Record::Mmio(io)
                if io.is_write() && io.offset == regs::crb::TAIL + regs::crb::CTRL_START.offset && io.value == 1)
        })
        .map(|(i, _)| i)
        .collect();
    assert_ne!(starts, []);
    for i in starts {
        assert!(
            matches!(t[i - 1].record, probe::Record::Fence(hw::Fence::DmaWrite)),
            "{:?}",
            t[i - 1]
        );
    }
}

/// For one interface: the clean result and access count.
fn clean(crb: bool) -> (Up, u64) {
    let cfg = if crb {
        ModelConfig::crb()
    } else {
        ModelConfig::tis()
    };
    let sim = sim_for(cfg);
    let m = Faulty::new(sim.mmio(), ());
    let r = if crb {
        up_crb(&sim, &m)
    } else {
        up_tis(&sim, &m)
    };
    (r.unwrap(), m.accesses())
}

/// Bring-up with the TPM gone after `k` accesses.
fn gone_after(crb: bool, k: u64) -> Result<Up> {
    let cfg = if crb {
        ModelConfig::crb()
    } else {
        ModelConfig::tis()
    };
    let sim = sim_for(cfg);
    let m = Faulty::new(sim.mmio(), GoneAfter { accesses: k });
    if crb {
        up_crb(&sim, &m)
    } else {
        up_tis(&sim, &m)
    }
}

fn check(crb: bool, k: u64, clean: &Up) {
    match gone_after(crb, k) {
        Ok(v) => assert_eq!(&v, clean, "crb={crb} k={k}: Ok with a different result"),
        Err(e) => assert_eq!(e.kind(), Kind::Gone, "crb={crb} k={k}: {e:?}"),
    }
}

/// The TPM leaves after `k` accesses, for every `k` of attach, bring-up
/// and the first command (a few hundred: exhaustive, both interfaces):
/// the driver says `Gone` (never a timeout, a cancel, a panic or a decoded
/// all-ones response) or, when only trailing writes were lost, returns
/// what the intact TPM returned.
#[test]
fn gone_after_every_access_of_bring_up_is_gone() {
    for crb in [false, true] {
        let (up, n) = clean(crb);
        assert!(n > 100, "{n}");
        for k in 0..=n {
            check(crb, k, &up);
        }
    }
}

/// The probe-time handshake alone (`tpm_tis_core_init`, `crb_map_io`):
/// what it learned is either what the intact TPM said or `Gone`, never a
/// register of all ones taken for an identity or a buffer address.
#[test]
fn gone_during_probe_never_reports_all_ones() {
    let sim = sim_for(ModelConfig::tis());
    let m = Faulty::new(sim.mmio(), ());
    let mut tis = Tis::new(&m);
    sim.run_within(LIMIT, tis.init(&sim, &fast()))
        .expect("hung")
        .unwrap();
    let (info, n) = (*tis.info(), m.accesses());
    for k in 0..=n {
        let sim = sim_for(ModelConfig::tis());
        let m = Faulty::new(sim.mmio(), GoneAfter { accesses: k });
        let mut tis = Tis::new(&m);
        match sim
            .run_within(LIMIT, tis.init(&sim, &fast()))
            .expect("hung")
        {
            Ok(()) => assert_eq!(*tis.info(), info, "k = {k}"),
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "k = {k}: {e:?}"),
        }
    }

    let identify = |sim: &S, regs: &Faulty<M, GoneAfter>, start: StartMethod| {
        let (pa, len) = sim.with_device(|m, _| (m.crb().config().region_pa, m.region_len()));
        sim.run_within(
            LIMIT,
            CrbLayout::identify(sim, &fast(), regs, CrbRegion::canonical(pa, len), start),
        )
        .expect("hung")
    };
    // With a head the locality waits see the bus go; without one (ACPI
    // start) only the buffer addresses do.
    for start in [StartMethod::CommandBuffer, StartMethod::AcpiStart] {
        let sim = sim_for(ModelConfig::crb());
        let m = Faulty::new(sim.mmio(), GoneAfter { accesses: u64::MAX });
        let layout = identify(&sim, &m, start).unwrap();
        let n = m.accesses();
        for k in 0..=n {
            let sim = sim_for(ModelConfig::crb());
            let m = Faulty::new(sim.mmio(), GoneAfter { accesses: k });
            match identify(&sim, &m, start) {
                Ok(l) => assert_eq!(l, layout, "{start:?} k = {k}"),
                Err(e) => assert_eq!(e.kind(), Kind::Gone, "{start:?} k = {k}: {e:?}"),
            }
        }
    }
}
