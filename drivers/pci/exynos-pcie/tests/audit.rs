//! Register-boundary and shared removal sweeps.
mod common;
use common::{S, dual, endpoint, idle, world_with};
use exynos_pcie::{
    Config, Controller, Error, Flags, LinkPower, Program, Result, Suspend,
    regs::{atu, cfg, dbi, elbi, ia, pcs, pma, soc, sysreg, udbg},
    wire::{ATU_BASE, ATU_SIZE},
};
use exynos_pcie_model::{
    CONFIG, DBI, ELBI, IA, ModelConfig, PCS, PMA, SOC, SYSREG, UDBG, resources, windows,
};
use hw::{Mmio, time::ms};
use pci::wire::pcie::LinkSpeed;
use probe::{Faulty, Record, Removal, audit};

fn settings() -> Config<'static> {
    Config {
        flags: Flags::COHERENT,
        program: Some(Program {
            words: &[2, 4],
            timer: 15,
            elbi: 0x2000,
            pma: 0x4000,
            local: 0x6000,
        }),
        ..dual()
    }
}
async fn exercise(s: &S, m: &impl Mmio) -> Result<()> {
    let mut h = Controller::new(windows(m), settings())?;
    let mut op = resources(s);
    let result = async {
        h.start(s, &mut op).await?;
        h.status()?;
        h.history(0)?;
        h.eye(s, 1, 30, 120, &mut [0; 2]).await?;
        h.change_link(s, LinkSpeed::Gt5, 2).await?;
        h.set_link_power(LinkPower::L12)?;
        let lease = h.allocate_msi(1, 4)?;
        h.mask_msi(&lease, 0)?;
        let irq = h.irq_handle();
        assert!(h.on_capture(s, irq.capture_bank(1)?, &[&lease])?.is_some());
        assert!(h.on_capture(s, irq.capture()?, &[&lease])?.is_some());
        h.suspend(s, &mut op, Suspend::Retain).await?;
        h.resume(s, &mut op).await?;
        h.release_msi(lease)?;
        h.stop(s, &mut op).await
    }
    .await;
    if result == Err(Error::Gone) {
        h.release_removed(s, &mut op).await?;
    }
    result
}
#[test]
fn all_register_windows_have_known_fence_and_sync_semantics() {
    let (s, _) = world_with(&settings(), ModelConfig::default());
    s.with_device(|m, _| m.attach(endpoint()));
    s.run(exercise(&s, &s.mmio())).unwrap();
    let records = s.records();
    let atu = DBI + ATU_BASE;
    for (start, end, map) in [
        (ELBI, SOC, elbi::ELBI),
        (SOC, UDBG, soc::SOC),
        (UDBG, PMA, udbg::UDBG),
        (PMA, SYSREG, pma::PMA),
        (SYSREG, PCS, sysreg::SYSREG),
        (PCS, CONFIG, pcs::PCS),
        (CONFIG, IA, cfg::CFG),
        (IA, DBI, ia::IA),
        (DBI, atu, dbi::DBI),
        (atu, atu + 16 * ATU_SIZE, atu::ATU),
    ] {
        let mut found = false;
        let local: Vec<_> = records
            .iter()
            .filter_map(|s| {
                let mut r = s.record;
                if let Record::Mmio(io) = &mut r {
                    if !(start..end).contains(&io.offset) {
                        return None;
                    }
                    io.offset -= start;
                    if start == atu {
                        io.offset %= ATU_SIZE;
                    }
                    assert!(
                        hw::regmap::lookup(map, io.offset).is_some(),
                        "{start:x} {io:?}"
                    );
                    found = true;
                }
                Some(r)
            })
            .collect();
        assert!(found);
        assert!(audit::fences(&local, map).next().is_none());
        assert!(audit::sync(&local, map).next().is_none());
    }
    idle(&s);
}
#[test]
fn surprise_removal_at_every_access() {
    let run = |k| {
        let (s, _) = world_with(&settings(), ModelConfig::default());
        s.with_device(|m, _| m.attach(endpoint()));
        let remove = Removal::after(k);
        let m = Faulty::new(s.mmio(), &remove);
        let result = s.run_within(ms(20), exercise(&s, &m)).expect("bounded");
        if remove.lost_reads() > 0 {
            assert_eq!(result, Err(Error::Gone), "k={k}");
        } else {
            result.unwrap();
        }
        s.with_device(|m, _| assert_eq!(m.votes(), 0));
        remove.accesses()
    };
    let n = run(u64::MAX);
    println!("root port {n} MMIO accesses");
    assert!(n > 400);
    for k in 0..=n {
        run(k);
    }
}
