//! Register-boundary and removal sweeps.
mod common;
use common::*;
use hw::{Mmio, time::ms};
use probe::{Faulty, Record, Removal, audit};
use qcom_pcie::{
    Controller, Error, LinkSpeed, LinkState, Result,
    regs::{atu, dbi, elbi, parf, phy},
};
use qcom_pcie_model::{
    ATU, ECAM, ELBI, MANAGER, ModelConfig, PARF, PHY as PHY_BASE, resources, windows,
};

async fn exercise(s: &S, m: &impl Mmio) -> Result<()> {
    let mut host = Controller::new(windows(m), short())?;
    let mut op = resources(s);
    let result = async {
        host.start(s, &mut op).await?;
        host.irq_handle().take()?;
        host.set_link_power(LinkState(u8::MAX))?;
        host.block_l1(s, 1).await?;
        host.unblock_l1(1)?;
        host.set_speed(s, &mut op, LinkSpeed::Gt5).await?;
        host.hand_over(s, &mut op, true).await?;
        host.take_back(s, &mut op).await?;
        host.stop(s, &mut op).await
    }
    .await;
    if result.is_err() {
        host.release_removed(s, &mut op).await?;
    }
    result
}
#[test]
fn all_register_windows_have_known_fence_and_sync_semantics() {
    let (s, _) = world(&short(), ModelConfig::default());
    bounded(&s, exercise(&s, &s.mmio())).unwrap();
    let records = s.records();
    for (start, end, map, stride) in [
        (PARF, PHY_BASE, parf::PARF, usize::MAX),
        (PHY_BASE, MANAGER, phy::PHY, usize::MAX),
        (ELBI, ATU, elbi::ELBI, usize::MAX),
        (ATU, ECAM, atu::ATU, atu::STRIDE),
        (ECAM, ECAM + 4096, dbi::DBI, usize::MAX),
    ] {
        let mut found = 0;
        let local: Vec<_> = records
            .iter()
            .filter_map(|x| {
                let mut r = x.record;
                if let Record::Mmio(io) = &mut r {
                    if !(start..end).contains(&io.offset) {
                        return None;
                    }
                    io.offset = (io.offset - start) % stride;
                    // The board sequence and capability walks use offsets
                    // that no map names.
                    let known = hw::regmap::lookup(map, io.offset).is_some();
                    assert!(known || start == PHY_BASE || start == ECAM, "{io:?}");
                    if !known {
                        return None;
                    }
                    found += 1;
                }
                Some(r)
            })
            .collect();
        assert!(found > 0);
        assert!(audit::fences(&local, map).next().is_none());
        assert!(audit::sync(&local, map).next().is_none());
    }
    s.with_device(|m, _| assert!(m.idle()));
    clean(&s);
}
#[test]
fn surprise_removal_at_every_access() {
    let run = |k| {
        let (s, _) = world(&short(), ModelConfig::default());
        let gone = Removal::after(k);
        let m = Faulty::new(s.mmio(), &gone);
        let result = s
            .run_within(ms(500), exercise(&s, &m))
            .expect("operation hung with the port gone");
        if gone.lost_reads() > 0 {
            assert_eq!(result, Err(Error::Gone), "k={k}");
        } else {
            result.unwrap();
        }
        s.with_device(|m, _| assert!(m.idle(), "k={k}"));
        gone.accesses()
    };
    let n = run(u64::MAX);
    println!("root port {n} MMIO accesses");
    assert!(n > 400);
    for k in 0..=n {
        run(k);
    }
}
