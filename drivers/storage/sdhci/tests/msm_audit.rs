//! Fences, cache maintenance and surprise removal through a complete
//! externally clocked power-up, training, ADMA transfer and shutdown.

#[path = "common/msm.rs"]
mod common;

use common::*;
use core::mem::size_of_val;
use core::time::Duration;
use hw::{
    BusAddr, DmaBuffer, NopHal,
    dma::HostDma,
    testing::{PresetMmio, assert_send},
};
use probe::{
    audit,
    fault::{Faulty, Removal},
};
use sdhci::{
    Controller, Error, Segment,
    card::{
        Card, CardKind,
        erase::{self, Method, Progress},
        io, mmc,
        pm::Mode,
        sd,
    },
    msm::regs as r,
    regs as hc,
};
use sdhci_model::{CardConfig, MsmModel};
use sim::DMA_BASE;

#[test]
fn msm_uhs_and_hs400_dma_are_fenced_and_synced() {
    for sd in [true, false] {
        let card = if sd {
            CardConfig::uhs(1024)
        } else {
            CardConfig::hs400(64, false)
        };
        let (sim, mut c) = world(card_model(card), if sd { socket() } else { emmc() });
        let mut scratch = sim.alloc(512, 512);
        let card = if sd {
            sim.run(sd::attach(&mut c, &sim, &mut scratch))
        } else {
            sim.run(mmc::attach(&mut c, &sim, &mut scratch))
        }
        .unwrap();
        round_trip(&sim, &mut c, &card);
        sim.run(c.remove_host(&sim)).unwrap();
        let t = sim.records();
        assert_eq!(audit::fences(&t, hc::SDHCI).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, hc::SDHCI).collect::<Vec<_>>(), []);
    }
}

fn removed(sd: bool, k: u64) -> u64 {
    let card = if sd {
        CardConfig::uhs(1024)
    } else {
        CardConfig::hs400(32, false)
    };
    let sim = S::new(MsmModel::new(card_model(card)), DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let result = sim
        .run_within(Duration::from_secs(12), async {
            let cfg = if sd { socket() } else { emmc() };
            let mut c = Controller::new_msm(
                &regs,
                Some(sim.alloc(512, 512)),
                MsmModel::provider(&sim),
                cfg,
            )?;
            c.set_card_status(true, false);
            c.add_host(&sim).await?;
            let mut scratch = sim.alloc(512, 512);
            let mut card = if sd {
                sd::attach(&mut c, &sim, &mut scratch).await?
            } else {
                mmc::attach(&mut c, &sim, &mut scratch).await?
            };
            c.gate_bus(&sim).await?;
            c.resume_bus(&sim).await?;
            c.request_retune();
            c.retune_if_needed(&sim, &mut card, &mut scratch).await?;
            c.set_rate(
                &sim,
                &mut card,
                &mut scratch,
                50_000_000,
                sdhci::msm::LowSpeed::Ddr52,
            )
            .await?;
            let seg = [Segment::new(scratch.bus_addr(), 512)];
            io::read(&mut c, &sim, &card, 0, 1, &seg).await?;
            let method = if sd {
                Method::Erase
            } else {
                Method::SecureTrim
            };
            erase::execute(&mut c, &sim, &card, method, 3, 2, &mut Progress::default()).await?;
            let mode = if sd { Mode::Cycle } else { Mode::Sleep };
            c.suspend_card(&sim, &mut card, &mut scratch, mode).await?;
            c.resume_card(&sim, &mut card, &mut scratch).await?;
            c.suspend_card(&sim, &mut card, &mut scratch, Mode::Shutdown)
                .await?;
            c.remove_host(&sim).await
        })
        .unwrap_or_else(|| panic!("hung after access {k}"));
    match result {
        Ok(()) => assert_eq!(removal.lost_reads(), 0, "missed removal after {k}"),
        Err(Error::Gone) if k != u64::MAX => {}
        Err(e) => panic!("SDCC failed after {k} accesses with {e:?}"),
    }
    removal.accesses()
}

fn sweep(sd: bool) {
    let total = removed(sd, u64::MAX);
    eprintln!("SDCC, SD={sd}, {total} accesses");
    assert!(total > 500);
    for k in 0..=total {
        removed(sd, k);
    }
}

#[test]
fn surprise_removal_msm_sdr104() {
    sweep(true);
}

#[test]
fn surprise_removal_msm_hs400() {
    sweep(false);
}

#[test]
fn msm_control_futures_are_send_and_bounded() {
    let preset = [
        (r::MCI_VERSION.offset, 0x1000_006e),
        (hc::HOST_VERSION.offset & !3, u32::from(hc::SPEC_300) << 16),
        (hc::CAPABILITIES.offset, 0x1128_0000),
    ];
    let table = HostDma::new(vec![0u8; 4096], BusAddr(0x1000));
    let mut c = Controller::new_msm(PresetMmio(&preset), Some(table), |_| Ok(0), emmc()).unwrap();
    let mut scratch = HostDma::new(vec![0u8; 512], BusAddr(0x2000));
    let h = NopHal::new();
    let retry = c.retry_power(&h);
    assert_send(&retry);
    let retry_size = size_of_val(&retry);
    drop(retry);
    assert!(retry_size < 2048);
    eprintln!("SDCC retry_power {retry_size}");
    let add = c.add_host(&h);
    assert_send(&add);
    let add_size = size_of_val(&add);
    drop(add);
    let sd = sd::attach(&mut c, &h, &mut scratch);
    assert_send(&sd);
    let sd_size = size_of_val(&sd);
    drop(sd);
    let mmc = mmc::attach(&mut c, &h, &mut scratch);
    assert_send(&mmc);
    let mmc_size = size_of_val(&mmc);
    drop(mmc);
    let mut progress = Progress::default();
    let mut card = Card::blank(CardKind::Mmc, 0);
    let sleep = c.suspend_card(&h, &mut card, &mut scratch, Mode::Sleep);
    assert_send(&sleep);
    let suspend_size = size_of_val(&sleep);
    drop(sleep);
    let awake = c.resume_card(&h, &mut card, &mut scratch);
    assert_send(&awake);
    let resume_size = size_of_val(&awake);
    drop(awake);
    eprintln!("SDCC card PM {suspend_size}, {resume_size}");
    assert!(suspend_size.max(resume_size) < 4096);
    let rate = c.set_rate(
        &h,
        &mut card,
        &mut scratch,
        50_000_000,
        sdhci::msm::LowSpeed::Ddr52,
    );
    assert_send(&rate);
    let rate_size = size_of_val(&rate);
    drop(rate);
    let retune = c.retune_if_needed(&h, &mut card, &mut scratch);
    assert_send(&retune);
    let retune_size = size_of_val(&retune);
    drop(retune);
    eprintln!("SDCC set_rate {rate_size}, retune {retune_size}");
    assert!(rate_size.max(retune_size) < 4096);
    let erase = erase::execute(&mut c, &h, &card, Method::Trim, 0, 1, &mut progress);
    assert_send(&erase);
    let erase_size = size_of_val(&erase);
    drop(erase);
    assert!(erase_size < 4096);
    eprintln!("SDCC erase future {erase_size}");
    eprintln!(
        "SDCC future sizes add_host {add_size}, sd::attach {sd_size}, mmc::attach {mmc_size}"
    );
    assert!(add_size.max(sd_size).max(mmc_size) < 16 * 1024);
}
