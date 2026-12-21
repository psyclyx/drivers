//! SD and eMMC erase boundaries, timing and interruption behavior.
mod common;
use common::{emmc_ready, ms, sd_ready, with_card};
use probe::query;
use proptest::prelude::*;
use sdhci::{
    Error, Fault, Invalid, Unsupported, Wait,
    card::{
        Card, CardKind,
        erase::{self, Method, Plan, Progress},
        io::rw_shape,
    },
    regs,
    wire::{Direction, ExtCsd, csd::ccc},
};
use sdhci_model::{CardConfig, Fault as Injection, FaultRule};

fn memory(sectors: u64, unit: u32) -> Card {
    let mut card = Card::blank(CardKind::Mmc, 0);
    card.sectors = sectors;
    card.csd.cmdclass = ccc::ERASE;
    card.erase_size = unit;
    card.blockaddr = true;
    card.erase_group_def = true;
    card.ext_csd = Some(ExtCsd {
        rev: 8,
        sec_feature_support: 0x11,
        erase_group_def: 1,
        hc_erase_size: unit,
        hc_erase_timeout_ms: 300,
        trim_timeout_ms: 600,
        sec_trim_mult: 3,
        sec_erase_mult: 4,
        ..ExtCsd::default()
    });
    card.init_erase();
    card
}

#[test]
fn sdsc_transmits_inclusive_byte_addresses_and_waits_for_programming() {
    let cfg = CardConfig {
        write_busy: ms(3),
        prg_polls_after_write: 2,
        ..CardConfig::sdsc_v1(1024)
    };
    let (sim, mut host, card) = sd_ready(with_card(cfg));
    sim.with_device(|m, _| m.card_mut().unwrap().storage_mut().fill(0x73));
    sim.clear_trace();
    let mut done = Progress::default();
    let t = sim.now();
    let plan = sim
        .run(erase::execute(
            &mut host,
            &sim,
            &card,
            Method::Erase,
            9,
            7,
            &mut done,
        ))
        .unwrap();
    assert_eq!((plan.first(), plan.sectors()), (9, 7));
    assert_eq!(done.completed, 7);
    assert_eq!(done.current, None);
    assert!(sim.now() >= t + ms(3));
    let args: Vec<_> = query::writes(&sim.records(), regs::ARGUMENT.offset)
        .map(|(_, value)| value)
        .collect();
    assert_eq!(&args[..3], &[9 * 512, 15 * 512, 0]);
    assert_eq!(args.len(), 6);
    sim.with_device(|m, _| {
        let s = m.card().unwrap().storage();
        assert_eq!(&s[9 * 512..16 * 512], &[0; 7 * 512]);
        assert_eq!(s[9 * 512 - 1], 0x73);
        assert_eq!(s[16 * 512], 0x73);
    });
}

#[test]
fn sd_discard_depends_on_scr_and_status() {
    for advertised in [true, false] {
        let cfg = CardConfig {
            sd_discard: advertised,
            ..CardConfig::sdhc(1024)
        };
        let (sim, mut host, card) = sd_ready(with_card(cfg));
        assert_eq!(card.erase_arg, u32::from(advertised));
        assert_eq!(Method::Discard.supported(&card), advertised);
        sim.clear_trace();
        let result = sim.run(erase::execute(
            &mut host,
            &sim,
            &card,
            Method::Discard,
            13,
            41,
            &mut Progress::default(),
        ));
        if advertised {
            let chunk = result.unwrap().chunks().next().unwrap();
            assert_eq!((chunk.first, chunk.last, chunk.timeout_ms), (13, 53, 250));
            let args: Vec<_> = query::writes(&sim.records(), regs::ARGUMENT.offset)
                .map(|(_, value)| value)
                .collect();
            assert_eq!(&args[..3], &[13, 53, 1]);
        } else {
            assert_eq!(result, Err(Unsupported::NoErase.into()));
            assert_eq!(sim.records().len(), 0);
        }
    }
}

#[test]
fn mmc_switches_volatile_group_size_and_preserves_rejected_geometry() {
    for reject in [true, false] {
        let cfg = CardConfig {
            mmc_erase_units: 3,
            reject_group_def: reject,
            ..CardConfig::mmc(8192)
        };
        let (sim, mut host, card) = emmc_ready(with_card(cfg));
        let group = if reject { 1024 } else { 3072 };
        assert_eq!(card.erase_size, group);
        assert_eq!(card.erase_group_def, !reject);
        assert_eq!(card.erase_arg, 3);
        sim.with_device(|m, _| m.card_mut().unwrap().storage_mut().fill(0xd7));
        let mut progress = Progress::default();
        let plan = sim
            .run(erase::execute(
                &mut host,
                &sim,
                &card,
                Method::Erase,
                1,
                u32::from(2u8) * group + 1,
                &mut progress,
            ))
            .unwrap();
        assert_eq!(plan.first(), u64::from(group));
        assert_eq!(plan.sectors(), group);
        assert_eq!(progress.completed, group);
        sim.with_device(|m, _| {
            let target = m.card().unwrap();
            assert_eq!(target.ext_csd()[175], u8::from(!reject));
            let i = group as usize * 512;
            assert_eq!(target.storage()[i - 1], 0xd7);
            assert_eq!(target.storage()[i], card.erased_byte);
            assert_eq!(target.storage()[2 * i - 1], card.erased_byte);
            assert_eq!(target.storage()[2 * i], 0xd7);
        });
    }
}

#[test]
fn mmc_command_modes_and_exact_secure_trim_phases() {
    let (sim, mut host, card) = emmc_ready(with_card(CardConfig::mmc(4096)));
    let mut p = Progress::default();
    for (method, first, sectors) in [
        (Method::Trim, 1023, 13),
        (Method::Discard, 2222, 1),
        (Method::SecureErase, 0, 1024),
        (Method::SecureTrim, 24, 6),
    ] {
        sim.run(erase::execute(
            &mut host, &sim, &card, method, first, sectors, &mut p,
        ))
        .unwrap();
        assert_eq!(p.completed, sectors);
        assert_eq!(p.current, None);
    }
    sim.with_device(|m, _| {
        let log = m.card().unwrap().erases();
        assert_eq!(
            log.iter().map(|e| e.argument).collect::<Vec<_>>(),
            [1, 3, 0x8000_0000, 0x8000_0001, 0x8000_8000]
        );
        for entry in &log[3..] {
            assert_eq!((entry.first, entry.end), (24 * 512, 30 * 512));
        }
    });
}

#[test]
fn preflight_has_no_partial_commands() {
    let (sim, mut host, mut card) = emmc_ready(with_card(CardConfig::mmc(4096)));
    sim.clear_trace();
    for (method, start, sectors, err) in [
        (Method::SecureErase, 1, 1024, Invalid::EraseRange),
        (Method::SecureErase, 0, 1023, Invalid::EraseRange),
        (Method::Trim, 3999, 1024, Invalid::Address),
        (Method::Discard, 0, 0, Invalid::EraseRange),
        (Method::Trim, u64::MAX, 1, Invalid::EraseRange),
    ] {
        assert_eq!(
            sim.run(erase::execute(
                &mut host,
                &sim,
                &card,
                method,
                start,
                sectors,
                &mut Progress::default()
            )),
            Err(err.into())
        );
    }
    let plan = sim
        .run(erase::execute(
            &mut host,
            &sim,
            &card,
            Method::Erase,
            2,
            1024,
            &mut Progress::default(),
        ))
        .unwrap();
    assert_eq!(plan.sectors(), 0);
    card.readonly = true;
    assert_eq!(
        sim.run(erase::execute(
            &mut host,
            &sim,
            &card,
            Method::Discard,
            0,
            1,
            &mut Progress::default()
        )),
        Err(Unsupported::ReadOnly.into())
    );
    assert_eq!(sim.records().len(), 0);
}

#[test]
fn trim_errata_and_inand_switch() {
    let (sim, mut host, mut card) = emmc_ready(with_card(CardConfig::mmc(2048)));
    card.cid.manfid = 0x15;
    card.cid.prod_name = *b"MAG4FA\0\0";
    assert!(!Method::SecureTrim.supported(&card));
    assert!(!Method::SecureErase.supported(&card));
    card.cid.manfid = 0x70;
    card.cid.prod_name = *b"V10016\0\0";
    assert!(!Method::Trim.supported(&card));
    assert!(!Method::SecureTrim.supported(&card));
    card.cid.manfid = 2;
    card.cid.oemid = 0x100;
    card.cid.prod_name = *b"SEM08G\0\0";
    assert_eq!(Method::preferred(&card), Some(Method::Trim));
    sim.clear_trace();
    sim.run(erase::execute(
        &mut host,
        &sim,
        &card,
        Method::SecureTrim,
        9,
        10,
        &mut Progress::default(),
    ))
    .unwrap();
    let selectors = query::writes(&sim.records(), regs::ARGUMENT.offset)
        .filter_map(|(_, value)| ((value >> 16) == 0x0371).then_some((value >> 8) as u8))
        .collect::<Vec<_>>();
    assert_eq!(selectors, [0x81, 0x88]);
}

#[test]
fn card_busy_timeout_records_an_uncertain_chunk() {
    let cfg = CardConfig {
        sd_discard: true,
        prg_polls_after_write: u32::MAX,
        ..CardConfig::sdhc(1024)
    };
    let (sim, mut host, card) = sd_ready(with_card(cfg));
    let mut progress = Progress::default();
    assert!(matches!(
        sim.run_within(
            ms(380),
            erase::execute(&mut host, &sim, &card, Method::Discard, 1, 8, &mut progress)
        ),
        Some(Err(Error::Timeout {
            waiting_for: Wait::CardReady,
            ..
        }))
    ));
    assert_eq!(progress.completed, 0);
    assert_eq!(progress.current.unwrap().first, 1);
    assert_eq!(progress.argument, 1);
}

#[test]
fn accepted_cmd38_is_not_replayed_on_crc_error() {
    let (sim, mut host, card) = sd_ready(with_card(CardConfig::sdhc(1024)));
    sim.with_device(|m, _| {
        m.inject(FaultRule {
            fault: Injection::CmdCrc,
            opcode: Some(38),
            times: 1,
        });
    });
    let mut progress = Progress::default();
    assert!(matches!(
        sim.run(erase::execute(
            &mut host,
            &sim,
            &card,
            Method::Erase,
            2,
            8,
            &mut progress
        )),
        Err(Error::Device(Fault::Command(_)))
    ));
    assert_eq!(sim.with_device(|m, _| m.card().unwrap().seen[38]), 1);
    assert_eq!(progress.completed, 0);
    assert_eq!(progress.current.unwrap().last, 9);
}

#[test]
fn requested_interval_must_fit_even_at_last_sector() {
    for block in [true, false] {
        let mut card = memory(u64::MAX, 1);
        card.blockaddr = block;
        let last = u64::from(if block { u32::MAX } else { u32::MAX >> 9 });
        let plan = Plan::new(&card, Method::Trim, last, 1, 0, 0).unwrap();
        assert_eq!(plan.first(), last);
        assert_eq!(
            plan.chunks().next().unwrap().last,
            u32::try_from(last).unwrap()
        );
        assert_eq!(
            Plan::new(&card, Method::Trim, last, 2, 0, 0),
            Err(Invalid::Address.into())
        );
        assert_eq!(
            rw_shape(&card, Direction::Read, last, 2, false),
            Err(Invalid::Address.into())
        );
    }
}

#[test]
fn timing_and_busy_limit_split_at_the_exact_group_boundary() {
    let card = memory(4096, 128);
    let plan = Plan::new(&card, Method::Trim, 127, 258, 100_000_000, 1200).unwrap();
    assert_eq!(
        plan.chunks()
            .map(|c| (c.first, c.last, c.timeout_ms))
            .collect::<Vec<_>>(),
        [(127, 255, 1200), (256, 384, 1200)]
    );
    for (m, time) in [
        (Method::Erase, 300),
        (Method::Trim, 600),
        (Method::Discard, 600),
        (Method::SecureErase, 1200),
        (Method::SecureTrim, 900),
    ] {
        assert_eq!(
            Plan::new(&card, m, 128, 128, 50_000_000, 0)
                .unwrap()
                .chunks()
                .next()
                .unwrap()
                .timeout_ms,
            time
        );
    }
}

proptest! {
    #[test]
    fn erase_never_expands_the_request(first in 0..10000u32,sectors in 1..4096u32,unit in 1..500u32,
        limit in 1..6000u32,trim in any::<bool>()){
        let card=memory(20000,unit);
        let method=if trim{Method::Trim}else{Method::Erase};
        let plan=Plan::new(&card,method,u64::from(first),sectors,50_000_000,limit).unwrap();
        let end=first+sectors;
        let start=if trim{first}else{first.div_ceil(unit)*unit};
        let last=if trim{end}else{end/unit*unit};
        let mut cursor=u32::try_from(plan.first()).unwrap();
        prop_assert_eq!(plan.sectors(),last.saturating_sub(start));
        if plan.sectors()>0{prop_assert_eq!(cursor,start);}
        for chunk in plan.chunks(){
            prop_assert_eq!(chunk.first,cursor);
            prop_assert!(chunk.last>=cursor && chunk.last<end);
            if !trim{
                prop_assert!(cursor.is_multiple_of(unit));
                prop_assert!((chunk.last+1).is_multiple_of(unit));
            }
            let groups=chunk.last/unit-cursor/unit+1;
            let timeout=groups*if trim{600}else{300};
            prop_assert_eq!(chunk.timeout_ms,timeout);
            prop_assert!(timeout<=limit || groups==1);
            cursor=chunk.last+1;
        }
        if plan.sectors()>0{prop_assert_eq!(cursor,last);}
    }
}
