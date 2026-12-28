//! Independent checks of the SDCC phase, frequency and bus mode decisions.
use proptest::prelude::*;
use sdhci::{
    HostCaps, Timing,
    card::sd,
    msm::{choose_phase, feedback_count},
};

fn reference(bits: u16) -> Option<u8> {
    if bits == 0 {
        return None;
    }
    if bits == u16::MAX {
        return Some(11);
    }
    let pass = |p: u8| bits & (1 << (p % 16)) != 0;
    let mut longest = Vec::new();
    for p in 0..16 {
        if pass(p + 15) || !pass(p) {
            continue;
        }
        let run: Vec<u8> = (p..p + 16)
            .take_while(|&i| pass(i))
            .map(|i| i % 16)
            .collect();
        if run.len() > longest.len() {
            longest = run;
        }
    }
    Some(longest[(3 * longest.len() / 4).saturating_sub(1)])
}

#[test]
fn phase_selection_matches_every_circular_eye() {
    // The symbolic proof checks membership for every eye. Compare the
    // independent run construction exhaustively on the native test host.
    let limit = if cfg!(miri) { 16 } else { u16::MAX };
    for bits in 0..=limit {
        assert_eq!(choose_phase(bits), reference(bits));
    }
}

#[test]
fn newer_dll_band_changes_at_150_mhz() {
    use sdhci::msm::band;
    assert_eq!(band(0xabcd_ef55, 149_999_999), 0xabcd_ef08);
    assert_eq!(band(0xabcd_ef55, 150_000_000), 0xabcd_ef10);
}

proptest! {
    #[test]
    fn sdcc_bandwidth(hz in any::<u32>(),lines in 0u8..3) {
        use sdhci::{BusWidth,msm::{byte_rate,bandwidth}};
        use interconnect::{Bandwidth,Table};
        let width=[BusWidth::W1,BusWidth::W4,BusWidth::W8][usize::from(lines)];
        let bytes=byte_rate(hz,width);
        prop_assert_eq!(u64::from(bytes),u64::from(hz)*u64::from(width.lines())/8);
        let rows=[(100_000_000,[Bandwidth::kbps(1,2);2]),(200_000_000,[Bandwidth::kbps(3,4);2])];
        let expected=if bytes==0{[Bandwidth::ZERO;2]}else{rows[usize::from(bytes>rows[0].0)].1};
        prop_assert_eq!(bandwidth(Table::new(&rows).unwrap(),bytes),expected);
    }

    #[test]
    fn phase_choice_matches_runs(bits:u16){
        prop_assert_eq!(choose_phase(bits),reference(bits));
    }
    #[test]
    fn dll_rounding_on_both_timebases(hz in 1..=208_000_000u32,eight:bool){
        let input=u64::from(hz)*if eight{8}else{4};
        let nearest=input/19_200_000 + u64::from(input%19_200_000>=9_600_000);
        prop_assert_eq!(feedback_count(hz,eight),(nearest!=0).then_some(nearest as u8));
    }
    #[test]
    fn uhs_never_selects_an_unadvertised_card_mode(h:u8,modes:u8){
        let caps=HostCaps(u64::from(h)<<16);
        if let Some((timing,mode,hz))=sd::choose_uhs(caps,modes){
            prop_assert_ne!(modes&(1<<mode),0);
            prop_assert!(timing.is_uhs());
            prop_assert!(hz<=208_000_000);
            if timing==Timing::UhsDdr50{prop_assert!(caps.contains(HostCaps::UHS_DDR50));}
            if timing==Timing::UhsSdr104{prop_assert!(caps.contains(HostCaps::UHS_SDR104));}
        }
    }
}

proptest! {
    #[test]
    fn queue_task_descriptor_fields(
        blocks:u16,lba:u32,read:bool,flags:u16,slot:u8,dun:u32,crypto:bool
    ){
        use sdhci::cqhci::Flags;
        use qcom_ice as ice;
        use sdhci::wire::{Direction,cqhci::Task};
        let context=crypto.then_some(ice::Context{slot,dun:u64::from(dun),data_unit:512});
        let dir=if read{Direction::Read}else{Direction::Write};
        let task=Task::data(lba,blocks,dir,Flags(flags),context);
        let expected=0x2f|(flags&0xe840)|if read{0x1000}else{0};
        prop_assert_eq!(task.control as u16,expected);
        prop_assert_eq!((task.control>>16) as u16,blocks);
        prop_assert_eq!(task.argument,lba);
        let upper=if crypto{u64::from(dun)|u64::from(slot)<<32|1<<47}else{0};
        prop_assert_eq!(task.crypto,upper);
    }
    #[test]
    fn queue_layout_never_overlaps(dma64:bool,crypto:bool,depth:u8){
        use sdhci::cqhci::Layout;
        let l=Layout::new(dma64,crypto,depth);
        let mut off=0;
        for tag in 0..32{
            prop_assert_eq!(l.task_offset(tag),off);
            off+=if crypto{16}else{8};
            off+=if dma64{16}else{8};
        }
        prop_assert_eq!(l.list(),off);
        for tag in 0..31{
            prop_assert_eq!(l.data_offset(tag),off);
            off+=usize::from(depth)*if dma64{16}else{8};
        }
        prop_assert_eq!(l.bytes(),off);
    }
}
