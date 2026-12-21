//! Caller geometry preflight and register properties.
use proptest::prelude::*;
use qcom_ipa::{
    Area, Config, Detected, Direction, Endpoint, Invalid, Limit, Owner, Partition, Pipe, Tx,
    endpoint::{self, Aggregation, Header, Length},
    regs,
};
use qcom_ipa_model::fixture as f;

fn changed(mut partitions: [Partition; 23], at: usize, change: impl FnOnce(&mut Partition)) {
    change(&mut partitions[at]);
    let pipes = f::pipes();
    let mut config = f::config(&pipes);
    config.layout.partitions = &partitions;
    assert!(config.validate().is_err());
}
#[test]
fn regions_alignment_extent_and_canary_aliases() {
    let p = f::PARTITIONS;
    changed(p, 0, |v| v.guards = 1);
    changed(p, 0, |v| v.size = 120);
    changed(p, 1, |v| v.area = Area::Control);
    changed(p, 3, |v| v.guards = 5);
    changed(p, 3, |v| v.size -= 8);
    changed(p, 4, |v| v.offset += 4);
    changed(p, 11, |v| v.offset += 8);
    changed(p, 12, |v| v.size -= 8);
    changed(p, 14, |v| v.size += 2);
    changed(p, 16, |v| v.size -= 8);
    changed(p, 17, |v| v.size -= 8);
    changed(p, 22, |v| v.guards = 0);
    changed(p, 22, |v| v.offset = u16::MAX - 7);
    let pipes = f::pipes();
    let mut config = f::config(&pipes);
    config.layout.modem_routes = 8;
    assert_eq!(config.validate(), Err(Invalid::Table.into()));
    assert_eq!(config.layout.validate(u32::MAX), Err(Invalid::Table.into()));
    let mut reversed = p;
    reversed.reverse();
    let mut config = f::config(&pipes);
    config.layout.partitions = &reversed;
    config.validate().unwrap();
}
fn bad_pipe(change: impl FnOnce(&mut [Pipe; 7])) {
    let mut pipes = f::pipes();
    change(&mut pipes);
    assert!(f::config(&pipes).validate().is_err());
}
#[test]
fn assignment_uniqueness_and_defaults() {
    bad_pipe(|p| p[6].id = p[1].id);
    bad_pipe(|p| p[0].channel = p[1].channel);
    bad_pipe(|p| p[6].channel = p[5].channel);
    bad_pipe(|p| {
        p[5].owner = Owner::Remote {
            ee: 0,
            transmit: true,
        }
    });
    bad_pipe(|p| p[6].filter = true);
    bad_pipe(|p| p[3].id = 32);
    bad_pipe(|p| p[3].channel = 32);
    bad_pipe(|p| p[0].owner = Owner::Ap(Endpoint::new(0, Direction::Transmit(Tx::dma(f::UP)))));
    bad_pipe(|p| p[0].owner = Owner::Ap(Endpoint::new(0, Direction::Transmit(Tx::dma(f::DOWN)))));
    bad_pipe(|p| p[1].owner = Owner::Ap(Endpoint::downlink(0, false, None)));
    bad_pipe(|p| p[2].owner = Owner::Ap(Endpoint::uplink(3, false, None)));
    bad_pipe(|p| p[2].owner = Owner::Ap(Endpoint::uplink(1, true, Some(f::UP))));
    bad_pipe(|p| {
        p[4].owner = Owner::Ap(Endpoint::lan(
            0,
            Some(Aggregation {
                spill: 1,
                ..Aggregation::receive(2048, None, 300).unwrap()
            }),
        ));
    });
    let mut pipes = f::pipes();
    pipes[5].channel = pipes[1].channel;
    let config = f::config(&pipes);
    config.validate().unwrap();
    assert_eq!(config.filtered(), (1 << f::UP) | (1 << f::REMOTE_TX));
    assert_eq!(
        config.consumers(true),
        (1 << f::LAN) | (1 << f::DOWN) | (1 << f::COAL)
    );
}
#[test]
fn fabric_and_limits() {
    let pipes = f::pipes();
    let cfg = f::config(&pipes);
    for change in [
        |c: &mut Config| c.fabric.divider = 0,
        |c: &mut Config| c.fabric.divider = 513,
        |c: &mut Config| c.fabric.masters[0].writes = 16,
        |c: &mut Config| c.fabric.masters[1].reads = 16,
    ] {
        let mut config = cfg;
        change(&mut config);
        assert_eq!(config.validate(), Err(Invalid::Clock.into()));
    }
    for invalid in [Limit::fixed(64), Limit { min: 2, max: 1 }] {
        let mut config = cfg;
        config.fabric.resources.source[4][2] = invalid;
        assert_eq!(config.validate(), Err(Invalid::Resource.into()));
    }
}
#[test]
fn timer_edges() {
    for (us, n, ms) in [
        (0, 0, false),
        (1, 1, false),
        (149, 1, false),
        (150, 2, false),
        (3149, 31, false),
        (3150, 3, true),
        (3500, 4, true),
        (31499, 31, true),
    ] {
        assert_eq!(endpoint::timer(us), Some((n, ms)));
    }
    for us in [31500, 65536, u32::MAX] {
        assert_eq!(endpoint::timer(us), None);
    }
}
proptest! {
#[test]
fn header_extensions(length in 2u8..=255,offset in any::<u8>(),constant in any::<u8>(),alignment in 0u8..16){
let at=offset%(length-1);
let h=Header{length,metadata:Some(at),packet:Some(at),size:Some(Length::Total(at)),constant,alignment,..Header::NONE};
let [main,ext]=h.words().unwrap();
let first=regs::Header(main);
let second=regs::Extension(ext);
prop_assert_eq!(first.get(regs::Header::LENGTH)|(first.get(regs::Header::HIGH)<<6),u32::from(length));
prop_assert_eq!(first.get(regs::Header::META_OFFSET)|(first.get(regs::Header::META_HIGH)<<6),u32::from(at));
prop_assert_eq!(first.get(regs::Header::ADDITIONAL)|(second.get(regs::Extension::ADDITIONAL_HIGH)<<6),u32::from(constant));
prop_assert_eq!(first.get(regs::Header::SIZE_OFFSET)|(second.get(regs::Extension::SIZE_HIGH)<<6),u32::from(at));
prop_assert_eq!(second.get(regs::Extension::OFFSET)|(second.get(regs::Extension::HIGH)<<6),u32::from(at));
prop_assert_eq!(second.get(regs::Extension::ALIGN),u32::from(alignment));
}
#[test]
fn receive_limits(capacity in any::<u16>(),last in proptest::option::of(any::<u16>()),timeout in 0u32..32000){
let a=Aggregation::receive(capacity,last,timeout);
let reserve=last.unwrap_or_default();
prop_assert_eq!(a.is_ok(),capacity.saturating_sub(reserve)>=1024&&last!=Some(0)&&timeout<31500);
if let Ok(agg)=a{
prop_assert_eq!(agg.spill,reserve);
let need=agg.capacity().unwrap();
prop_assert!(need<=capacity && capacity-need<1024);
let word=regs::Aggr(agg.word().unwrap());
prop_assert_eq!(word.get(regs::Aggr::LIMIT)*1024+u32::from(reserve),u32::from(need));
prop_assert_eq!(word.get(regs::Aggr::HARD),u32::from(last.is_none()));
}
}
#[test]
fn detected_address_extents(flavor in any::<u32>(),shared in any::<u32>(),mapped in any::<u32>()){
if let Some(d)=Detected::decode(1,flavor,shared,mapped){
prop_assert!(d.tx!=0&&d.rx!=0);
prop_assert_eq!(d.tx&d.rx,0);
prop_assert!(d.bytes>0 && d.bytes+u32::from(d.base)<=mapped.min(65536));
}
}
}
