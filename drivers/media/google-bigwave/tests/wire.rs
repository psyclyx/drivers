//! Workload, image policy and status domains independent of MMIO.
use google_bigwave::{
    Access, Error, Field, Invalid, Profile, Revision, Status, Stream, Unsupported, Work, cache,
};
use google_bigwave_model::Power;
use hw::{
    Kind,
    time::{ms, us},
};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use video::{Direction, Rate, Size};

use google_bigwave::{Bandwidth, Demand, Opp, Policy, Vote, Votes};
#[path = "common/policy.rs"]
mod tables;
use tables::{AFBC, BANDWIDTH, BASE, ENCODE, OPP, policy};

fn work(decode: bool, high_depth: bool) -> Work {
    Work {
        direction: if decode {
            Direction::Decode
        } else {
            Direction::Encode
        },
        high_depth,
        coding: 0,
    }
}
fn stream(rate: u32, afbc: bool) -> Stream {
    Stream {
        afbc,
        ..Stream::new(Size::new(640, 384).unwrap(), Rate::new(rate, 1).unwrap())
    }
}

#[test]
fn trusted_layout_restricts_control_and_all_addresses() {
    let mut profile = [Field::Skip; 16];
    profile[2] = Field::Value(0);
    profile[3] = Field::Value(u32::MAX);
    assert_eq!(Profile::new(&profile).err(), Some(Invalid::Access.into()));
    profile[4] = Field::address(Access::Read, 8);
    profile[6] = Field::address(Access::Write, 256);
    assert_eq!(Profile::new(&profile).unwrap().fields(), profile);
    assert_eq!(
        Profile::new(&profile[..9]).err(),
        Some(Invalid::Length.into())
    );
    for i in [0, 1, 2, 3, 4, 7, 8] {
        let mut rules = profile;
        rules[i] = match i {
            2 => Field::Value(Status::IRQ.0),
            3 => Field::Skip,
            4 => Field::address(Access::Both, 6),
            _ => Field::Value(0xffff),
        };
        assert_eq!(
            Profile::new(&rules).err(),
            Some(Invalid::Profile(i as u16).into())
        );
    }
}

#[test]
fn revision_depth_and_mode_bits() {
    let mut words = [0; 10];
    words[3] = 1 << 17;
    assert_eq!(Work::parse(Revision::Ocean, &words), Ok(work(true, true)));
    assert_eq!(Work::parse(Revision::Wave, &words), Ok(work(false, false)));
    words[2] = 2;
    words[3] = 1 << 21;
    assert_eq!(
        Work::parse(Revision::Ocean, &words),
        Err(Unsupported::Revision.into())
    );
    assert_eq!(Work::parse(Revision::WaveA0, &words), Ok(work(true, true)));
    assert_eq!(
        Work::parse(Revision::Wave, &words[..9]),
        Err(Invalid::Length.into())
    );
}

#[test]
fn weighted_frequency_unweighted_traffic_and_limits() {
    let mut d = Demand::default();
    let wave = policy(Revision::Wave);
    let old = policy(Revision::Ocean);
    let a0 = policy(Revision::WaveA0);
    assert_eq!(wave.vote(d), Vote::default());
    d.add(stream(30, false), work(true, true)).unwrap();
    assert_eq!(d.loads(), [7200, 14400]);
    assert_eq!(
        wave.vote(d),
        Vote {
            khz: 220_000,
            bandwidth: BASE,
            memory_khz: 0
        }
    );
    assert_eq!(a0.vote(d).khz, 166_000);
    assert_eq!(old.vote(d).khz, 100_000);
    d.add(stream(60, true), work(true, true)).unwrap();
    assert_eq!(old.vote(d).memory_khz, 500_000);
    assert_eq!(old.vote(d).khz, 400_000);
    assert_eq!(old.vote(d).bandwidth, BANDWIDTH[1].decode);
    assert_eq!(wave.vote(d).memory_khz, 0);
    let mut mixed = Demand::default();
    mixed.add(stream(10, false), work(false, false)).unwrap();
    assert_eq!(wave.vote(mixed).bandwidth, ENCODE);
    mixed.add(stream(10, false), work(true, false)).unwrap();
    assert_eq!(
        wave.vote(mixed).bandwidth,
        Bandwidth {
            read: 210,
            write: 200,
            peak: 450
        }
    );
    let mut compressed = Demand::default();
    compressed.add(stream(12, true), work(true, true)).unwrap();
    assert_eq!(wave.vote(compressed).bandwidth, AFBC);
    assert_eq!(old.vote(compressed).bandwidth, BASE);
}

#[test]
fn incomplete_or_unsorted_tables_rejected() {
    assert!(Policy::new(Revision::Wave, &[], &BANDWIDTH, 0).is_err());
    assert!(Policy::new(Revision::Wave, &OPP, &BANDWIDTH[..1], 0).is_err());
    assert!(Policy::new(Revision::Wave, &OPP, &[BANDWIDTH[1]; 2], 0).is_err());
    for cfg in [
        [OPP[2], OPP[1]],
        [OPP[1], OPP[1]],
        [
            OPP[1],
            Opp {
                units: 16000,
                khz: 0,
            },
        ],
        [
            OPP[3],
            Opp {
                units: 40000,
                khz: 100,
            },
        ],
    ] {
        assert_eq!(
            Policy::new(Revision::Wave, &cfg, &BANDWIDTH, 0).err(),
            Some(Invalid::Table.into())
        );
    }
}

#[test]
fn interrupted_votes_recover_physical_state() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut v = Votes::default();
    let mut p = Power::default();
    let desired = Vote {
        khz: 200_000,
        bandwidth: BASE,
        memory_khz: 0,
    };
    s.run(v.apply(&mut p, &s, desired)).unwrap();
    s.run(v.apply(&mut p, &s, desired)).unwrap();
    assert_eq!(p.calls.len(), 1);
    p.latency = ms(2);
    assert!(
        s.run_within(us(10), v.apply(&mut p, &s, Vote::default()))
            .is_none()
    );
    assert_eq!(v.pending(), Some(Vote::default()));
    assert_eq!(p.applied, Vote::default());
    assert_eq!(
        s.run(v.apply(&mut p, &s, desired)),
        Err(Invalid::Vote.into())
    );
    p.failure = Some(Kind::Device);
    assert_eq!(
        s.run(v.restore(&mut p, &s)),
        Err(google_bigwave::Fault::Power(Kind::Device).into())
    );
    assert!(v.pending().is_some());
    s.run(v.restore(&mut p, &s)).unwrap();
    assert_eq!(p.applied, desired);
    assert_eq!(v.active(), desired);
    s.run(v.apply(&mut p, &s, Vote::default())).unwrap();
    assert_eq!(p.applied, Vote::default());
    assert!(v.pending().is_none());
}

#[test]
fn cache_stream_domains() {
    let bits = |mask: u128| {
        (0..128)
            .filter(|i| mask & (1 << i) != 0)
            .collect::<Vec<_>>()
    };
    assert_eq!(
        bits(cache::READ_DECODE),
        [2, 3, 5, 6, 19, 20, 21, 22, 23, 24, 25, 26]
    );
    assert_eq!(bits(cache::READ_ENCODE), [1, 2, 3, 6, 21, 26]);
    assert_eq!(bits(cache::WRITE_DECODE), [3]);
}

proptest! {
    #[test]
    fn status_bits(raw in any::<u32>()){
        let s=Status(raw);
        for rev in [Revision::Ocean,Revision::Wave,Revision::WaveA0] {
            prop_assert_eq!(s.ack(rev)&0x7c,0);
            prop_assert_eq!(s.disable(rev)&0x7d,0);
            prop_assert_eq!(s.ack(rev)&0x18_0001,raw&0x18_0001);
            if rev!=Revision::Ocean{prop_assert_eq!(s.ack(rev)&0x60_0002,0);}
        }
        prop_assert_eq!(s.check().is_ok(),raw&0x067c==0x50);
        prop_assert_eq!(s.overflow_id().is_some(),raw&0x600!=0);
    }
    #[test]
    fn profile_masks(mask in any::<u32>(),value in any::<u32>(),i in any::<u16>()){
        let f=Field::Value(mask);
        prop_assert_eq!(f.check(i,value).is_ok(),value & mask==value);
        prop_assert_eq!(Field::address(Access::Both,64).check(i,value).is_ok(),value==0);
        prop_assert_eq!(f.validate(2).is_ok(),mask&Status::OWNED==0);
        prop_assert_eq!(f.validate(0),Err(Error::Invalid(Invalid::Profile(0))));
    }
    #[test]
    fn load_never_overflows(w in 1u16..=u16::MAX,h in 1u16..=u16::MAX,n in 1u32..=u32::MAX,d in 1u32..=u32::MAX,hbd in any::<bool>()){
        let spec=Stream::new(Size{width:w,height:h},Rate::new(n,d).unwrap());
        let expected=u128::from(w)*u128::from(h)*u128::from(n)/u128::from(d)/1024;
        prop_assert_eq!(spec.load(),Ok(expected as u64));
        let mut demand=Demand::default();
        for _ in 0..16{demand.add(spec,work(true,hbd)).unwrap();}
        prop_assert_eq!(demand.loads(),[(expected*16) as u64,(expected*if hbd{32}else{16}) as u64]);
        let a0=policy(Revision::WaveA0).vote(demand);
        prop_assert!(a0.khz<=166_000 && a0.khz>0);
    }
}
