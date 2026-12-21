//! PM QoS floors, traffic routing and clock provider behavior.
use google_lwis::platform::{
    clocks::{Clocks, Rate},
    dpm::{Bandwidth, Dpm, Family, Profile, Setting, Startup},
};
const PROFILE: Profile<'static> = Profile {
    owner: 5,
    manager: false,
    startup: Startup::Legacy(Family::Cam),
    blocks: &[2, 3],
};
const HZ: Setting = Setting::Frequency {
    family: Family::Cam,
    hz: 123_456_789,
};
const BW: Bandwidth = Bandwidth {
    read: 390,
    write: 309,
    peak: 0,
    realtime: 35,
};
use clock::{Demand, Manager, Provider};
use clock_model::Model;
use google_lwis::{
    Error, Fault, Invalid,
    platform::dpm::{PageFault, Vote, khz},
};
use google_lwis_model::platform::{Call, Fault as Injection, Services};
use hw::{
    Kind,
    time::{ms, us},
};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}

#[test]
fn legacy_initial_rates_and_explicit_block_bandwidth() {
    let s = world();
    let mut services = Services::default();
    let mut traffic = [BW; 2];
    let mut d = Dpm::new(&mut traffic, PROFILE).unwrap();
    assert_eq!(
        s.run(d.update(&mut services, &s, &[HZ])),
        Err(Invalid::State.into())
    );
    s.run(d.start(&mut services, &s)).unwrap();
    s.run(d.start(&mut services, &s)).unwrap();
    assert_eq!(
        services.votes(),
        [
            (5, Vote::Minimum(Family::Cam, Some(67_000))),
            (5, Vote::Minimum(Family::Int, Some(200_000)))
        ]
    );
    let b1 = Setting::Traffic {
        block: Some(3),
        bandwidth: BW,
    };
    let b2 = Setting::Traffic {
        block: Some(2),
        bandwidth: Bandwidth { peak: 201, ..BW },
    };
    s.run(d.update(&mut services, &s, &[HZ, b1, b2, HZ, b1]))
        .unwrap();
    assert_eq!(d.completed(), 5);
    assert_eq!(d.minimum(Family::Cam), Some(123_456));
    assert_eq!(d.bandwidth(2).unwrap().peak, 201);
    assert_eq!(d.bandwidth(3), Ok(Bandwidth { peak: 97, ..BW }));
    assert_eq!(services.attempts.len(), 5);
    s.run(d.stop(&mut services, &s)).unwrap();
    assert_eq!(services.votes().len(), 0);
    assert!(!d.enabled());
    assert_eq!(traffic, [Bandwidth::IDLE; 2]);
}

#[test]
fn processor_and_manager_families_are_distinct() {
    let s = world();
    let mut services = Services::default();
    let mut scratch = [Bandwidth::IDLE; 2];
    let mut d = Dpm::new(
        &mut scratch,
        Profile {
            startup: Startup::Deferred,
            ..PROFILE
        },
    )
    .unwrap();
    s.run(d.start(&mut services, &s)).unwrap();
    let mif = Setting::Frequency {
        family: Family::Mif,
        hz: 800_500_000,
    };
    let default = Setting::Traffic {
        block: None,
        bandwidth: BW,
    };
    for invalid in [
        default,
        Setting::Traffic {
            block: Some(4),
            bandwidth: BW,
        },
        mif,
        Setting::Frequency {
            family: Family::Tnr,
            hz: 999,
        },
        Setting::Frequency {
            family: Family::Cam,
            hz: u64::MAX,
        },
    ] {
        assert_eq!(
            s.run(d.update(&mut services, &s, &[HZ, invalid])),
            Err(Invalid::Vote.into())
        );
    }
    assert_eq!(services.attempts.len(), 0);
    let cfg = Profile {
        owner: 3,
        manager: true,
        startup: Startup::Deferred,
        blocks: &[8],
    };
    let mut d = Dpm::new(&mut scratch, cfg).unwrap();
    s.run(d.start(&mut services, &s)).unwrap();
    s.run(d.update(&mut services, &s, &[mif, default])).unwrap();
    assert_eq!(d.minimum(Family::Mif), Some(800_500));
    assert_eq!(d.bandwidth(8), Ok(BW.effective()));
    assert_eq!(PageFault::event(3).raw(), (3u64 << 32) | 2048);
    assert_eq!(PageFault::event(0).raw(), 2048);
}

#[test]
fn rejected_and_canceled_service_calls_restore_committed_votes() {
    let s = world();
    let mut services = Services::default();
    let mut scratch = [BW; 2];
    let mut d = Dpm::new(&mut scratch, PROFILE).unwrap();
    services.inject(Injection {
        attempt: 1,
        applied: true,
        kind: Kind::Timeout,
    });
    assert_eq!(
        s.run(d.start(&mut services, &s)),
        Err(Fault::Vote(Kind::Timeout).into())
    );
    assert!(!d.enabled());
    assert_eq!(d.pending(), Some(Vote::Minimum(Family::Int, None)));
    assert_eq!(
        s.run(d.start(&mut services, &s)),
        Err(Invalid::Pending.into())
    );
    s.run(d.recover(&mut services, &s)).unwrap();
    assert_eq!(
        services.votes(),
        [(5, Vote::Minimum(Family::Cam, Some(67_000)))]
    );
    s.run(d.start(&mut services, &s)).unwrap();
    services.delay = ms(1);
    assert!(
        s.run_within(
            us(1200),
            d.update(
                &mut services,
                &s,
                &[
                    HZ,
                    Setting::Traffic {
                        block: Some(2),
                        bandwidth: BW
                    }
                ]
            )
        )
        .is_none()
    );
    assert_eq!(d.completed(), 1);
    assert_eq!(d.bandwidth(2), Ok(Bandwidth::IDLE));
    assert_eq!(d.pending(), Some(Vote::Bandwidth(2, Bandwidth::IDLE)));
    s.run(d.recover(&mut services, &s)).unwrap();
    assert_eq!(
        services.attempts.last().unwrap().1,
        Call::Qos(5, Vote::Bandwidth(2, Bandwidth::IDLE))
    );
    s.run(d.stop(&mut services, &s)).unwrap();
}

#[test]
fn clock_votes_share_a_manager_and_read_actual_rate() {
    let s = world();
    let mut backend = Model::<u16>::default();
    let mut manager = Manager::<u16, 4>::new();
    s.run(
        manager
            .port(&mut backend, 1)
            .request(&mut (), &s, 8, Demand::Rate(960_000)),
    )
    .unwrap();
    let mut clocks = Clocks::new(&[8, 9]).unwrap();
    let first = Rate {
        index: 0,
        hz: 720_000,
    };
    let second = Rate {
        index: 1,
        hz: 300_000,
    };
    s.run(clocks.update(
        &mut manager.port(&mut backend, 2),
        &mut (),
        &s,
        &[first, second, first],
    ))
    .unwrap();
    assert_eq!(clocks.completed(), 3);
    assert_eq!(
        backend.attempts,
        [(8, Demand::Rate(960_000)), (9, Demand::Rate(300_000))]
    );
    assert_eq!(clocks.rate(0), Ok(720_000));
    assert_eq!(
        clocks.read(|id| match manager.demand(id) {
            Demand::Rate(hz) => Ok(hz),
            _ => Err(Kind::Invalid),
        }),
        Ok(960_000)
    );
    assert_eq!(
        clocks.verify_primary(|id| match manager.demand(id) {
            Demand::Rate(hz) => Ok(hz),
            _ => Err(Kind::Invalid),
        }),
        Err(Fault::ClockRate {
            requested: 720_000,
            actual: 960_000
        }
        .into())
    );
    s.run(clocks.stop(&mut manager.port(&mut backend, 2), &mut (), &s))
        .unwrap();
    assert_eq!(manager.demand(8), Demand::Rate(960_000));
    assert_eq!(manager.demand(9), Demand::Off);
    assert_eq!(
        clocks.verify_primary::<Kind>(|_| panic!("released")),
        Err(Invalid::State.into())
    );
}

#[test]
fn clock_failures_and_invalid_indices_are_recoverable() {
    let s = world();
    let mut backend = Model::<u16>::default();
    let mut clocks = Clocks::new(&[4, 5]).unwrap();
    let rate = Rate {
        index: 1,
        hz: 11_000_000,
    };
    let invalid = Rate { index: 2, ..rate };
    assert_eq!(
        s.run(clocks.update(&mut backend, &mut (), &s, &[rate, invalid])),
        Err(Invalid::Clock(2).into())
    );
    assert_eq!(backend.attempts.len(), 0);
    assert_eq!(Clocks::new(&[3, 3]).err(), Some(Invalid::Clock(1).into()));
    assert_eq!(Clocks::new(&[1; 21]).err(), Some(Invalid::Clock(21).into()));
    backend.fail = Some((0, Kind::Gone));
    assert_eq!(
        s.run(clocks.update(&mut backend, &mut (), &s, &[rate])),
        Err(Error::Gone)
    );
    assert_eq!(clocks.pending(), Some(1));
    assert_eq!(
        clocks.verify_primary::<Kind>(|_| panic!("pending")),
        Err(Invalid::Pending.into())
    );
    assert_eq!(
        s.run(clocks.stop(&mut backend, &mut (), &s)),
        Err(Invalid::Pending.into())
    );
    s.run(clocks.recover(&mut backend, &mut (), &s)).unwrap();
    assert_eq!(backend.attempts[1], (5, Demand::Off));
    assert_eq!(
        clocks.read(|_| Err(Kind::Unsupported)),
        Err(Fault::Clock(Kind::Unsupported).into())
    );
}

proptest! {
    #[test]
    fn normalized_bandwidth(read in any::<u32>(),write in any::<u32>(),rt in any::<u32>()){
        let vote=Bandwidth{read,write,peak:0,realtime:rt}.effective();
        prop_assert_eq!(vote.peak,read.max(write)/4);
        prop_assert_eq!(vote.realtime,rt);
        prop_assert_eq!(vote.effective(),vote);
        prop_assert_eq!(vote.traffic(),interconnect::Traffic::kbps(read,write,read.max(write)/4,rt));
    }
    #[test]
    fn signed_qos_conversion(hz in 0u64..3_000_000_000_000){
        prop_assert_eq!(khz(hz).is_ok(),hz==0||(1..=i32::MAX as u64).contains(&(hz/1000)));
        if let Ok(Some(rate))=khz(hz){prop_assert_eq!(hz/1000,u64::from(rate));}
    }
}
