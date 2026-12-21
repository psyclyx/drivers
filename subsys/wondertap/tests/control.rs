//! Version negotiation, rollback, late completions and removal.
mod common;
use common::profile;
use hw::{Kind, NopHal, testing::assert_send, time::ms};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use wlan::{Channel, Definition, Width};
use wondertap::{
    Capabilities, Change, Config, Controller, Error, Fault, Features, Fixed, Guard, Invalid,
    Preamble, Provider, Request, State, Unsupported,
};
use wondertap_model::{Fault as Inject, Model, ModelConfig};

fn new() -> Controller {
    Controller::new(Config::linux(profile(1))).unwrap()
}
fn update() -> Change {
    Change::Rate(Fixed {
        preamble: Preamble::Vht,
        mcs: 8,
        ..profile(1).rate
    })
}
#[test]
fn version_and_capability_table() {
    for version in 0..=255 {
        let cap = Capabilities {
            version,
            layout: 0,
            bits: 0xfff8_0041,
            switch_us: 50,
        };
        let result = cap.select(profile(1));
        if matches!(version, 4 | 6 | 8 | 9 | 10) {
            let p = result.unwrap();
            assert_eq!(p.features, Features::RATE_ADAPTATION | Features::AMSDU);
            assert!(p.adaptive());
        } else {
            assert_eq!(result, Err(Unsupported::Version(version).into()));
        }
    }
    let mut cap = Capabilities {
        version: 4,
        layout: 1,
        bits: 0,
        switch_us: 0,
    };
    assert_eq!(cap.select(profile(1)), Err(Unsupported::Layout(1).into()));
    cap.layout = 0;
    assert_eq!(cap.select(profile(1)).unwrap().features, Features::NONE);
    cap.bits = 1 << 15;
    assert_eq!(cap.select(profile(1)), Err(Unsupported::Streams.into()));
    cap.bits |= 1;
    assert!(cap.select(profile(1)).unwrap().adaptive());
}
#[test]
fn bad_profile_never_reaches_provider() {
    let p = profile(1);
    for (profile, error) in [
        (wondertap::Profile { mac: p.bssid, ..p }, Invalid::Address),
        (
            wondertap::Profile {
                mac: eth::MacAddr([0, 0, 0, 0, 0, 2]),
                ..p
            },
            Invalid::Address,
        ),
        (
            wondertap::Profile {
                bssid: eth::MacAddr::BROADCAST,
                ..p
            },
            Invalid::Address,
        ),
        (
            wondertap::Profile {
                country: *b"Z0",
                ..p
            },
            Invalid::Country,
        ),
        (
            wondertap::Profile {
                channel: Definition::single(Channel::from_mhz(5955).unwrap()).unwrap(),
                ..p
            },
            Invalid::Channel,
        ),
        (
            wondertap::Profile {
                rate: Fixed {
                    width: Width::Mhz40,
                    ..p.rate
                },
                ..p
            },
            Invalid::Channel,
        ),
        (
            wondertap::Profile {
                rate: Fixed {
                    guard: Guard::Short,
                    ..p.rate
                },
                ..p
            },
            Invalid::Rate,
        ),
    ] {
        assert_eq!(
            Controller::new(Config::linux(profile)).unwrap_err(),
            Error::Invalid(error)
        );
    }
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut bad = Model::default().config();
    bad.caps.version = 5;
    let mut model = Model::new(bad);
    let mut tap = new();
    assert_eq!(
        s.run(tap.start(&mut model, &s)),
        Err(Unsupported::Version(5).into())
    );
    assert_eq!(model.requests(), &[]);
}
#[test]
fn live_changes_only_with_the_selected_capability() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut model = Model::default();
    let mut tap = new();
    s.run(tap.start(&mut model, &s)).unwrap();
    assert_eq!(model.active(), tap.binding().zip(tap.profile()));
    let channel = Definition::single(Channel::from_mhz(2412).unwrap()).unwrap();
    assert_eq!(
        s.run(tap.change(&mut model, &s, Change::Channel(channel))),
        Err(Unsupported::Feature.into())
    );
    assert_eq!(model.requests().len(), 1);
    s.run(tap.change(&mut model, &s, update())).unwrap();
    let current = tap.profile().unwrap();
    assert_eq!(current.rate.preamble, Preamble::Vht);
    model.inject(Inject::Reject(-7, false));
    assert_eq!(
        s.run(tap.change(&mut model, &s, Change::Rate(profile(1).rate))),
        Err(Fault::Rejected(-7).into())
    );
    assert_eq!(tap.profile(), Some(current));
    model.inject(Inject::Reject(-5, true));
    assert_eq!(
        s.run(tap.stop(&mut model, &s)),
        Err(Fault::Rejected(-5).into())
    );
    assert_eq!(tap.state(), State::Up);
    s.run(tap.stop(&mut model, &s)).unwrap();
    assert_eq!(model.active(), None);
    let mut advanced = model.config();
    advanced.caps.bits = Features::CHANNEL.0 | Features::FIXED.0;
    let mut model = Model::new(advanced);
    s.run(tap.start(&mut model, &s)).unwrap();
    assert_eq!(tap.profile().unwrap().rate, current.rate);
    s.run(tap.change(&mut model, &s, Change::Channel(channel)))
        .unwrap();
    s.run(tap.change(&mut model, &s, Change::Rate(profile(1).rate)))
        .unwrap();
    assert_eq!(tap.profile().unwrap().channel, channel);
    assert_eq!(model.active(), tap.binding().zip(tap.profile()));
}
#[test]
fn linux_retry_budget_only_for_definitive_rejection() {
    for failures in 0..=6 {
        let mut model = Model::default();
        let mut tap = new();
        let s = Sim::new(FlatRegs::new(0), DMA_BASE);
        for _ in 0..failures {
            model.inject(Inject::Reject(-16, true));
        }
        let before = s.now();
        let result = s.run(tap.start(&mut model, &s));
        assert_eq!(s.now().since(before), ms(400 * failures.min(5)));
        let count = model.requests().len();
        if failures == 6 {
            assert_eq!(count, 6);
            assert_eq!(result, Err(Fault::Rejected(-16).into()));
            assert_eq!(tap.state(), State::Stopped);
        } else {
            result.unwrap();
            assert_eq!(count, failures as usize + 1);
            assert_eq!(tap.state(), State::Up);
        }
    }
}
#[test]
fn cancelled_backoff_can_finish_or_be_stopped() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut model = Model::default();
    let mut tap = new();
    for stop in [true, false] {
        model.inject(Inject::Reject(-1, true));
        let before = s.now();
        assert_eq!(s.run_within(ms(100), tap.start(&mut model, &s)), None);
        assert_eq!(tap.state(), State::Backoff);
        assert_eq!(model.pending(), None);
        if stop {
            s.run(tap.stop(&mut model, &s)).unwrap();
            assert_eq!(model.requests().len(), 1);
        } else {
            s.run(tap.resume(&mut model, &s)).unwrap();
            assert_eq!(s.now().since(before), ms(400));
        }
    }
    assert_eq!(tap.state(), State::Up);
}
#[test]
fn delayed_or_lost_reply_does_not_duplicate_commands() {
    let mut model = Model::new(ModelConfig {
        latency: ms(3),
        ..ModelConfig::default()
    });
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut tap = new();
    assert_eq!(s.run_within(ms(1), tap.start(&mut model, &s)), None);
    assert_eq!(tap.state(), State::Opening);
    assert_eq!(tap.pending(), model.pending());
    assert!(model.active().is_some());
    assert_eq!(
        s.run(tap.resume(&mut Model::default(), &s)),
        Err(Invalid::Binding.into())
    );
    assert_eq!(s.run(tap.stop(&mut model, &s)), Err(Invalid::State.into()));
    s.run(tap.resume(&mut model, &s)).unwrap();
    model.inject(Inject::After(Kind::Timeout));
    let result = s.run(tap.change(&mut model, &s, update()));
    assert_eq!(result, Err(Fault::Provider(Kind::Timeout).into()));
    assert_eq!(tap.state(), State::Changing);
    assert!(tap.profile().is_none());
    s.run(tap.resume(&mut model, &s)).unwrap();
    assert_eq!(s.run_within(ms(1), tap.stop(&mut model, &s)), None);
    assert_eq!(tap.state(), State::Closing);
    assert_eq!(model.active(), None);
    s.run(tap.stop(&mut model, &s)).unwrap();
    assert!(matches!(
        model.requests(),
        [Request::Open(_), Request::Update(..), Request::Close(_)]
    ));
}
#[test]
fn protocol_violation_requires_reset() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut model = Model::default();
    let mut tap = new();
    model.inject(Inject::Before(Kind::Device));
    assert!(s.run(tap.start(&mut model, &s)).is_err());
    assert_eq!(tap.state(), State::New);
    model.inject(Inject::Protocol);
    assert_eq!(
        s.run(tap.start(&mut model, &s)),
        Err(Fault::Protocol.into())
    );
    assert_eq!(tap.state(), State::Failed);
    assert!(s.run(tap.stop(&mut model, &s)).is_err());
    model.reset();
    tap.after_reset(&s);
    s.run(tap.start(&mut model, &s)).unwrap();
    assert_eq!(tap.state(), State::Up);
}
#[test]
fn removal_at_every_provider_call() {
    for step in 0..3 {
        let s = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut m = Model::default();
        let mut tap = new();
        let result = s.run(async {
            if step == 0 {
                m.inject(Inject::Gone);
            }
            tap.start(&mut m, &s).await?;
            if step == 1 {
                m.inject(Inject::Gone);
            }
            tap.change(&mut m, &s, update()).await?;
            if step == 2 {
                m.inject(Inject::Gone);
            }
            tap.stop(&mut m, &s).await
        });
        assert_eq!(result, Err(Error::Gone));
        assert_eq!(m.requests().len(), step + 1);
        assert_eq!(s.run(tap.resume(&mut m, &s)), Err(Error::Gone));
        assert_eq!(m.requests().len(), step + 1);
        tap.after_reset(&s);
        assert_eq!(tap.state(), State::Stopped);
    }
}
fn measure(f: impl Future + Send) {
    assert_send(&f);
    println!("{}", size_of_val(&f));
    drop(f);
}
#[test]
fn send_futures() {
    let mut tap = new();
    let mut m = Model::default();
    measure(tap.start(&mut m, &NopHal));
    measure(tap.resume(&mut m, &NopHal));
    measure(tap.change(&mut m, &NopHal, update()));
    measure(tap.stop(&mut m, &NopHal));
}
proptest! {
    #[test]
    fn rate_bounds(streams in any::<u8>(),mcs in any::<u8>(),guard in 0u8..5,width in 0usize..6){
        let rate=Fixed{preamble:Preamble::Ht,streams,mcs,guard:[Guard::Auto,Guard::Short,Guard::Ns800,Guard::Ns1600,Guard::Ns3200][usize::from(guard)],width:[Width::Mhz20,Width::Mhz40,Width::Mhz80,Width::Mhz160,Width::Mhz80P80,Width::Mhz320][width]};
        prop_assert_eq!(rate.validate().is_ok(),width<2&&guard<=2&&mcs<32&&streams==1+(mcs>>3));
        let vht=Fixed{preamble:Preamble::Vht,..rate};
        prop_assert_eq!(vht.validate().is_ok(),width<4&&guard<=2&&mcs<=9&&(1..=8).contains(&streams));
        let he=Fixed{preamble:Preamble::He,..rate};
        prop_assert_eq!(he.validate().is_ok(),width<4&&guard!=1&&mcs<=11&&(1..=8).contains(&streams));
    }
}
