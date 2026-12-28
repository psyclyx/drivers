//! Reset, streams and recovery.
mod common;
use btfm_swr::{
    Change, Codec, Config, Controller, Dai, Error, Fault, Invalid, Params, State, Unsupported,
    Variant, Wait,
};
use btfm_swr_model::{Fault as Inject, ModelConfig, Radio};
use common::*;
use hw::time::ms;
use proptest::prelude::*;

fn open(s: &Host, b: &mut Radio, c: &mut Controller, dai: Dai, p: Params) -> Result<(), Error> {
    let paths = planned(c, Change::Open(dai, p));
    go(s, c.open(b, s, dai, p, schedule(&paths)))
}
fn close(s: &Host, b: &mut Radio, c: &mut Controller, dai: Dai) -> Result<(), Error> {
    let paths = planned(c, Change::Close(dai));
    go(s, c.close(b, s, dai, schedule(&paths)))
}

#[test]
fn soc_ids_select_the_layout() {
    for soc in [0x4020_0100, 0x4020_0105, 0x4020_0200] {
        assert_eq!(Variant::for_soc(soc), Some(Variant::Evros));
    }
    for soc in [0x4021_0100, 0x4021_0200, 0x4026_2100, 0x4029_2100] {
        assert_eq!(Variant::for_soc(soc), Some(Variant::Ganges));
    }
    assert_eq!(Variant::for_soc(0x4017_0200), None);
    let ports = |v: Variant| Dai::ALL.map(|d| v.port(d).map(soundwire::Port::get));
    assert_eq!(
        ports(Variant::Evros),
        [Some(5), Some(3), Some(1), Some(2), Some(4)]
    );
    assert_eq!(
        ports(Variant::Ganges),
        [None, Some(4), Some(1), Some(2), Some(5)]
    );
    assert_eq!(Variant::Ganges.id().part, 0x802);
}
#[test]
fn reset_then_bind_at_the_new_number() {
    let (s, mut b, mut c) = world(Variant::Ganges);
    let t = s.now();
    go(&s, c.reset(&mut b, &s, number(1))).unwrap();
    assert_eq!(s.now().since(t), ms(30));
    assert_eq!((c.state(), b.resets), (State::Enumerating, 1));
    // Three failed looks, two milliseconds apart.
    go(&s, c.bind(&mut b, &s, number(3))).unwrap();
    assert_eq!(s.now().since(t), ms(34));
    assert_eq!(c.state(), State::Ready);
}
#[test]
fn a_missing_or_wrong_device_is_refused() {
    let (s, mut b, mut c) = world(Variant::Ganges);
    assert!(matches!(
        go(&s, c.reset(&mut b, &s, number(2))),
        Err(Error::Timeout {
            waiting_for: Wait::Attach,
            ..
        })
    ));
    let mut other = Radio::new(ModelConfig::new(Variant::Evros.id()));
    assert_eq!(
        go(&s, c.reset(&mut other, &s, number(1))),
        Err(Error::Device(Fault::Identity))
    );
    assert_eq!((b.resets, other.resets), (0, 0));
    b.inject(Inject::Lost);
    go(&s, c.reset(&mut b, &s, number(1))).unwrap();
    assert!(go(&s, c.bind(&mut b, &s, number(3))).is_err());
    assert_eq!(c.state(), State::Enumerating);
}
#[test]
fn music_with_a_return_channel() {
    let (s, mut b, mut c) = bound(Variant::Ganges);
    let ldac = Params {
        codec: Codec::Double,
        ..MONO
    };
    let request = c.requests(Change::Open(Dai::Playback, ldac)).unwrap();
    let rates: Vec<_> = request.map(|r| (r.target, r.rate, r.prepare)).collect();
    assert_eq!(rates, [(0x65, 96_000, false)]);
    open(&s, &mut b, &mut c, Dai::Playback, ldac).unwrap();
    open(&s, &mut b, &mut c, Dai::Capture, MONO).unwrap();
    let port = |d| Variant::Ganges.port(d).unwrap();
    assert_eq!(b.channels(port(Dai::Playback)), 1);
    assert_eq!(b.channels(port(Dai::Capture)), 1);
    assert_eq!(c.stream(Dai::Playback), Some(ldac));
    let t = s.now();
    close(&s, &mut b, &mut c, Dai::Playback).unwrap();
    assert_eq!(s.now(), t);
    assert_eq!(b.channels(port(Dai::Playback)), 0);
    assert_eq!(b.channels(port(Dai::Capture)), 1);
    close(&s, &mut b, &mut c, Dai::Capture).unwrap();
    assert_eq!(s.now().since(t), ms(200));
    assert_eq!(c.state(), State::Detached);
    // The next session needs a reset first.
    assert_eq!(
        open(&s, &mut b, &mut c, Dai::Capture, MONO),
        Err(Error::Invalid(Invalid::State))
    );
    go(&s, c.reset(&mut b, &s, number(3))).unwrap();
    go(&s, c.bind(&mut b, &s, number(3))).unwrap();
    open(&s, &mut b, &mut c, Dai::Capture, MONO).unwrap();
}
#[test]
fn fm_is_stereo_on_evros_only() {
    let stereo = Params {
        channels: 2,
        ..MONO
    };
    let (s, mut b, mut c) = bound(Variant::Evros);
    open(&s, &mut b, &mut c, Dai::Fm, stereo).unwrap();
    assert_eq!(b.channels(Variant::Evros.port(Dai::Fm).unwrap()), 3);
    assert_eq!(
        open(&s, &mut b, &mut c, Dai::Playback, stereo),
        Err(Error::Invalid(Invalid::Format))
    );
    let (s, mut b, mut c) = bound(Variant::Ganges);
    assert_eq!(
        open(&s, &mut b, &mut c, Dai::Fm, stereo),
        Err(Error::Unsupported(Unsupported::Port))
    );
}
#[test]
fn a_schedule_must_match_the_request() {
    let (s, mut b, mut c) = bound(Variant::Ganges);
    let bad = Err(Error::Invalid(Invalid::Schedule));
    let r = go(&s, c.open(&mut b, &s, Dai::Playback, MONO, schedule(&[])));
    assert_eq!(r, bad);
    let mut paths = planned(&c, Change::Open(Dai::Playback, MONO));
    // Another device may share the link.
    let mut other = paths[0];
    other.device = number(5);
    other.manager.port = soundwire::Port::new(8).unwrap();
    paths.push(other);
    let r = go(&s, c.close(&mut b, &s, Dai::Playback, schedule(&paths)));
    assert_eq!(r, Err(Error::Invalid(Invalid::Stream)));
    paths[1].device = number(3);
    paths[1].peripheral.port = soundwire::Port::new(9).unwrap();
    let r = go(
        &s,
        c.open(&mut b, &s, Dai::Playback, MONO, schedule(&paths)),
    );
    assert_eq!(r, bad);
    assert_eq!((c.state(), b.schedules), (State::Ready, 0));
}
#[test]
fn a_failed_change_must_be_closed() {
    for fault in [Inject::Late, Inject::Refuse] {
        let (s, mut b, mut c) = bound(Variant::Ganges);
        open(&s, &mut b, &mut c, Dai::Capture, MONO).unwrap();
        b.inject(fault);
        assert!(matches!(
            open(&s, &mut b, &mut c, Dai::Playback, MONO),
            Err(Error::Device(Fault::Bus(_)))
        ));
        assert_eq!(c.pending(), Some(Dai::Playback));
        let pending = Err(Error::Invalid(Invalid::Pending));
        assert_eq!(open(&s, &mut b, &mut c, Dai::Playback2, MONO), pending);
        assert_eq!(close(&s, &mut b, &mut c, Dai::Capture), pending);
        close(&s, &mut b, &mut c, Dai::Playback).unwrap();
        assert_eq!(c.pending(), None);
        assert_eq!(b.channels(Variant::Ganges.port(Dai::Playback).unwrap()), 0);
        // A failed stop can only be repeated.
        b.inject(fault);
        assert!(go(&s, c.stop(&mut b, &s, schedule(&[]))).is_err());
        assert_eq!(close(&s, &mut b, &mut c, Dai::Capture), pending);
        go(&s, c.stop(&mut b, &s, schedule(&[]))).unwrap();
        assert_eq!(c.state(), State::Detached);
        assert_eq!(b.channels(Variant::Ganges.port(Dai::Capture).unwrap()), 0);
    }
}
#[test]
fn an_interrupted_settle_is_made_up() {
    let (s, mut b, mut c) = bound(Variant::Ganges);
    open(&s, &mut b, &mut c, Dai::Capture, MONO).unwrap();
    assert!(
        s.run_within(ms(5), c.stop(&mut b, &s, schedule(&[])))
            .is_none()
    );
    let t = s.now();
    go(&s, c.reset(&mut b, &s, number(3))).unwrap();
    assert_eq!(s.now().since(t), ms(230));
}
#[test]
fn a_reassigned_number_stops_everything() {
    let (s, mut b, mut c) = bound(Variant::Ganges);
    open(&s, &mut b, &mut c, Dai::Capture, MONO).unwrap();
    // Somebody else resets the radio.
    let client = soundwire::Client(number(3));
    let reset = client.write(&mut b, &s, soundwire::wire::CONTROL, 0x80);
    go(&s, reset).unwrap();
    for _ in 0..3 {
        let _ = go(&s, client.read(&mut b, &s, 0x50));
    }
    assert_eq!(
        close(&s, &mut b, &mut c, Dai::Capture),
        Err(Error::Invalid(Invalid::Stale))
    );
    c.detached(&s);
    assert_eq!((c.state(), c.stream(Dai::Capture)), (State::Detached, None));
}
#[test]
fn removal_at_every_command() {
    let run = |k: Option<usize>| {
        let (s, mut b, mut c) = world(Variant::Ganges);
        b.link.cfg.remove = k;
        let r = (|| {
            go(&s, c.reset(&mut b, &s, number(1)))?;
            go(&s, c.bind(&mut b, &s, number(3)))?;
            open(&s, &mut b, &mut c, Dai::Playback, MONO)?;
            open(&s, &mut b, &mut c, Dai::Capture, MONO)?;
            close(&s, &mut b, &mut c, Dai::Playback)?;
            go(&s, c.stop(&mut b, &s, schedule(&[])))
        })();
        (r, b.link.commands.len())
    };
    let (r, total) = run(None);
    r.unwrap();
    println!("{total} commands");
    for k in 0..total {
        assert_eq!(run(Some(k)).0, Err(Error::Gone), "k={k}");
    }
}

fn dais() -> impl Strategy<Value = Dai> {
    (0usize..5).prop_map(|i| Dai::ALL[i])
}
proptest! {
    /// Hardware channels always equal the recorded streams.
    #[test]
    fn channels_follow_the_record(ops in prop::collection::vec((any::<bool>(), dais()), 1..24)) {
        let v = Variant::Evros;
        let (s, mut b, mut c) = bound(v);
        for (on, dai) in ops {
            if c.state() == State::Detached {
                go(&s, c.reset(&mut b, &s, number(3))).unwrap();
                go(&s, c.bind(&mut b, &s, number(3))).unwrap();
            }
            let had = c.stream(dai).is_some();
            let r = if on {
                open(&s, &mut b, &mut c, dai, MONO)
            } else {
                close(&s, &mut b, &mut c, dai)
            };
            prop_assert_eq!(r.is_ok(), had != on);
            for d in Dai::ALL {
                let channels = b.channels(v.port(d).unwrap());
                prop_assert_eq!(channels != 0, c.stream(d).is_some());
            }
        }
    }
    /// Only listed rates pass, and the codec rule keeps them legal.
    #[test]
    fn formats(hz in prop_oneof![Just(44_100u32), Just(48_000), any::<u32>()], channels in 0u8..4) {
        let p = Params { hz, channels, codec: Codec::Double };
        if p.check(Dai::Playback).is_ok() {
            prop_assert_eq!(channels, 1);
            prop_assert!((8_000..=192_000).contains(&p.codec.link_rate(hz)));
        }
        prop_assert!(p.check(Dai::Fm).is_err());
    }
}
#[test]
fn defaults_match_the_vendor_driver() {
    assert_eq!(Config::LINUX.attach, hw::Bound::new(ms(30), ms(2)));
    assert_eq!(Dai::ALL.map(Dai::interface), [1, 1, 1, 2, 2]);
}
