//! Per-path configuration and concurrent audio reservations.
mod common;
use btfm_slim::{Controller, Dai, Interrupts, Invalid, Params, Port, State, Variant, regs};
use common::*;
use hw::time::ms;
use proptest::prelude::*;
use slimbus::{Action, Data, Flow, Transport};
use slimbus_model::Event;

#[test]
fn identity_routes_and_format_checks() {
    for soc in [0x4001_0310, 0x4001_0320, 0x4001_4320] {
        assert_eq!(Variant::for_soc(soc), Variant::Cherokee3);
    }
    assert_eq!(Variant::for_soc(0x4001_0224), Variant::Standard);
    assert_eq!(Variant::for_soc(0x4002_0140), Variant::Apache);
    let mut cfg = config(Variant::Standard);
    cfg.addresses.ifd = cfg.addresses.pgd;
    assert!(matches!(Controller::new(cfg),Err(e) if e==Invalid::Address.into()));
    cfg.addresses = FUNCTIONS;
    cfg.channels.tx[1] = cfg.channels.rx[0];
    assert!(matches!(Controller::new(cfg),Err(e) if e==Invalid::Channel.into()));
    assert_eq!(CHANNELS.for_dai(Dai::ScoTx), [205]);
    assert_eq!(CHANNELS.for_dai(Dai::SplitA2dpRx), [178]);
    assert_eq!(CHANNELS.for_dai(Dai::FmTx), [206, 207]);
    assert_eq!(
        Variant::Cherokee3.ports(Dai::FmTx),
        [Port::CherokeeOne, Port::CherokeeTwo]
    );
    let (s, mut m, mut c) = up(Variant::Standard);
    let binding = c.binding().unwrap();
    assert_eq!((binding.pgd, binding.ifd), (pgd(), ifd()));
    assert_eq!(
        (
            binding.revision.major,
            binding.revision.minor,
            binding.revision.step
        ),
        (2, 1, 4)
    );
    let n = m.bus.events.len();
    for p in [
        Params::new(Dai::FmTx, 44_100),
        Params::new(Dai::SplitA2dpRx, 96_000),
        Params::new(Dai::ScoTx, 32_000),
        Params {
            feedback: true,
            ..RX
        },
    ] {
        assert_eq!(s.run(c.open(&mut m, &s, p)), Err(Invalid::Format.into()));
    }
    assert_eq!(m.bus.events.len(), n);
}
#[test]
fn fm_grouping_precedes_connections() {
    for (variant, pair, masks) in [
        (Variant::Standard, [1, 2], [6, 6]),
        (Variant::Cherokee3, [5, 4], [32, 16]),
    ] {
        let (s, mut m, mut c) = up(variant);
        m.bus.events.clear();
        s.run(c.open(&mut m, &s, FM)).unwrap();
        for (i, port) in pair.into_iter().enumerate() {
            let n = u16::from(port);
            assert_eq!(m.register(0x900 + 4 * n), masks[i]);
            assert_eq!(m.register(0x9f0 + n), 3);
            assert_eq!(m.register(0x850 + n), 17);
            assert_eq!(m.bus.port(pgd(), port), Some((Flow::Source, 206 + i as u8)));
            let start = i * 4;
            for event in &m.bus.events[start..start + 3] {
                assert!(matches!(event,Event::Transfer(address,_,_,_) if *address==ifd()));
            }
            assert!(matches!(m.bus.events[start+3],Event::Connect(link,_) if link.number==port));
        }
        assert!(
            matches!(&m.bus.events[8],Event::Define(_,channels,schedule,true) if channels==&[206,207]&&schedule.format().data==Data::Undefined)
        );
        assert_eq!(m.bus.used(), 96);
        assert_eq!(s.run(c.open(&mut m, &s, FM)), Err(Invalid::State.into()));
        s.run(c.close(&mut m, &s, Dai::FmTx)).unwrap();
        for port in pair {
            assert_eq!(m.register(0x850 + u16::from(port)), 16);
        }
        assert_eq!(m.bus.used(), 0);
    }
}
#[test]
fn all_voice_rates_and_fractional_disconnect_order() {
    for rate in [8000, 16_000, 44_100, 48_000, 88_200, 96_000] {
        for dai in [Dai::ScoTx, Dai::ScoA2dpRx] {
            let (s, mut m, mut c) = up(Variant::Cherokee3);
            let p = Params::new(dai, rate);
            s.run(c.open(&mut m, &s, p)).unwrap();
            let channel = CHANNELS.for_dai(dai)[0];
            let sched = m.bus.channel(pgd(), channel).unwrap().schedule;
            let fractional = matches!(rate, 44_100 | 88_200);
            let playback = dai == Dai::ScoA2dpRx;
            assert_eq!(
                sched.transport(),
                match (fractional, playback) {
                    (false, _) => Transport::Iso,
                    (true, true) => Transport::Pushed,
                    (true, false) => Transport::Pulled,
                }
            );
            if playback {
                assert_eq!(m.register(regs::RX_CFG), 23);
                assert_eq!(m.register(regs::RX_MULTI), u8::from(!fractional));
            } else {
                assert_eq!(m.register(regs::TX_CFG), 3);
                assert_eq!(m.register(regs::TX_MULTI), 1);
                assert_eq!(m.register(regs::TX_RECOVERY), 3);
            }
            m.bus.events.clear();
            s.run(c.close(&mut m, &s, dai)).unwrap();
            let first = &m.bus.events[0];
            assert_eq!(
                matches!(first, Event::Disconnect(_)),
                fractional && playback
            );
            assert_eq!(
                matches!(first, Event::Manage(_, _, Action::Remove)),
                !(fractional && playback)
            );
            // The channel takes its port along. A request for that would
            // shut the port until the radio is reset.
            let mut events = m.bus.events.iter();
            assert_eq!(
                events.any(|e| matches!(e, Event::Disconnect(_))),
                fractional && playback
            );
            assert_eq!(m.bus.used(), 0);
        }
    }
}
#[test]
fn suspend_preserves_manually_paused_channels() {
    let (s, mut m, mut c) = up(Variant::Cherokee3);
    for p in [FM, RX, TX, SPLIT] {
        s.run(c.open(&mut m, &s, p)).unwrap();
    }
    assert_eq!(m.register(regs::RX_CFG + 1), 23);
    assert_eq!(m.register(regs::RX_MULTI + 4), 2);
    let cost = m.bus.used();
    s.run(c.pause(&mut m, &s, Dai::ScoTx)).unwrap();
    s.run(c.suspend(&mut m, &s)).unwrap();
    assert_eq!(c.state(), State::Suspended);
    assert_eq!(m.bus.used(), cost);
    for dai in Dai::ALL {
        for &n in CHANNELS.for_dai(dai) {
            assert!(!m.bus.channel(pgd(), n).unwrap().active);
        }
    }
    s.run(c.wake(&mut m, &s)).unwrap();
    for dai in Dai::ALL {
        let (p, state) = c.path(dai).unwrap();
        assert_eq!(p.dai, dai);
        let active = dai != Dai::ScoTx;
        assert_eq!(state == slimbus::State::Active, active);
        for &n in CHANNELS.for_dai(dai) {
            assert_eq!(m.bus.channel(pgd(), n).unwrap().active, active);
        }
    }
    s.run(c.resume(&mut m, &s, Dai::ScoTx)).unwrap();
    s.run(c.stop(&mut m, &s)).unwrap();
    assert_eq!(m.bus.used(), 0);
    assert_eq!(c.state(), State::Stopped);
    for dai in Dai::ALL {
        for &port in Variant::Cherokee3.ports(dai) {
            assert!(!m.enabled(port));
        }
    }
}
#[test]
fn apache_reopen_delay_is_paid_once() {
    let (s, mut m, mut c) = up(Variant::Apache);
    let start = s.now();
    s.run(c.open(&mut m, &s, RX)).unwrap();
    s.run(c.close(&mut m, &s, RX.dai)).unwrap();
    s.run(c.open(&mut m, &s, SPLIT)).unwrap();
    assert_eq!(s.now(), start);
    s.run(c.open(&mut m, &s, Params::FEEDBACK)).unwrap();
    assert_eq!(s.now().since(start), ms(4));
    s.run(c.open(&mut m, &s, RX)).unwrap();
    assert_eq!(s.now().since(start), ms(4));
    s.run(c.close(&mut m, &s, RX.dai)).unwrap();
    s.run(c.open(&mut m, &s, RX)).unwrap();
    assert_eq!(s.now().since(start), ms(8));
    s.run(c.stop(&mut m, &s)).unwrap();
}
#[test]
fn port_status_and_w1c_leave_new_events_pending() {
    let (s, mut m, c) = up(Variant::Standard);
    let initial = Interrupts {
        interface: 5,
        framer: 0x80,
        pgd: 3,
        rx: 0x0202,
        tx: 0x0105,
    };
    let next = Interrupts {
        interface: 8,
        framer: 4,
        pgd: 8,
        rx: 1,
        tx: 2,
    };
    m.raise(initial);
    let pending = s.run(c.interrupts(&mut m, &s)).unwrap();
    assert_eq!(pending, initial);
    assert!(pending.pending(Port::SplitRx));
    assert!(pending.pending(Port::ScoTx));
    assert!(!pending.pending(Port::ScoRx));
    m.raise(next);
    s.run(c.acknowledge(&mut m, &s, pending)).unwrap();
    assert_eq!(s.run(c.interrupts(&mut m, &s)), Ok(next));
    m.bus.device_mut(ifd()).unwrap().values.insert(0x895, 0xb7);
    assert_eq!(
        s.run(c.port_status(&mut m, &s, Port::CherokeeOne)),
        Ok(0xb7)
    );
}

proptest! {
    #[test]
    fn shared_ids(ids in any::<[u8;5]>()){
        let [r0,r1,t0,t1,t2]=ids;
        let map=btfm_slim::Channels{rx:[r0,r1],tx:[t0,t1,t2]};
        let unique=ids.into_iter().collect::<std::collections::BTreeSet<_>>();
        prop_assert_eq!(map.validate().is_ok(),unique.len()==5&&ids.iter().all(|&n|n>=128));
    }
    #[test]
    fn accepted_rates(dai in 0usize..4,rate in prop_oneof![0u32..120_000,prop::sample::select(vec![8000,16_000,44_100,48_000,88_200,96_000])]){
        let path=Dai::ALL[dai];
        let p=Params::new(path,rate);
        let allowed=if matches!(path,Dai::FmTx|Dai::SplitA2dpRx){rate==48_000}else{matches!(rate,8000|16_000|44_100|48_000|88_200|96_000)};
        prop_assert_eq!(p.format().is_ok(),allowed);
    }
}
