//! Coupled AUX PCM interfaces, shared serial clocks and cancellation.
mod common;
use common::{Memory, config, iface, sim};
use hw::time::{ms, us};
use proptest::prelude::*;
use q6::{
    Direction::{Capture, Playback},
    Layout,
    afe::{
        self, Aux, Pcm,
        spdif::{Mode, Setup, Status},
    },
};
use q6audio::{
    Config, DeviceState, Error, Fault, FrontEnd, Invalid, Result, Spdif,
    auxiliary::{Controller, Plan, Source, State},
    serial::{self, BitClocks},
};
use q6audio_model::{Fault as Inject, Port};
use serial_audio::{Idle, Link, Sync, Timing};

const CLOCK: u32 = 0x0001_00fc;
const SET: u32 = 0x0001_00fa;
const START: u32 = afe::AFE_PORT_CMD_DEVICE_START;
const STOP: u32 = afe::AFE_PORT_CMD_DEVICE_STOP;
const REJECT: Error = Error::Device(Fault::Status(12));
const BUSY: Error = Error::Invalid(Invalid::Busy);
const PAIRS: [Aux; 6] = [
    Aux::Primary,
    Aux::Secondary,
    Aux::Tertiary,
    Aux::Quaternary,
    Aux::Quinary,
    Aux::Senary,
];
fn pins() -> Pcm {
    Pcm {
        aux: false,
        internal: true,
        frame: 3,
        quantization: 2,
        drive: true,
        slots: [3, 0, 0, 0],
    }
}
fn plan(source: Source) -> Plan {
    let p = Pcm {
        internal: source != Source::External,
        ..pins()
    };
    Plan::new(16_000, p, source).unwrap()
}
#[test]
fn pin_contract_and_active_slot() {
    for source in [Source::Internal, Source::Legacy, Source::External] {
        let cfg = plan(source);
        let ep = cfg.endpoint(Timing::DSP_A).unwrap();
        assert_eq!(cfg.pcm().slots, pins().slots);
        assert_eq!(cfg.source(), source);
        assert_eq!(cfg.media().bits, 16);
        assert_eq!(cfg.media().channels, 1);
        assert_eq!(ep.frame.bclk(), 1_024_000);
        assert_eq!(cfg.bclk(), ep.frame.bclk());
        assert_eq!(ep.idle, Idle::Release);
        assert_eq!(ep.tx, 4);
        assert_eq!(ep.rx, 4);
        let mut codec = ep;
        codec.provider = !ep.provider;
        let verified = Link::check(ep, &[codec], false).unwrap();
        assert_eq!(verified.playback, 4);
        assert_eq!(verified.capture, 4);
        assert!(cfg.endpoint(Timing::I2S).is_err());
    }
    let long = Pcm {
        aux: true,
        drive: false,
        ..pins()
    };
    let timing = Timing {
        sync: Sync::Long,
        ..Timing::DSP_B
    };
    let cfg = Plan::new(8000, long, Source::Internal).unwrap();
    assert_eq!(cfg.endpoint(timing).unwrap().idle, Idle::Drive);
    assert!(cfg.endpoint(Timing::DSP_B).is_err());
    let mixed = Plan::new(8000, pins(), Source::External).unwrap();
    assert_eq!(
        mixed.endpoint(Timing::DSP_A),
        Err(Error::Invalid(Invalid::Clock))
    );
    assert!(Plan::new(48_000, pins(), Source::Legacy).is_err());
}
proptest! {
  #[test]
  fn geometry(frame in 0u16..=6,slot in 0u16..=33,q in 0u16..7,wide in any::<bool>()){
    let rate=if wide{16_000}else{8_000};
    let pcm=Pcm{frame,quantization:q,slots:[slot,0,0,0],..pins()};
    let result=Plan::new(rate,pcm,Source::Internal);
    let bits=8u32<<frame;
    prop_assert_eq!(result.is_ok(),frame<=5&&q<=5&&slot!=0&&u32::from(slot)<=bits/16);
    if let Ok(cfg)=result{
       prop_assert_eq!(cfg.bclk(),bits*rate);
       prop_assert_eq!(cfg.endpoint(Timing::DSP_B).unwrap().tx,1<< (slot-1));
    }
  }
}

#[test]
fn first_user_opens_rx_and_tx_and_last_user_stops_both() {
    for (i, pair) in PAIRS.into_iter().enumerate() {
        let s = sim();
        let mut mem = Memory::default();
        let mut parent = mem.start(&s);
        let mut link = Port(&s);
        let mut c = parent.bind(&mut link);
        let mut a = Controller::new(pair);
        let source = if i % 2 == 0 {
            Source::Internal
        } else {
            Source::External
        };
        let cfg = plan(source);
        let (first, second) = if i % 2 == 0 {
            (Capture, Playback)
        } else {
            (Playback, Capture)
        };
        assert_eq!(a.state(), State::Idle);
        assert_eq!(a.pair(), pair);
        s.run(a.start(&s, &mut c, first, cfg)).unwrap();
        assert_eq!(a.plan(), Some(cfg));
        assert!(a.held(first) && !a.held(second));
        assert_eq!(a.clocks(), 3);
        assert_eq!(a.state(), State::Running);
        for d in [Capture, Playback] {
            assert_eq!(a.device(d).state(), DeviceState::Running);
        }
        let id = pair.clock_id(source == Source::External);
        let n = s.with_device(|m, _| {
            assert_eq!(m.clock_votes(id), 2);
            assert_eq!(
                m.clocks[&id],
                if source == Source::Internal {
                    cfg.bclk()
                } else {
                    0
                }
            );
            assert_eq!(m.running.len(), 2);
            for d in [Capture, Playback] {
                assert!(m.running.contains(&pair.port(d).id()));
            }
            m.requests.len()
        });
        assert_eq!(c.channel().owned(), 4);
        assert_eq!(s.run(a.start(&s, &mut c, first, cfg)), Err(BUSY));
        assert_eq!(
            s.run(a.start(
                &s,
                &mut c,
                second,
                Plan::new(8000, cfg.pcm(), source).unwrap()
            )),
            Err(BUSY)
        );
        assert!(s.run(a.stop(&s, &mut c, second)).is_err());
        s.run(a.start(&s, &mut c, second, cfg)).unwrap();
        s.run(a.stop(&s, &mut c, first)).unwrap();
        assert!(!a.held(first) && a.held(second));
        assert_eq!(s.with_device(|m, _| m.requests.len()), n);
        s.run(a.stop(&s, &mut c, second)).unwrap();
        assert_eq!(a.state(), State::Stopped);
        assert_eq!(a.clocks(), 0);
        assert_eq!(a.plan(), None);
        assert_eq!(c.channel().owned(), 0);
        s.with_device(|m, _| {
            let stream = &m.requests[n - 6..];
            assert_eq!(
                stream.iter().map(|r| r.header.opcode).collect::<Vec<_>>(),
                [
                    CLOCK, CLOCK, SET, START, SET, START, STOP, STOP, CLOCK, CLOCK
                ]
            );
            for (index, dir) in [(2, Playback), (4, Capture), (6, Playback), (7, Capture)] {
                assert_eq!(
                    &stream[index].payload[..2],
                    &pair.port(dir).id().to_le_bytes()
                );
            }
            assert!(m.running.is_empty() && m.clocks.is_empty());
            assert_eq!(m.clock_votes(id), 0);
        });
        parent.stop(&s).unwrap();
    }
}

#[test]
fn legacy_ports_have_independent_clock_parameters() {
    for layout in [Layout::Legacy, Layout::Instances] {
        let s = sim();
        let mut mem = Memory::default();
        let mut parent = mem.attach(Config { layout, ..config() });
        let mut link = Port(&s);
        let mut c = parent.bind(&mut link);
        s.run(c.start(&s)).unwrap();
        let pair = Aux::Quaternary;
        let mut a = Controller::new(pair);
        for rate in [8000, 16_000] {
            let cfg = Plan::new(rate, pins(), Source::Legacy).unwrap();
            s.run(a.start(&s, &mut c, Capture, cfg)).unwrap();
            s.with_device(|m, _| {
                assert_eq!(m.legacy_clocks.len(), 2);
                assert!(m.clocks.is_empty());
                for dir in [Capture, Playback] {
                    assert_eq!(m.legacy_clocks[&pair.port(dir).id()], rate * 64);
                }
            });
            s.run(a.stop(&s, &mut c, Capture)).unwrap();
            s.with_device(|m, _| assert!(m.legacy_clocks.is_empty()));
        }
    }
}

#[test]
fn preflight_catches_a_short_port_buffer_before_clock_side_effects() {
    let s = sim();
    let mut scratch = [0; 160];
    let mut queue = [None; 4];
    let mut c = q6audio::Controller::new(config(), &mut scratch, &mut queue).unwrap();
    let mut a = Controller::new(Aux::Primary);
    let mut link = Port(&s);
    let mut client = c.bind(&mut link);
    s.run(client.start(&s)).unwrap();
    let before = s.with_device(|m, _| m.accesses);
    assert_eq!(
        s.run(a.start(&s, &mut client, Capture, plan(Source::Internal))),
        Err(Error::Invalid(Invalid::Request(q6::Error::Short)))
    );
    assert_eq!(s.with_device(|m, _| m.accesses), before);
    assert_eq!(a.state(), State::Idle);
}
const OPEN: [(u32, usize, u32); 6] = [
    (CLOCK, 0, 0),
    (CLOCK, 1, 1),
    (SET, 0, 2),
    (START, 0, 2),
    (SET, 1, 3),
    (START, 1, 3),
];
const CLOSE: [(u32, usize, u32); 4] = [(STOP, 0, 4), (STOP, 1, 3), (CLOCK, 0, 2), (CLOCK, 1, 1)];

#[test]
fn partial_open_retry_or_release() {
    for (op, skip, held) in OPEN {
        for retry in [false, true] {
            let s = sim();
            let mut mem = Memory::default();
            let mut parent = mem.start(&s);
            let mut link = Port(&s);
            let mut c = parent.bind(&mut link);
            let mut a = Controller::new(Aux::Tertiary);
            let cfg = plan(Source::Internal);
            let n = s.with_device(|m, _| {
                m.inject_after(op, skip, Inject::Reject(12));
                m.requests.len()
            });
            assert_eq!(s.run(a.start(&s, &mut c, Capture, cfg)), Err(REJECT));
            assert_eq!(a.state(), State::Opening);
            assert!(a.held(Capture));
            assert_eq!(c.channel().owned(), held);
            assert_eq!(s.run(a.start(&s, &mut c, Playback, cfg)), Err(BUSY));
            assert_eq!(
                s.run(a.start(&s, &mut c, Capture, plan(Source::External))),
                Err(BUSY)
            );
            if retry {
                s.run(a.start(&s, &mut c, Capture, cfg)).unwrap();
                assert_eq!(s.with_device(|m, _| m.requests.len() - n), 7);
            }
            s.run(a.stop(&s, &mut c, Capture)).unwrap();
            assert_eq!(a.state(), State::Stopped);
            assert_eq!(c.channel().owned(), 0);
            s.with_device(|m, _| assert!(m.clocks.is_empty() && m.running.is_empty()));
        }
    }
}

#[test]
fn partial_close_keeps_unreleased_votes() {
    for (op, skip, held) in CLOSE {
        let s = sim();
        let mut mem = Memory::default();
        let mut parent = mem.start(&s);
        let mut link = Port(&s);
        let mut c = parent.bind(&mut link);
        let pair = Aux::Senary;
        let mut a = Controller::new(pair);
        let cfg = plan(Source::Internal);
        s.run(a.start(&s, &mut c, Playback, cfg)).unwrap();
        let n = s.with_device(|m, _| {
            m.inject_after(op, skip, Inject::Reject(12));
            m.requests.len()
        });
        assert_eq!(s.run(a.stop(&s, &mut c, Playback)), Err(REJECT));
        assert_eq!(a.state(), State::Closing);
        assert_eq!(c.channel().owned(), held);
        assert_eq!(a.clocks(), if held == 1 { 2 } else { 3 });
        assert_eq!(s.run(a.start(&s, &mut c, Capture, cfg)), Err(BUSY));
        assert_eq!(
            s.with_device(|m, _| m.clock_votes(pair.clock_id(false))),
            held.min(2)
        );
        s.run(a.stop(&s, &mut c, Playback)).unwrap();
        assert_eq!(s.with_device(|m, _| m.requests.len() - n), 5);
        assert_eq!(c.channel().owned(), 0);
    }
}

#[test]
fn cancellation_during_any_published_step() {
    let closing = CLOSE.map(|(op, skip, n)| (op, skip + if op == CLOCK { 2 } else { 0 }, n));
    for (op, skip, _) in OPEN.into_iter().chain(closing) {
        let s = sim();
        let mut mem = Memory::default();
        let mut parent = mem.start(&s);
        let mut a = Controller::new(Aux::Quinary);
        let mut link = Port(&s);
        s.with_device(|m, _| m.inject_after(op, skip, Inject::Missing));
        let cfg = plan(Source::External);
        assert!(
            s.run_within(us(70), async {
                let mut c = parent.bind(&mut link);
                a.start(&s, &mut c, Playback, cfg).await.unwrap();
                a.stop(&s, &mut c, Playback).await.unwrap();
            })
            .is_none()
        );
        assert_eq!(parent.state(), q6audio::State::Failed);
        assert_eq!(
            a.after_reset(&s, &parent),
            Err(Error::Invalid(Invalid::Peer))
        );
        s.with_device(|m, _| m.reset());
        parent.after_reset(&s).unwrap();
        a.after_reset(&s, &parent).unwrap();
        assert_eq!(a.state(), State::Idle);
        assert_eq!(a.clocks(), 0);
        assert_eq!(a.plan(), None);
        s.run(parent.bind(&mut link).start(&s)).unwrap();
        parent.stop(&s).unwrap();
    }
}

#[test]
fn bit_clock_matches_pin_rate_and_skips_duplicate_changes() {
    let s = sim();
    let mut mem = Memory::default();
    let mut parent = mem.start(&s);
    let mut link = Port(&s);
    let mut c = parent.bind(&mut link);
    for provide in [true, false] {
        let plan = serial::Plan::mi2s(iface().media, 1, provide).unwrap();
        let port = afe::Port::new(0x1016).unwrap();
        let mut clock = BitClocks::serial(port, &plan).unwrap();
        assert!(BitClocks::serial(Aux::Primary.port(Capture), &plan).is_err());
        let n = s.with_device(|m, _| m.requests.len());
        for _ in 0..2 {
            s.run(clock.set(&s, &mut c, true)).unwrap();
        }
        assert_eq!(clock.held(), 1);
        let id = port.serial_clock(!provide).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.clocks[&id], plan.frame().bclk());
            assert_eq!(m.clock_votes(id), 1);
        });
        for _ in 0..2 {
            s.run(clock.set(&s, &mut c, false)).unwrap();
        }
        assert_eq!(clock.held(), 0);
        assert_eq!(s.with_device(|m, _| m.requests.len() - n), 2);
    }
}
#[test]
fn spdif_npl_recovery_and_stale_votes() {
    let s = sim();
    let mut mem = Memory::default();
    let mut parent = mem.start(&s);
    let mut link = Port(&s);
    let mut c = parent.bind(&mut link);
    let port = afe::Port::new(0x5000).unwrap();
    let status = Status::linux([0; 24]);
    let setup = Setup {
        port,
        layout: c.config().layout,
        media: iface().media,
        mode: Mode::Output(&status),
    };
    let mut gate = BitClocks::spdif(&setup, None).unwrap();
    s.with_device(|m, _| m.inject_after(CLOCK, 1, Inject::Reject(12)));
    assert_eq!(s.run(gate.set(&s, &mut c, true)), Err(REJECT));
    assert_eq!(gate.held(), 1);
    assert_eq!(c.channel().owned(), 1);
    s.run(gate.set(&s, &mut c, true)).unwrap();
    assert_eq!(gate.held(), 3);
    assert_eq!(c.channel().owned(), 2);
    s.with_device(|m, _| {
        assert_eq!(m.clocks[&0x500], setup.clock().unwrap());
        assert_eq!(m.clocks[&0x504], m.clocks[&0x500]);
    });
    let mut tx = Spdif::new(port).unwrap();
    s.run(tx.start(&s, &mut c, setup.media, setup.mode))
        .unwrap();
    s.run(tx.stop(&s, &mut c)).unwrap();
    s.with_device(|m, _| m.inject_after(CLOCK, 1, Inject::Reject(12)));
    assert_eq!(s.run(gate.set(&s, &mut c, false)), Err(REJECT));
    assert_eq!(gate.held(), 2);
    assert_eq!(c.channel().owned(), 1);
    assert!(gate.after_reset(&parent).is_err());
    s.with_device(|m, _| m.reset());
    parent.after_reset(&s).unwrap();
    assert_eq!(
        s.run(gate.set(&s, &mut parent.bind(&mut link), false)),
        Err(Error::Invalid(Invalid::State))
    );
    gate.after_reset(&parent).unwrap();
    assert_eq!(gate.held(), 0);
}

#[test]
fn auxiliary_start_requires_actual_clock_votes() {
    let s = sim();
    let mut mem = Memory::default();
    let mut parent = mem.start(&s);
    let mut link = Port(&s);
    let mut c = parent.bind(&mut link);
    let port = Aux::Primary.port(Capture);
    let mut fe = FrontEnd::new(port);
    let plan = plan(Source::Internal);
    s.run(fe.configure(
        &s,
        &mut c,
        afe::Config::linux(
            port,
            Layout::Instances,
            plan.media(),
            afe::Interface::Aux(plan.pcm()),
        ),
    ))
    .unwrap();
    assert_eq!(
        s.run(fe.start(&s, &mut c)),
        Err(Error::Device(Fault::Status(10)))
    );
    let mut wrong = BitClocks::new(afe::Clock::internal(0x200, 48_000));
    s.run(wrong.set(&s, &mut c, true)).unwrap();
    let mut a = Controller::new(Aux::Primary);
    assert_eq!(s.run(a.start(&s, &mut c, Playback, plan)), Err(REJECT));
    s.run(wrong.set(&s, &mut c, false)).unwrap();
    s.run(a.start(&s, &mut c, Playback, plan)).unwrap();
    s.run(a.stop(&s, &mut c, Playback)).unwrap();
}

fn run(at: usize) -> (usize, Result<()>) {
    let s = sim();
    let mut mem = Memory::default();
    let mut parent = mem.attach(config());
    let mut link = Port(&s);
    s.with_device(|m, _| m.vanish_at(at));
    let r = s
        .run_within(ms(100), async {
            let mut c = parent.bind(&mut link);
            c.start(&s).await?;
            let mut a = Controller::new(Aux::Primary);
            for source in [Source::External, Source::Internal, Source::Legacy] {
                a.start(&s, &mut c, Playback, plan(source)).await?;
                a.start(&s, &mut c, Capture, plan(source)).await?;
                a.stop(&s, &mut c, Playback).await?;
                a.stop(&s, &mut c, Capture).await?;
            }
            parent.stop(&s)
        })
        .unwrap();
    (s.with_device(|m, _| m.accesses), r)
}
#[test]
fn removal() {
    let (count, r) = run(usize::MAX);
    r.unwrap();
    println!("{count} AUX PCM packet accesses");
    for at in 1..=count {
        assert_eq!(run(at), (at, Err(Error::Gone)));
    }
}
