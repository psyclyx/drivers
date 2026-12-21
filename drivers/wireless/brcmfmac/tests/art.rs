//! Real Wondertap and ART command, DMA, event and power ownership.
mod common;
#[path = "common/group.rs"]
mod group;
use brcmfmac::{
    Buffer, Completion, Control, Device, Error, Fault, Flow, FlowState, Invalid, Poll, Ring, Slot,
    TxTags, Unsupported, Wait, Wake,
    device::station::art::{Art, Config, State, Timeouts},
    wire::wl::{
        Country,
        art::{self, Notice},
        event::Mask,
    },
};
use brcmfmac_model::{ModelConfig, Station};
use common::*;
use hw::{
    Bound, DmaBuffer, Kind,
    time::{ms, us},
};
use wlan::{Channel, Definition, Width};
use wondertap::{
    Change, Controller, Features, Fixed, Fragment, Guard, Preamble, Profile, Provider, Receiver,
    Reply, Request,
};
const TAGS: TxTags = TxTags::ART.with(TxTags::CHECKSUM);
const COUNTRY: Country = Country {
    abbreviation: *b"ZZ",
    code: *b"ZY",
    revision: 3,
};
const RESTORE: Country = Country {
    abbreviation: *b"XY",
    code: *b"XX",
    revision: 1,
};
fn profile(adaptive: bool) -> Profile {
    Profile {
        country: COUNTRY.abbreviation,
        mac: KEY.source,
        bssid: eth::MacAddr([2, 5, 4, 3, 2, 1]),
        channel: Definition::single(Channel::from_mhz(5180).unwrap()).unwrap(),
        rate: Fixed {
            preamble: Preamble::He,
            width: Width::Mhz20,
            guard: Guard::Auto,
            streams: 2,
            mcs: 11,
        },
        features: if adaptive {
            Features::AMSDU | Features::RATE_ADAPTATION
        } else {
            Features::AMSDU
        },
    }
}
fn tap(adaptive: bool) -> Controller {
    Controller::new(wondertap::Config::linux(profile(adaptive))).unwrap()
}
fn art(version: u16) -> Art {
    Art::new(Config {
        version,
        country: COUNTRY,
        restore: RESTORE,
        timeouts: Timeouts {
            interface: Bound::new(us(70), us(10)),
        },
    })
    .unwrap()
}
fn notify(events: &[D]) -> impl FnMut(Completion) -> Option<Notice> + '_ {
    group::notify(events, Notice::parse)
}
struct Fixture<'a> {
    s: S,
    radio: Radio<'a>,
    control: Control<D>,
    events: [D; 4],
}
fn fixture<'a>(flows: &'a mut [Flow], slots: &'a mut [Slot], tags: TxTags) -> Fixture<'a> {
    let (s, ctrl, _) = booted(ModelConfig {
        flags2: 0x0060_0000,
        tags: 10,
        ..ModelConfig::default()
    });
    let mut radio = Device::new(ctrl, s.alloc(4096, 128), flows, slots);
    radio
        .start_extended(&s, DEPTHS, Wake::InBand, tags)
        .unwrap();
    s.with_device(|m, _| {
        m.station = Some(Station::new([2, 9, 8, 7, 6, 5], vec![]));
    });
    let mut control = Control::new(s.alloc(256, 128), s.alloc(256, 128));
    {
        let mut session = control.session(&mut radio, &s, 0, |_| panic!());
        s.run(session.country(RESTORE)).unwrap();
        s.run(session.events(Mask::station(), true)).unwrap();
        s.run(session.up(true)).unwrap();
    }
    let events = core::array::from_fn(|i| {
        let event = s.alloc(128, 128);
        event.sync_for_device(0, 128);
        radio
            .post(&s, Buffer::Event, segment(&event), i as u64)
            .unwrap();
        event
    });
    Fixture {
        s,
        radio,
        control,
        events,
    }
}
fn station<T>(s: &S, f: impl FnOnce(&mut Station) -> T) -> T {
    s.with_device(|m, _| f(m.station.as_mut().unwrap()))
}
fn country(station: &Station) -> Vec<u8> {
    station.values[&(0, "country".to_owned())].clone()
}
fn drained(s: &S, radio: &Radio<'_>, adapter: &Art) {
    station(s, |st| {
        assert_eq!(st.interfaces.len(), 0);
        assert!(st.art.is_none());
        assert_eq!(country(st), RESTORE.encode());
    });
    assert_eq!(adapter.state(), State::Stopped);
    assert_eq!(radio.art_binding(), None);
}
#[test]
fn adaptive_open_update_close_on_v2_and_v3_interfaces() {
    for version in [2, 3] {
        let mut slots = [Slot::EMPTY; 12];
        let mut flows = [Flow::EMPTY; 2];
        let Fixture {
            s,
            mut radio,
            mut control,
            events,
        } = fixture(&mut flows, &mut slots, TAGS);
        let (mut owner, mut adapter) = (tap(true), art(version));
        s.run(owner.start(
            &mut adapter.port(&mut radio, &mut control, notify(&events)),
            &s,
        ))
        .unwrap();
        assert_eq!(adapter.state(), State::Active);
        assert_eq!(owner.binding(), radio.art_binding());
        let binding = owner.binding().unwrap();
        assert_eq!(binding.interface, 1);
        station(&s, |st| {
            let a = st.art.unwrap();
            assert_eq!(a.mac, KEY.source.0);
            assert_eq!(a.bssid, profile(true).bssid.0);
            assert_eq!(a.channel, 0xd024);
            assert_eq!(a.maximum, Some(3));
            assert!(a.enable && a.monitor);
            assert_eq!(a.ratespec, None);
            assert_eq!(country(st), COUNTRY.encode());
        });
        assert_eq!(s.run(radio.allow_sleep(&s)), Err(Invalid::Busy.into()));
        assert_eq!(s.run(radio.suspend(&s, |_| {})), Err(Invalid::Busy.into()));
        assert_eq!(radio.create(&s, KEY), Err(Invalid::Busy.into()));
        let change = Change::Rate(Fixed {
            preamble: Preamble::Vht,
            mcs: 9,
            ..profile(true).rate
        });
        let mut port = adapter.port(&mut radio, &mut control, notify(&events));
        s.run(owner.change(&mut port, &s, change)).unwrap();
        assert_eq!(station(&s, |st| st.art.unwrap().maximum), Some(2));
        s.run(owner.stop(&mut port, &s)).unwrap();
        drained(&s, &radio, &adapter);
        s.run(radio.allow_sleep(&s)).unwrap();
    }
}
#[test]
fn fixed_rate_after_monitor_and_explicit_guard_fields() {
    let mut slots = [Slot::EMPTY; 12];
    let mut flows = [Flow::EMPTY; 1];
    let Fixture {
        s,
        mut radio,
        mut control,
        events,
    } = fixture(&mut flows, &mut slots, TxTags::ART);
    let (mut owner, mut adapter) = (tap(false), art(3));
    let mut port = adapter.port(&mut radio, &mut control, notify(&events));
    s.run(owner.start(&mut port, &s)).unwrap();
    assert_eq!(
        station(&s, |st| st.art.unwrap().ratespec),
        Some(0x0340_002b)
    );
    assert_eq!(station(&s, |st| st.art.unwrap().maximum), None);
    assert_eq!(
        s.run(owner.change(&mut port, &s, Change::Rate(profile(false).rate))),
        Err(wondertap::Unsupported::Feature.into())
    );
    s.run(owner.stop(&mut port, &s)).unwrap();
    let mut policy = profile(false);
    policy.channel = Definition::single(Channel::from_mhz(2412).unwrap()).unwrap();
    policy.rate = Fixed {
        preamble: Preamble::Ht,
        streams: 2,
        mcs: 15,
        guard: Guard::Short,
        width: Width::Mhz20,
    };
    assert_eq!(art::fixed(policy), Ok(("2g_rate", 0x0180_000f)));
    policy.channel = Definition::new(
        Channel::from_mhz(5180).unwrap(),
        Channel::from_mhz(5210).unwrap(),
        None,
        Width::Mhz80,
        0,
    )
    .unwrap();
    policy.rate = Fixed {
        guard: Guard::Ns3200,
        width: Width::Mhz40,
        ..profile(false).rate
    };
    assert_eq!(art::fixed(policy), Ok(("5g_rate", 0x0342_0c2b)));
    assert!(art::fixed(profile(true)).is_err());
}
#[test]
fn failed_open_rolls_back_at_each_definitive_boundary() {
    for adaptive in [false, true] {
        for step in 0..7 {
            let mut slots = [Slot::EMPTY; 12];
            let mut flows = [Flow::EMPTY; 1];
            let Fixture {
                s,
                mut radio,
                mut control,
                events,
            } = fixture(&mut flows, &mut slots, TxTags::ART);
            let (mut owner, mut adapter) = (tap(adaptive), art(3));
            station(&s, |st| st.reject = Some((step, -2)));
            let result = s
                .run_within(
                    ms(2),
                    owner.start(
                        &mut adapter.port(&mut radio, &mut control, notify(&events)),
                        &s,
                    ),
                )
                .unwrap();
            assert_eq!(
                result,
                Err(wondertap::Fault::Rejected(-2).into()),
                "step {step}"
            );
            assert_eq!(owner.state(), wondertap::State::Stopped);
            drained(&s, &radio, &adapter);
        }
    }
}
#[test]
fn resource_rejection_retries_only_after_confirmed_cleanup() {
    let mut slots = [Slot::EMPTY; 12];
    let mut flows = [Flow::EMPTY; 1];
    let Fixture {
        s,
        mut radio,
        mut control,
        events,
    } = fixture(&mut flows, &mut slots, TxTags::ART);
    let (mut owner, mut adapter) = (tap(false), art(3));
    station(&s, |st| st.reject = Some((6, -16)));
    let before = s.now();
    let mut port = adapter.port(&mut radio, &mut control, notify(&events));
    s.run(owner.start(&mut port, &s)).unwrap();
    assert!(s.now().since(before) >= ms(400));
    assert_eq!(owner.state(), wondertap::State::Up);
    s.run(owner.stop(&mut port, &s)).unwrap();
    drained(&s, &radio, &adapter);
}
#[test]
fn late_and_early_if_indications_survive_cancellation() {
    for early in [false, true] {
        let mut slots = [Slot::EMPTY; 12];
        let mut flows = [Flow::EMPTY; 1];
        let Fixture {
            s,
            mut radio,
            mut control,
            events,
        } = fixture(&mut flows, &mut slots, TAGS);
        let (mut owner, mut adapter) = (tap(true), art(3));
        station(&s, |st| {
            st.early_interface = early;
            st.hold_interface = !early;
        });
        let mut port = adapter.port(&mut radio, &mut control, notify(&events));
        if early {
            assert_eq!(s.run_within(us(15), owner.start(&mut port, &s)), None);
        } else {
            assert_eq!(
                s.run(owner.start(&mut port, &s)),
                Err(wondertap::Fault::Provider(Kind::Timeout).into())
            );
        }
        assert_eq!(owner.pending(), adapter.pending());
        assert_eq!(control.pending(), early);
        assert_eq!(s.with_device(|m, _| m.commands.len()), 5);
        s.with_device(|m, cx| {
            m.station.as_mut().unwrap().hold_interface = false;
            m.work(cx);
        });
        let mut wrong = Control::new(s.alloc(256, 128), s.alloc(256, 128));
        assert!(
            s.run(owner.resume(
                &mut adapter.port(&mut radio, &mut wrong, notify(&events)),
                &s
            ))
            .is_err()
        );
        let mut port = adapter.port(&mut radio, &mut control, notify(&events));
        s.run(owner.resume(&mut port, &s)).unwrap();
        assert_eq!(s.with_device(|m, _| m.commands.len()), 10);
        assert_eq!(owner.state(), wondertap::State::Up);
        s.run(owner.stop(&mut port, &s)).unwrap();
        drained(&s, &radio, &adapter);
    }
}
#[test]
fn reject_change_and_retry_interrupted_teardown() {
    for step in 0..3 {
        let mut slots = [Slot::EMPTY; 12];
        let mut flows = [Flow::EMPTY; 1];
        let Fixture {
            s,
            mut radio,
            mut control,
            events,
        } = fixture(&mut flows, &mut slots, TAGS);
        let (mut owner, mut adapter) = (tap(true), art(3));
        let mut port = adapter.port(&mut radio, &mut control, notify(&events));
        s.run(owner.start(&mut port, &s)).unwrap();
        station(&s, |st| st.reject = Some((0, -2)));
        let change = Change::Rate(Fixed {
            preamble: Preamble::Vht,
            mcs: 7,
            ..profile(true).rate
        });
        assert_eq!(
            s.run(owner.change(&mut port, &s, change)),
            Err(wondertap::Fault::Rejected(-2).into())
        );
        assert_eq!(station(&s, |st| st.art.unwrap().maximum), Some(3));
        station(&s, |st| st.reject = Some((step, -2)));
        assert!(s.run(owner.stop(&mut port, &s)).is_err());
        assert_eq!(
            owner.state(),
            if step == 0 {
                wondertap::State::Up
            } else {
                wondertap::State::Closing
            }
        );
        s.run(owner.stop(&mut port, &s)).unwrap();
        drained(&s, &radio, &adapter);
    }
}
#[test]
fn provider_preflight_and_lost_if_recovery() {
    let mut slots = [Slot::EMPTY; 12];
    let mut flows = [Flow::EMPTY; 1];
    let Fixture {
        s,
        mut radio,
        mut control,
        events,
    } = fixture(&mut flows, &mut slots, TxTags::CHECKSUM);
    let mut adapter = art(2);
    let mut port = adapter.port(&mut radio, &mut control, notify(&events));
    assert_eq!(
        port.begin(&s, Request::Open(profile(true))),
        Err(Unsupported::Ipc.into())
    );

    let mut slots = [Slot::EMPTY; 12];
    let mut flows = [Flow::EMPTY; 1];
    let Fixture {
        s,
        mut radio,
        mut control,
        events,
    } = fixture(&mut flows, &mut slots, TAGS);
    let mut port = adapter.port(&mut radio, &mut control, notify(&events));
    let bad = Profile {
        country: *b"AB",
        ..profile(true)
    };
    assert_eq!(
        port.begin(&s, Request::Open(bad)),
        Err(Invalid::Config.into())
    );
    station(&s, |st| st.hold_interface = true);
    port.begin(&s, Request::Open(profile(true))).unwrap();
    assert!(matches!(
        s.run(port.finish(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Interface,
            ..
        })
    ));
    s.with_device(|m, cx| {
        m.station.as_mut().unwrap().hold_interface = false;
        m.work(cx);
    });
    let Reply::Opened(binding) = s.run(port.finish(&s)).unwrap() else {
        panic!("open")
    };
    port.begin(&s, Request::Close(binding)).unwrap();
    assert_eq!(s.run(port.finish(&s)), Ok(Reply::Done));
}
#[test]
fn malformed_create_requires_device_recovery() {
    let mut slots = [Slot::EMPTY; 12];
    let mut flows = [Flow::EMPTY; 1];
    let Fixture {
        s,
        mut radio,
        mut control,
        events,
    } = fixture(&mut flows, &mut slots, TAGS);
    s.with_device(|m, _| {
        m.replies.push_back((0, vec![]));
        m.replies.push_back((0, vec![0; 2]));
    });
    let mut adapter = art(3);
    let mut port = adapter.port(&mut radio, &mut control, notify(&events));
    port.begin(&s, Request::Open(profile(true))).unwrap();
    assert_eq!(
        s.run(port.finish(&s)),
        Err(Fault::Response { code: 262 }.into())
    );
    assert_eq!(s.run(port.finish(&s)), Err(Invalid::State.into()));
    assert_eq!(adapter.state(), State::Failed);
    s.with_device(|m, _| m.vanish());
    radio.release_removed(&s);
    adapter.after_reset(&s);
    assert_eq!(adapter.state(), State::Stopped);
}
#[test]
fn typed_art_tx_descriptor_and_actual_tx_completion() {
    for tags in [TxTags::ART, TAGS] {
        let mut slots = [Slot::EMPTY; 12];
        let mut flows = [Flow::EMPTY; 1];
        let Fixture {
            s,
            mut radio,
            mut control,
            events,
        } = fixture(&mut flows, &mut slots, tags);
        let (mut owner, mut adapter) = (tap(true), art(3));
        s.run(owner.start(
            &mut adapter.port(&mut radio, &mut control, notify(&events)),
            &s,
        ))
        .unwrap();
        if tags == TAGS {
            radio.record_offloads(b"host_sfhllc\0").unwrap();
        }
        let bytes = b"LLC data";
        let tx = owner.transmit(KEY.destination, 11, bytes, false).unwrap();
        let key = radio.art_key(&tx).unwrap();
        assert_eq!(key.interface, 1);
        assert_eq!(key.tid, 3);
        let flow = radio.create(&s, key).unwrap();
        assert!(matches!(
            radio.poll(&s, Ring::Control),
            Ok(Poll::Item(Completion::Flow {
                state: FlowState::Open,
                ..
            }))
        ));
        let mut dma = s.alloc(bytes.len(), 8);
        dma.write_bytes(0, bytes);
        dma.sync_for_device(0, bytes.len());
        assert_eq!(
            radio.transmit(&s, flow, &HEADER, 3, segment(&dma), 10),
            Err(Invalid::Frame.into())
        );
        radio
            .transmit_art(&s, flow, &tx, segment(&dma), 11)
            .unwrap();
        let failed = s.run(owner.stop(
            &mut adapter.port(&mut radio, &mut control, notify(&events)),
            &s,
        ));
        assert_eq!(
            failed,
            Err(wondertap::Fault::Provider(Kind::Invalid).into())
        );
        assert_eq!(
            radio.poll(&s, Ring::Transmit),
            Ok(Poll::Item(Completion::Transmit {
                cookie: 11,
                flow,
                status: 0,
                tx_status: 0
            }))
        );
        s.with_device(|m, _| {
            assert_eq!(m.transmitted.len(), 0);
            let post = &m.tx_posts[0];
            assert_eq!(post.len(), tags.item_bytes());
            let i = if tags == TAGS { 52 } else { 48 };
            assert_eq!(post[22] & 0x10 != 0, tags == TAGS);
            assert_eq!(post[44], 0x80);
            assert_eq!(&post[i + 4..i + 30], tx.header());
            assert_eq!(
                m.radio_transmitted[0],
                [&tx.header()[..], &bytes[..]].concat()
            );
        });
        radio.delete(&s, flow).unwrap();
        radio.poll(&s, Ring::Control).unwrap();
        s.run(owner.stop(
            &mut adapter.port(&mut radio, &mut control, notify(&events)),
            &s,
        ))
        .unwrap();
        s.run(owner.start(
            &mut adapter.port(&mut radio, &mut control, notify(&events)),
            &s,
        ))
        .unwrap();
        assert_eq!(radio.art_key(&tx), Err(Invalid::Frame.into()));
        s.run(owner.stop(
            &mut adapter.port(&mut radio, &mut control, notify(&events)),
            &s,
        ))
        .unwrap();
    }
}
#[test]
fn fragmented_amsdu_from_a_real_wonder_peer() {
    let mut slots = [Slot::EMPTY; 12];
    let mut flows = [Flow::EMPTY; 1];
    let Fixture {
        s,
        mut radio,
        mut control,
        events,
    } = fixture(&mut flows, &mut slots, TAGS);
    let (mut owner, mut adapter) = (tap(true), art(3));
    s.run(owner.start(
        &mut adapter.port(&mut radio, &mut control, notify(&events)),
        &s,
    ))
    .unwrap();
    let id = owner.binding().unwrap();
    let mut peer = Controller::new(wondertap::Config::linux(Profile {
        mac: KEY.destination,
        ..profile(true)
    }))
    .unwrap();
    let mut simulator = wondertap_model::Model::default();
    s.run(peer.start(&mut simulator, &s)).unwrap();
    let mut storage = [0; 128];
    let mut aggregate = wlan::frame::AggregateBuilder::new(&mut storage);
    for n in 0..3 {
        aggregate
            .push(wlan::frame::Msdu {
                source: KEY.destination.0,
                destination: KEY.source.0,
                body: &[n; 5],
            })
            .unwrap();
    }
    let tx = peer
        .transmit(KEY.source, 2, aggregate.bytes(), true)
        .unwrap();
    let bytes = simulator.on_air(&tx, 777, -51).unwrap();
    let mut scratch = [0; 160];
    let mut rx = Receiver::new(&mut scratch);
    let dma = s.alloc(128, 64);
    for (i, part) in [&bytes[..30], &bytes[30..66], &bytes[66..]]
        .into_iter()
        .enumerate()
    {
        dma.sync_for_device(0, 128);
        radio.post(&s, Buffer::Receive, segment(&dma), 9).unwrap();
        let flags = 2 | ((i as u16 + 1) << 8);
        assert!(s.with_device(|m, cx| m.receive_with_flags(cx, id.interface, part, 0, flags)));
        let Poll::Item(c @ Completion::Receive { offset, length, .. }) =
            radio.poll(&s, Ring::Receive).unwrap()
        else {
            panic!("rx")
        };
        let frag = radio.art_fragment(id, c).unwrap();
        assert_eq!(frag, [Fragment::First, Fragment::Middle, Fragment::Last][i]);
        let mut buf = vec![0; usize::from(length)];
        dma.sync_for_cpu(usize::from(offset), buf.len());
        dma.read_bytes(usize::from(offset), &mut buf);
        let got = rx.push(&owner, id, frag, &buf).unwrap();
        if i == 2 {
            let received = got.unwrap();
            assert_eq!(received.packet().status.signal, Some(-51));
            let wlan::frame::Data::Aggregate(items) = received.clear().unwrap() else {
                panic!("aggregate")
            };
            assert_eq!(items.count(), 3);
        } else {
            assert!(got.is_none());
        }
    }
    s.run(owner.stop(
        &mut adapter.port(&mut radio, &mut control, notify(&events)),
        &s,
    ))
    .unwrap();
}

// Exercise both BAR windows from probe through teardown, including
// the provider's control, event and DMA boundaries.
fn sweep(k: u64, audit: bool) -> u64 {
    use hw::Window;
    use probe::{Faulty, Record, Removal};
    let cfg = ModelConfig {
        flags2: 0x0060_0000,
        tags: 10,
        ..ModelConfig::default()
    };
    let (s, _, p) = world_with(cfg);
    let plan = Removal::after(k);
    let mmio = Faulty::new(s.mmio(), &plan);
    let mut ctrl = brcmfmac::Controller::new(
        Window::new(&mmio, 0),
        Window::new(&mmio, brcmfmac_model::TCM),
        config(cfg),
    )
    .unwrap();
    let result = s
        .run_within(ms(3), async {
            ctrl.prepare(&s, &p).await?;
            ctrl.boot(&s, &p, &image()).await?;
            let mut slots = [Slot::EMPTY; 12];
            let mut flows = [Flow::EMPTY; 1];
            let mut radio = Device::new(ctrl, s.alloc(4096, 128), &mut flows, &mut slots);
            radio.start_extended(&s, DEPTHS, Wake::InBand, TAGS)?;
            s.with_device(|m, _| {
                m.station = Some(Station::new([2, 9, 8, 7, 6, 5], vec![]));
            });
            let mut control = Control::new(s.alloc(256, 128), s.alloc(256, 128));
            {
                let mut session = control.session(&mut radio, &s, 0, |_| panic!());
                session.country(RESTORE).await?;
                session.events(Mask::station(), true).await?;
                session.up(true).await?;
            }
            let events: [D; 2] = core::array::from_fn(|_| s.alloc(128, 128));
            for (i, event) in events.iter().enumerate() {
                event.sync_for_device(0, 128);
                radio.post(&s, Buffer::Event, segment(event), i as u64)?;
            }
            let mut adapter = art(3);
            let mut port = adapter.port(&mut radio, &mut control, notify(&events));
            port.begin(&s, Request::Open(profile(true)))?;
            let Reply::Opened(id) = port.finish(&s).await? else {
                return Err(Invalid::State.into());
            };
            let change = Change::Rate(Fixed {
                preamble: Preamble::Vht,
                mcs: 9,
                ..profile(true).rate
            });
            port.begin(&s, Request::Update(id, change))?;
            port.finish(&s).await?;
            port.begin(&s, Request::Close(id))?;
            port.finish(&s).await?;
            radio.stop(&s, &p).await
        })
        .expect("bounded");
    if plan.lost_reads() > 0 {
        assert_eq!(result, Err(Error::Gone), "access {k}");
    } else {
        result.unwrap();
    }
    if audit {
        let records = s.records();
        let tcm = brcmfmac_model::TCM;
        for (base, limit, map) in [
            (0, tcm, brcmfmac::regs::BAR0),
            (tcm, usize::MAX, brcmfmac::regs::tcm::TCM),
        ] {
            let log: Vec<_> = records
                .iter()
                .filter_map(|r| {
                    let mut rec = r.record;
                    if let Record::Mmio(io) = &mut rec {
                        if !(base..limit).contains(&io.offset) {
                            return None;
                        }
                        io.offset -= base;
                        assert!(hw::regmap::lookup(map, io.offset).is_some());
                    }
                    Some(rec)
                })
                .collect();
            assert_eq!(probe::audit::fences(&log, map).next(), None);
            assert_eq!(probe::audit::sync(&log, map).next(), None);
        }
    }
    plan.accesses()
}
#[test]
fn register_and_dma_audit() {
    assert!(sweep(u64::MAX, true) > 200);
}
#[test]
fn surprise_removal_at_every_access() {
    let accesses = sweep(u64::MAX, false);
    println!("{accesses} accesses");
    for k in 0..=accesses {
        sweep(k, false);
    }
}
