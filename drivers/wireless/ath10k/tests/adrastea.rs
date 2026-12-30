//! ICNSS2 handoff, three HTT endpoints and HeliumPlus data geometry.
mod common;
use ath10k::{
    Config, Depths, Engine, Error, Fault, Invalid, Profile, Rx, Service, State, Unsupported,
    htt::{self, Encapsulation, Options, Packet, Reorder, Report, Version, wire},
    regs,
    target::{self, FRAME},
};
use ath10k_model::{Delivery, Fault as Inject, ModelConfig, Reception};
use common::*;
use eth::{
    MacAddr,
    frame::{ETH_P_8021Q, ETH_P_IP, Header},
};
use hw::{BusAddr, ByteSource, DmaBuffer, Segment, time::us};
use probe::audit;
use proptest::prelude::*;

const THREE: Profile = Profile::Adrastea {
    steering: true,
    max_msdus: 4,
    extended: true,
};

fn process(
    s: &S,
    ctl: &mut C,
    plane: &mut Plane,
    deliver: impl FnMut(Report<'_, D>),
) -> ath10k::Result<usize> {
    let mut rx = [0; FRAME];
    let Some(Rx::Htt(bytes)) = ctl.poll(s, &mut rx)? else {
        panic!("expected HTT notification")
    };
    plane.process(s, bytes, deliver)
}

#[test]
fn service_routes_and_default_setup() {
    let profile = Profile::ADRASTEA;
    let configuration = profile.configuration();
    assert_eq!(configuration.engines, target::configuration().engines);
    assert_eq!(configuration.shadow, target::configuration().shadow);
    assert_eq!(Config::ADRASTEA.depths, Depths::ADRASTEA);
    assert_eq!(Depths::ADRASTEA.entries(Engine::Event), 128);
    assert_eq!(Depths::LINUX.entries(Engine::Event), 64);
    let pairs: Vec<_> = configuration
        .routes
        .iter()
        .skip(14)
        .map(|r| (r.service, r.pipe))
        .collect();
    assert_eq!(
        &pairs[..5],
        [(0x300, 4), (0x300, 1), (0x500, 5), (0x301, 9), (0x302, 10)]
    );
    assert_eq!(pairs.last(), Some(&(0, 0)));
    let (s, mut ctl, data) = profile_data_world(SETTINGS, profile);
    for (service, eid) in [
        (Service::Htt, 1),
        (Service::Htt2, 2),
        (Service::Htt3, 3),
        (Service::Wmi, 4),
    ] {
        assert_eq!(ctl.htc().eid(service), Some(eid));
    }
    for service in [Service::Htt2, Service::Htt3] {
        assert_eq!(service.uplink(), None);
        assert_eq!(ctl.send(&s, service, &[1]), Err(Invalid::Route.into()));
    }
    assert_eq!(data.profile(), profile);
    assert_eq!(data.receive_slots().len, 8 * 2112);
    s.with_device(|model, cx| {
        assert_eq!(model.shadow_rx(), 0x0e06);
        let state = model.data();
        assert_eq!(state.rfs, Some((false, 32)));
        assert_eq!(
            (state.slot_bytes, state.payload, state.extended),
            (2112, 552, false)
        );
        let commands: Vec<_> = model
            .transfers()
            .iter()
            .filter(|t| t.engine == Engine::Transmit)
            .map(|t| &t.frame[8..])
            .collect();
        let lengths: Vec<_> = commands.iter().map(|b| (b[0], b.len())).collect();
        assert_eq!(lengths, [(0, 4), (6, 52), (15, 4), (2, 48), (5, 4)]);
        assert_eq!(commands[2], [15, 0, 32, 0]);
        assert_eq!(
            &commands[3][22..],
            &[
                0x40, 8, 0xf2, 15, 8, 0, 74, 0, 138, 0, 27, 0, 37, 0, 4, 0, 26, 0, 7, 0, 12, 0, 1,
                0, 2, 0
            ]
        );
        for i in 0..8 {
            assert_eq!(
                cx.read_u64_le(state.ring.offset(i * 8)),
                data.receive_slots().addr.0 + i * 2112
            );
        }
        assert!(!model.receive(
            cx,
            Engine::Data2,
            Delivery::Ordered,
            &[Reception::ethernet(&[0; 64])],
            false
        ));
    });
    assert_clean(&s);
}

#[test]
fn steering_requires_both_services_and_a_sufficient_htt_version() {
    for id in [0x301, 0x302] {
        let (s, mut ctl) = profile_world(firmware(), &config(), Profile::ADRASTEA);
        s.with_device(|m, _| m.inject(Inject::Reject(id)));
        ctl.configure(&s).unwrap();
        assert_eq!(
            s.run(ctl.start_htc(&s, &mut [0; FRAME])),
            Err(Fault::Connection(id, 1).into())
        );
        assert_eq!(ctl.state(), State::Failed);
        assert!(!s.with_device(|m, _| m.started()));
    }
    for fault in [Inject::Minor(30), Inject::Version(2)] {
        let (s, mut ctl) = profile_world(firmware(), &config(), THREE);
        bring_up(&s, &mut ctl);
        s.with_device(|m, _| m.inject(fault));
        let mut plane = profile_data(&s, SETTINGS, THREE);
        assert_eq!(
            s.run(ctl.start_htt(&s, &mut plane, &mut [0; FRAME], |_| Ok(()))),
            Err(Unsupported::Version.into())
        );
        assert_eq!(ctl.state(), State::Failed);
        assert_eq!(plane.tail(), 0);
        s.with_device(|m, _| assert_eq!(m.data().descriptors, 0));
        assert_clean(&s);
    }
}

#[test]
fn validation_precedes_ce_or_dma_publication() {
    let (s, mut ctl) = profile_world(firmware(), &config(), THREE);
    let layout = SETTINGS.rx;
    let invalid = Profile::Adrastea {
        steering: false,
        max_msdus: 33,
        extended: false,
    };
    assert!(matches!(
        C::with_profile(s.mmio(), alloc(&s, DEPTHS), config(), invalid),
        Err(Error::Invalid(Invalid::Ring))
    ));
    let buffers = data(&s, SETTINGS).into_buffers();
    assert_eq!(
        buffers.validate_for(SETTINGS, THREE),
        Err(Invalid::Memory.into())
    );
    let host = htt::Layout {
        reorder: Reorder::Host,
        ..layout
    };
    assert!(!host.valid_for(THREE));
    assert!(host.valid_for(Profile::ADRASTEA));
    let mut fw = Fw::new(s.alloc(1024, 64), htt::Format::Native);
    let mut plane = profile_data(&s, SETTINGS, Profile::ADRASTEA);
    let before = s.trace().len();
    assert_eq!(
        s.run(ctl.start(
            &s,
            &mut fw,
            &mut plane,
            &mut Scratch::new().workspace(),
            |_| Ok(())
        )),
        Err(Invalid::State.into())
    );
    assert_eq!(s.trace().len(), before);
    assert_eq!(ctl.state(), State::Attached);
    assert_eq!(plane.tail(), 0);
}

#[test]
fn cancelled_bank_and_ring_preserve_one_steering_command() {
    let (s, mut ctl) = profile_world(firmware(), &config(), THREE);
    bring_up(&s, &mut ctl);
    let mut data = profile_data(&s, SETTINGS, THREE);
    let mut scratch = [0; FRAME];
    s.with_device(|m, _| m.inject(Inject::Pause));
    assert!(
        s.run_within(
            us(1),
            ctl.start_htt(&s, &mut data, &mut scratch, |_| Ok(()))
        )
        .is_none()
    );
    s.with_device(|m, cx| {
        m.inject(Inject::None);
        m.service(cx);
        m.inject(Inject::Pause);
    });
    // Three usable CE4 entries. The bank, steering and ring messages
    // fill it while the final aggregation command waits for space.
    assert!(
        s.run_within(
            us(1),
            ctl.start_htt(&s, &mut data, &mut scratch, |_| Ok(()))
        )
        .is_none()
    );
    assert_eq!(data.tail(), 8);
    assert_eq!(ctl.state(), State::Starting);
    s.with_device(|m, cx| {
        m.inject(Inject::None);
        m.service(cx);
    });
    s.run(ctl.start_htt(&s, &mut data, &mut scratch, |_| Ok(())))
        .unwrap();
    assert_eq!(ctl.state(), State::Running);
    s.with_device(|m, _| {
        let cmds: Vec<_> = m
            .transfers()
            .iter()
            .filter(|t| t.engine == Engine::Transmit)
            .map(|t| t.frame[8])
            .collect();
        assert_eq!(cmds, [0, 6, 15, 2, 5]);
        assert_eq!(m.data().rfs, Some((true, 4)));
    });
    assert_clean(&s);
}

#[test]
fn assigned_endpoint_must_match_receive_engine() {
    for (service, engine) in [
        (Service::Htt, Engine::Data2),
        (Service::Htt, Engine::Data3),
        (Service::Htt2, Engine::Data),
        (Service::Htt2, Engine::Data3),
        (Service::Htt3, Engine::Data2),
    ] {
        let (s, mut ctl, _plane) = profile_data_world(SETTINGS, THREE);
        let eid = ctl.htc().eid(service).unwrap();
        s.with_device(|m, cx| m.message(cx, engine, eid, &[0; 4], None));
        assert_eq!(ctl.poll(&s, &mut [0; FRAME]), Err(Fault::Protocol.into()));
    }
}

#[test]
fn dma_strides_bound_the_payload_and_disable_stale_phy_data() {
    for profile in [Profile::ADRASTEA, THREE] {
        let (s, mut ctl, mut plane) = profile_data_world(SETTINGS, profile);
        let bytes = [0xf4; 1560];
        let compact = [0x7e; 2105];
        let slot = plane.receive_slots().addr;
        // Stale PHY data in a buffer where only the ownership flag
        // has been reset must not become an observed signal.
        s.with_device(|m, cx| {
            cx.write(slot.offset(124), &[99]);
            cx.write_u32_le(slot.offset(212), 0x5555_aaaa);
            cx.write_u32_le(slot.offset(232), 0xa55a_aaaa);
            assert!(!m.receive(
                cx,
                Engine::Data,
                Delivery::Ordered,
                &[Reception::ethernet(&[1; 1561])],
                false
            ));
            assert!(m.receive(
                cx,
                Engine::Data,
                Delivery::Ordered,
                &[Reception::ethernet(&bytes)],
                false
            ));
        });
        process(&s, &mut ctl, &mut plane, |event| {
            let Report::Received(packet) = event else {
                panic!("missing normal payload")
            };
            assert_eq!(packet.segments(), [Segment::new(slot.offset(552), 1560)]);
            assert_eq!(packet.copy(&mut [0; 1560]).unwrap(), bytes);
            let info = packet.info();
            assert_eq!(info.rssi, profile.phy().then_some(29));
            assert_eq!(info.timestamp, profile.phy().then_some(0xabba_beef));
            assert_eq!(packet.signal().unwrap().is_some(), profile.phy());
        })
        .unwrap();
        let engine = if profile == THREE {
            Engine::Data3
        } else {
            Engine::Data
        };
        s.with_device(|m, cx| {
            assert!(!m.receive(
                cx,
                engine,
                Delivery::Offload,
                &[Reception::ethernet(&[0; 2106])],
                false
            ));
            assert!(m.receive(
                cx,
                engine,
                Delivery::Offload,
                &[Reception::ethernet(&compact)],
                false
            ));
        });
        process(&s, &mut ctl, &mut plane, |event| {
            let Report::Received(packet) = event else {
                panic!("missing compact payload")
            };
            assert!(packet.info().offloaded);
            assert_eq!(
                packet.segments(),
                [Segment::new(slot.offset(2112 + 7), 2105)]
            );
            assert_eq!(packet.copy(&mut [0; 2105]).unwrap(), compact);
            assert_eq!(packet.signal(), Ok(None));
        })
        .unwrap();
        assert_eq!(plane.tail(), 10);
        assert_clean(&s);
        let trace = s.records();
        assert_eq!(audit::fences(&trace, regs::CE).next(), None);
        assert_eq!(audit::sync(&trace, regs::CE).next(), None);
    }
}

#[test]
fn sequential_receive_extends_across_the_slot_boundary() {
    let mut cfg = SETTINGS;
    cfg.rx.reorder = Reorder::Host;
    let (s, mut ctl, mut plane) = profile_data_world(cfg, Profile::ADRASTEA);
    let frame = [17; 3673];
    for i in 0..3 {
        assert!(s.with_device(|m, cx| m.receive(
            cx,
            Engine::Data,
            Delivery::Sequential,
            &[Reception::ethernet(&frame)],
            false
        )));
        process(&s, &mut ctl, &mut plane, |event| {
            let Report::Received(packet) = event else {
                panic!("missing chained payload")
            };
            assert_eq!(packet.info().chained, 2);
            let parts = packet.segments();
            assert_eq!((parts[0].len, parts[1].len, parts[2].len), (1560, 2112, 1));
            assert_eq!(packet.copy(&mut [0; 3673]).unwrap(), frame);
        })
        .unwrap();
        assert_eq!(plane.tail(), 8 + 3 * (i + 1));
    }
    assert_clean(&s);
}

#[test]
fn a_longer_list_than_asked_for_is_taken() {
    let (s, mut ctl, mut plane) = profile_data_world(SETTINGS, THREE);
    let packets = [Reception::ethernet(&[11; 64]); 5];
    let mut long = Vec::new();
    s.with_device(|m, cx| {
        assert!(!m.receive(cx, Engine::Data2, Delivery::Ordered, &packets, true));
        assert!(m.receive(cx, Engine::Data2, Delivery::Ordered, &packets[..4], true));
    });
    assert_eq!(process(&s, &mut ctl, &mut plane, |_| {}), Ok(4));
    // All five addresses and lengths are valid, and the limit in RFS_CONFIG
    // is a wish: Linux does not hold firmware to it either.
    s.with_device(|m, cx| {
        assert!(m.receive(cx, Engine::Data3, Delivery::Ordered, &packets[..4], false));
        assert!(m.receive(cx, Engine::Data3, Delivery::Ordered, &packets[..1], false));
    });
    let mut scratch = [0; FRAME];
    for n in [4, 1] {
        let Some(Rx::Htt(bytes)) = ctl.poll(&s, &mut scratch).unwrap() else {
            panic!("missing list")
        };
        assert_eq!(bytes.u16_at(6), n);
        if n == 4 {
            long.extend_from_slice(bytes);
        } else {
            long.extend_from_slice(&bytes[8..]);
        }
    }
    long[6] = 5;
    let tail = plane.tail();
    let mut came = 0;
    let result = plane.process(&s, &long, |report| {
        assert!(matches!(report, Report::Received(_)));
        came += 1;
    });
    assert_eq!((result, came), (Ok(5), 5));
    assert!(plane.active());
    assert_eq!(plane.tail(), tail + 5);
    assert_clean(&s);
}

#[test]
fn wdi_recycles_the_same_adrastea_pool() {
    let (s, mut ctl, mut data) = profile_data_world(SETTINGS, THREE);
    let mut offload = prepared(&s, &data);
    let areas = offload.resources();
    assert_eq!(areas.receive, data.receive_slots());
    let mut scratch = [0; FRAME];
    s.run(offload.bind(&mut ctl, &s, &data, BELLS, &mut scratch, |_| Ok(())))
        .unwrap();
    s.run(offload.enable(&mut ctl, &s, &mut scratch, |_| Ok(())))
        .unwrap();
    let payload = [0x24; 1560];
    s.with_device(|m, cx| {
        assert_eq!(m.wdi_rx(cx, 1, &[0x24; 1561]), None);
        assert_eq!(m.wdi_rx(cx, 1, &payload).unwrap(), payload);
        let addr = areas.receive.addr.offset(552);
        assert_eq!(cx.read_u64_le(areas.rx.addr), addr.0);
        assert_eq!(cx.read_u64_le(areas.returns.addr), addr.0);
    });
    assert_eq!(data.tail(), 8);
    s.run(offload.pause(&mut ctl, &s, &mut scratch, |_| Ok(())))
        .unwrap();
    ctl.quiesce(&s).unwrap();
    s.with_device(|m, _| m.reset());
    ctl.after_reset(&s);
    offload.after_reset(&s);
    data.after_reset(|_| panic!("unexpected TX"));
    let trace = s.records();
    assert_eq!(audit::fences(&trace, regs::CE).next(), None);
    assert_eq!(audit::sync(&trace, regs::CE).next(), None);
}

#[test]
fn compact_tx_uses_unshifted_endpoint_and_matching_classification() {
    let (s, mut ctl, mut plane) = profile_data_world(SETTINGS, THREE);
    for (len, ty, group, command, attrs) in [
        (93, ETH_P_IP, false, 0x90, 0xa0),
        (61, ETH_P_8021Q, false, 0x80, 0x80),
        (64, ETH_P_IP, true, 0x80, 0x80),
        (80, 66, false, 0x50, 0xe0),
    ] {
        let header = Header {
            dst: MacAddr([if group { 1 } else { 2 }, 3, 0, 1, 2, 3]),
            src: MacAddr([2, 6, 7, 8, 9, 0]),
            ethertype: ty,
        };
        let mut bytes = vec![0x48; usize::from(len)];
        bytes[..14].copy_from_slice(&header.encode());
        let mut mapped = s.alloc(bytes.len(), 4);
        mapped.write_bytes(0, &bytes);
        mapped.sync_for_device(0, bytes.len());
        let segments = [Segment::new(mapped.bus_addr(), u32::from(len))];
        let packet = Packet {
            fragments: &segments,
            len,
            vdev: 2,
            tid: 6,
            mode: Encapsulation::Ethernet,
            options: Options::NONE,
            checksum: true,
            frequency: None,
        };
        let first = packet.prefetch_for(THREE);
        assert_eq!(first, len.min(64));
        let bad = [
            Segment::new(mapped.bus_addr(), u32::from(first) - 1),
            Segment::new(
                mapped.bus_addr().offset(u64::from(first) - 1),
                u32::from(len - first + 1),
            ),
        ];
        assert_eq!(
            plane.transmit_ethernet(
                &mut ctl,
                &s,
                Packet {
                    fragments: &bad,
                    ..packet
                },
                header
            ),
            Err(Invalid::Frame.into())
        );
        assert_eq!(plane.pending(), 0);
        let id = plane
            .transmit_ethernet(&mut ctl, &s, packet, header)
            .unwrap();
        s.with_device(|model, cx| {
            let tx = model.transfers().last().unwrap();
            assert_eq!((tx.metadata, tx.fragments), (1, 2));
            assert_eq!(tx.frame.len(), 28 + usize::from(first));
            assert_eq!(tx.frame.u16_at(2), 28 + first);
            assert_eq!(tx.frame[9], command);
            assert_eq!(tx.frame.u16_at(10) & 0x800, 0);
            assert_eq!(&tx.frame[28..], &bytes[..usize::from(first)]);
            assert_eq!(model.data().sent.last().unwrap().packet, bytes);
            let reg = |r| model.reg(r + 4 * regs::STRIDE);
            let base = BusAddr(
                u64::from(reg(regs::SR_BASE_ADDR_LO.offset))
                    | u64::from(reg(regs::SR_BASE_ADDR_HI.offset)) << 32,
            );
            let next = reg(regs::CURRENT_SRRI.offset);
            let at = |back| base.offset(u64::from(next.wrapping_sub(back) & 3) * 16);
            assert_eq!(cx.read_u32_le(at(2).offset(4)) & !31, 0x801c_0000 | attrs);
            assert_eq!(cx.read_u32_le(at(2).offset(8)), (1 << 16) | 0x1c);
            assert_eq!(cx.read_u32_le(at(1).offset(4)) & !31, attrs);
            assert_eq!(
                cx.read_u32_le(at(1).offset(8)),
                (1 << 16) | u32::from(first)
            );
        });
        ctl.reclaim(&s, Engine::Transmit).unwrap();
        process(&s, &mut ctl, &mut plane, |event| {
            let Report::Sent(tx) = event else {
                panic!("completion")
            };
            assert_eq!(tx.id, id);
        })
        .unwrap();
    }
    assert_clean(&s);
}

#[test]
fn tx_download_length_tracks_the_current_firmware() {
    // Same CE and packet mappings, newer firmware followed by an
    // older peer without service 176. Only the TX_FRM field changes.
    let profile = Profile::ADRASTEA;
    let (s, mut ctl) = profile_world(ModelConfig::firmware(), &config(), profile);
    let mut fw = Fw::new(s.alloc(1024, 64), htt::Format::Ethernet);
    let mut plane = profile_data(&s, SETTINGS, profile);
    let mut mapped = s.alloc(61, 4);
    let header = Header {
        dst: MacAddr([2, 3, 0, 1, 2, 3]),
        src: MacAddr([2, 6, 7, 8, 9, 0]),
        ethertype: ETH_P_IP,
    };
    mapped.write_bytes(0, &header.encode());
    let packet = Packet {
        fragments: &[Segment::new(mapped.bus_addr(), 61)],
        len: 61,
        vdev: 0,
        tid: 2,
        mode: Encapsulation::Ethernet,
        options: Options::NONE,
        checksum: false,
        frequency: None,
    };
    for (fault, uniform, length) in [
        (Inject::None, true, 81),
        (Inject::LegacyHttLength, false, 89),
    ] {
        s.with_device(|model, _| model.inject(fault));
        s.run(ctl.start(
            &s,
            &mut fw,
            &mut plane,
            &mut Scratch::new().workspace(),
            |_| Ok(()),
        ))
        .unwrap();
        assert_eq!(fw.advertisement().unwrap().services.enabled(176), uniform);
        s.with_device(|model, _| {
            model.inject(Inject::None);
            assert_eq!(model.radio().resources[43] & 0x8_0000 != 0, uniform);
            for tx in model.transfers() {
                assert_eq!(usize::from(tx.frame.u16_at(2)) + 8, tx.frame.len());
            }
        });
        mapped.sync_for_device(0, 61);
        let id = plane
            .transmit_ethernet(&mut ctl, &s, packet, header)
            .unwrap();
        s.with_device(|model, _| {
            let tx = model.transfers().last().unwrap();
            assert_eq!(tx.frame.len(), 89);
            assert_eq!(tx.frame.u16_at(2), length);
            assert_eq!(tx.frame[8], 1);
            assert_eq!(&tx.frame[28..42], &header.encode());
        });
        process(&s, &mut ctl, &mut plane, |report| {
            assert!(matches!(report, Report::Sent(tx) if tx.id == id));
        })
        .unwrap();
        assert_eq!(plane.pending(), 0);
        ctl.quiesce(&s).unwrap();
        assert_clean(&s);
        s.with_device(|m, _| m.reset());
        ctl.after_reset(&s);
        fw.after_reset();
        plane.after_reset(|_| panic!("unreleased TX"));
    }
}

proptest! {
    #[test]
    fn compact_length_and_ce_limit(
        adrastea: bool, uniform: bool, prefix in prop_oneof![1..=300u32, Just(u32::MAX)]
    ) {
        let profile = if adrastea { Profile::ADRASTEA } else { Profile::Ath10k };
        let (s, mut ctl) = profile_world(ModelConfig::default(), &config(), profile);
        bring_up(&s, &mut ctl);
        let mut htc = ctl.htc().clone();
        htc.set_uniform_htt_length(uniform);
        let mut body = [0; 20];
        body[0] = 1;
        let mut declared = None;
        let first = Segment::new(BusAddr(0x1000), prefix);
        let result = htc.send(Service::Htt, &body, Some(first), |_, transfer| {
            declared = Some(transfer.header.u16_at(2));
            Ok(())
        });
        let download = u64::from(prefix) + 28;
        prop_assert_eq!(result.is_ok(), download <= 256);
        let header = if adrastea && !uniform { 0 } else { 8 };
        prop_assert_eq!(declared.map(u64::from), (download <= 256).then_some(download - header));
        htc.send(Service::Htt, &wire::VERSION_REQ, None, |_, transfer| {
            declared = Some(transfer.header.u16_at(2));
            Ok(())
        }).unwrap();
        prop_assert_eq!(declared, Some(4));
    }

    #[test]
    fn rfs_and_ring_geometry(steering in any::<bool>(), extended in any::<bool>(), limit in any::<u8>(), minor in any::<u8>(), fill in 1..128u16) {
        let profile=Profile::Adrastea{steering,max_msdus:limit,extended};
        let layout=htt::Layout{fill,..SETTINGS.rx};
        let valid=(4..=32).contains(&limit);
        prop_assert_eq!(layout.valid_for(profile),valid);
        prop_assert_eq!(layout.bytes_for(profile),1024+2112*usize::from(fill));
        prop_assert_eq!(profile.rfs().is_ok(),valid);
        prop_assert_eq!(Version{major:3,minor}.supported_for(profile),minor>=31);
        let ring=wire::ring_for(profile,BusAddr(0x1000),BusAddr(0x2000),128,fill);
        prop_assert_eq!(ring.is_ok(),valid);
        if let Ok(command)=ring {
            prop_assert_eq!(command.u16_at(22),2112);
            prop_assert_eq!(command.u16_at(24),if extended {0xffff}else{0x0ff2});
            prop_assert_eq!(command.u16_at(26),fill);
            prop_assert_eq!(command.u16_at(30),138);
            prop_assert_eq!(profile.rfs(),Ok(Some([15,u8::from(steering),limit,0])));
        }
    }
}

/// Words that a phone's radio wrote for a frame to everybody, WPA3 with key 1.
#[test]
fn a_measured_descriptor_names_its_key() {
    let mut words = [0u32; 138];
    words[1] = 1 << 31;
    words[4..7].copy_from_slice(&[0x6454_287c, 0x007e_4072, 0]);
    words[12..17].copy_from_slice(&[0, 1, 0, 0, 0xc05e]);
    let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    let info = htt::Info::decode_for(Profile::ADRASTEA, &bytes[..], 0).unwrap();
    assert!(info.first && info.last);
    assert_eq!(info.cipher, Some((6, [0x72, 0x40, 0x7e, 0, 0, 0])));
    assert_eq!((info.key, info.tid), (Some(1), 0));
    // Nobody has measured where the other firmware has it.
    let other = htt::Info::decode_for(Profile::Ath10k, &bytes[..], 0).unwrap();
    assert_eq!((other.key, other.cipher), (None, info.cipher));
}
#[test]
fn protected_frames_name_their_key() {
    let (s, mut ctl, mut plane) = profile_data_world(SETTINGS, Profile::ADRASTEA);
    let frame = [0xff; 60];
    let sealed = |key, number| Reception {
        seal: Some((key, number)),
        ..Reception::ethernet(&frame)
    };
    let all = [
        sealed(0, 1),
        sealed(1, 0x0605_0403_0201),
        Reception::ethernet(&frame),
        Reception {
            last: false,
            ..sealed(2, 7)
        },
        Reception {
            first: false,
            ..sealed(3, 9)
        },
    ];
    s.with_device(|m, cx| {
        assert!(m.receive(cx, Engine::Data, Delivery::Ordered, &all, false));
    });
    let mut seen = Vec::new();
    process(&s, &mut ctl, &mut plane, |report| {
        if let Report::Received(rx) = report {
            seen.push((rx.info().key, rx.info().cipher));
        }
    })
    .unwrap();
    // Neither is valid in the later parts of an aggregate.
    let expected = [
        (Some(0), Some((6, [1, 0, 0, 0, 0, 0]))),
        (Some(1), Some((6, [1, 2, 3, 4, 5, 6]))),
        (None, None),
        (Some(2), Some((6, [7, 0, 0, 0, 0, 0]))),
        (None, None),
    ];
    assert_eq!(seen, expected);
    assert_clean(&s);
}
