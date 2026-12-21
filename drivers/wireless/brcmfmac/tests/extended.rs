//! TXPOST negotiation, transport checksum and descriptor reuse.
mod common;
use brcmfmac::{
    Arena, Buffer, Checksum, Completion, Control, Device, Fault, Flow, FlowState, HostFrame,
    Invalid, Offloads, Packet, Poll, Ring, Slot, State, TxTags, Unsupported, Wake,
    wire::post::Receive,
};
use brcmfmac_model::{ModelConfig, SHARED};
use common::*;
use eth::frame::{ETH_P_IP, ETH_P_IPV6, Header};
use hw::{DmaBuffer, Segment};
use proptest::prelude::*;
use raw_ip::{self, Checksum as Mode, Status};

const BOTH: TxTags = TxTags::ART.with(TxTags::CHECKSUM);
fn supported() -> ModelConfig {
    ModelConfig {
        flags2: 0x0060_0000,
        tags: 0x0e,
        ..ModelConfig::default()
    }
}
#[test]
fn negotiate_all_strides_and_common_ring_layouts() {
    for (tags, width) in [
        (TxTags::NONE, 48),
        (TxTags::CHECKSUM, 56),
        (TxTags::ART, 80),
        (BOTH, 88),
    ] {
        let (s, ctrl, _) = booted(supported());
        let shared = ctrl.shared().unwrap();
        assert_eq!(shared.extensions(), BOTH);
        let baseline = Arena::new(&shared, DEPTHS, 4).unwrap();
        let extended = Arena::with_tags(&shared, DEPTHS, 4, tags).unwrap();
        for n in 0..5 {
            assert_eq!(baseline.ring(n), extended.ring(n));
        }
        let mut end = 0;
        for n in 5..9 {
            let (offset, depth, item) = extended.ring(n).unwrap();
            assert_eq!(item, width);
            assert!(offset >= end && offset % 128 == 0);
            end = offset + usize::from(depth) * item;
        }
        assert!(extended.bytes() >= end);
        let mut flows = [Flow::EMPTY; 4];
        let mut slots = [Slot::EMPTY; 8];
        let mut d = Device::new(ctrl, s.alloc(extended.bytes(), 128), &mut flows, &mut slots);
        d.start_extended(&s, DEPTHS, Wake::None, tags).unwrap();
        assert_eq!(d.arena(), Some(&extended));
        let (host, tags3) = s.with_device(|m, _| (m.word(SHARED + 84), m.word(SHARED + 116)));
        assert_eq!(host & (1 << 27) != 0, !tags.is_empty());
        assert_eq!(host & (1 << 24) != 0, tags.contains(TxTags::CHECKSUM));
        assert_eq!(tags3, tags.0);
        assert_eq!(d.create(&s, KEY), Ok(2));
        assert!(matches!(
            d.poll(&s, Ring::Control),
            Ok(Poll::Item(Completion::Flow {
                state: FlowState::Open,
                ..
            }))
        ));
    }
}
#[test]
fn reject_unadvertised_extensions_and_short_arena_without_claiming_dma() {
    let (s, ctrl, _) = booted(ModelConfig::default());
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 2];
    let mut d = Device::new(ctrl, s.alloc(4096, 128), &mut flows, &mut slots);
    assert_eq!(
        d.start_extended(&s, DEPTHS, Wake::None, TxTags::ART),
        Err(Unsupported::Ipc.into())
    );
    assert_eq!(d.controller().state(), State::Ready);
    d.start(&s, DEPTHS, Wake::None).unwrap();
    let (s, ctrl, _) = booted(supported());
    let shared = ctrl.shared().unwrap();
    assert_eq!(
        Arena::with_tags(&shared, DEPTHS, 1, TxTags(4)),
        Err(Unsupported::Ipc.into())
    );
    let base = Arena::new(&shared, DEPTHS, 2).unwrap();
    let mut flows = [Flow::EMPTY; 2];
    let mut slots = [Slot::EMPTY; 2];
    let mut d = Device::new(ctrl, s.alloc(base.bytes(), 128), &mut flows, &mut slots);
    assert_eq!(
        d.start_extended(&s, DEPTHS, Wake::None, BOTH),
        Err(Invalid::Dma.into())
    );
    assert_eq!(s.with_device(|m, _| m.ready()), 0);
    d.start(&s, DEPTHS, Wake::None).unwrap();
}
fn packet(v6: bool, tcp: bool) -> Vec<u8> {
    let ip = if v6 { 40 } else { 20 };
    let mut bytes = vec![0u8; ip + if tcp { 24 } else { 8 } + 5];
    bytes[0] = if v6 { 0x60 } else { 0x45 };
    bytes[if v6 { 6 } else { 9 }] = if tcp { 6 } else { 17 };
    bytes[if v6 { 7 } else { 8 }] = 64;
    bytes[ip - 1] = 2;
    bytes[if v6 { 23 } else { 15 }] = 1;
    bytes[ip..ip + 4].copy_from_slice(&[1, 2, 3, 4]);
    if tcp {
        bytes[ip + 12] = 0x60;
    }
    let n = bytes.len();
    bytes[n - 5..].copy_from_slice(b"hello");
    raw_ip::repair(&mut bytes, Mode::Partial).unwrap();
    bytes
}
fn header(v6: bool) -> Header {
    Header {
        ethertype: if v6 { ETH_P_IPV6 } else { ETH_P_IP },
        ..HEADER
    }
}
#[test]
fn checksum_roundtrip_then_wrap_without_reusing_a_tag() {
    for tags in [TxTags::CHECKSUM, BOTH] {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let (s, ctrl, _) = booted(supported());
        let mut d = Device::new(ctrl, s.alloc(4096, 128), &mut flows, &mut slots);
        d.start_extended(&s, DEPTHS, Wake::None, tags).unwrap();
        d.create(&s, KEY).unwrap();
        d.poll(&s, Ring::Control).unwrap();
        let mut dma = s.alloc(128, 64);
        for i in 0..8 {
            let (v6, tcp) = (i & 1 == 1, i & 2 == 2);
            let bytes = packet(v6, tcp);
            let checksum = Checksum::partial(&bytes[..]).unwrap();
            assert_eq!(
                checksum.tag(),
                [
                    1,
                    0x20 | if v6 { 2 } else { 1 } | if tcp { 4 } else { 8 },
                    if v6 { 40 } else { 20 },
                    if tcp { 24 } else { 8 }
                ]
            );
            let h = header(v6);
            let p = Segment::new(dma.bus_addr(), bytes.len() as u32);
            dma.write_bytes(0, &bytes);
            dma.sync_for_device(0, bytes.len());
            if i < 4 {
                assert_eq!(
                    d.transmit_checksum(&s, 2, &header(!v6), 3, (p, checksum), i),
                    Err(Invalid::Frame.into())
                );
                assert_eq!(
                    d.transmit_checksum(&s, 2, &h, 3, (segment(&dma), checksum), i),
                    Err(Invalid::Frame.into())
                );
                d.transmit_checksum(&s, 2, &h, 3, (p, checksum), i).unwrap();
            } else {
                d.transmit(&s, 2, &h, 3, p, i).unwrap();
            }
            assert!(
                matches!(d.poll(&s,Ring::Transmit),Ok(Poll::Item(Completion::Transmit{status:0,cookie,..}))if cookie==i)
            );
            s.with_device(|m, _| {
                let post = m.tx_posts.last().unwrap();
                let frame = m.transmitted.last().unwrap();
                assert_eq!(post.len(), tags.item_bytes());
                if i < 4 {
                    assert_eq!(post[48..52], checksum.tag());
                    assert_eq!(raw_ip::verify(&frame[14..]), Ok(Status::Valid));
                } else {
                    assert!(post[48..].iter().all(|&b| b == 0));
                    assert_eq!(frame[14..], bytes);
                }
            });
        }
    }
}
#[test]
fn reject_mismatched_seed_padding_and_ipv6_extension_headers() {
    let mut datagram = packet(false, false);
    datagram[26] ^= 1;
    assert_eq!(Checksum::partial(&datagram[..]), Err(Invalid::Frame.into()));
    let mut datagram = packet(true, true);
    datagram.push(0);
    assert!(Checksum::partial(&datagram[..]).is_err());
    let mut datagram = packet(true, false);
    datagram[6] = 60;
    datagram.splice(40..40, [17, 0, 0, 0, 0, 0, 0, 0]);
    raw_ip::repair(&mut datagram, Mode::Partial).unwrap();
    assert!(Checksum::partial(&datagram[..]).is_err());
}
#[test]
fn checked_ethernet_and_unexpected_radio_never_share_framing() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    let dma = s.alloc(128, 64);
    for flags in [0u16, 1, 0x800, 0x801, 2, 0x802] {
        dma.sync_for_device(0, 128);
        d.post(&s, Buffer::Receive, segment(&dma), 55).unwrap();
        assert!(s.with_device(|m, cx| m.receive_with_flags(cx, 0, b"data", 0, flags)));
        let Poll::Item(c) = d.poll(&s, Ring::Receive).unwrap() else {
            panic!("rx completion")
        };
        let expected = if flags & 2 == 0 {
            Receive::Ethernet {
                checked: flags & 0x800 != 0,
            }
        } else {
            Receive::Radio(wondertap::Fragment::Single)
        };
        assert_eq!(c.receive_kind(), Some(expected));
    }
}
proptest! {
    #[test]
    fn extension_bounds(flags in any::<u32>(),advertised in any::<u32>(),bytes in proptest::collection::vec(any::<u8>(),0..128)){
        let t=TxTags::advertised(flags,advertised);
        prop_assert_eq!(t.contains(TxTags::CHECKSUM),flags&0x0060_0000==0x0060_0000);
        prop_assert_eq!(t.contains(TxTags::ART),flags&0x0040_0000!=0 && advertised&8!=0);
        prop_assert!(matches!(t.item_bytes(),48|56|80|88));
        if let Ok(tag)=Checksum::partial(&bytes[..]){
            let h=raw_ip::Headers::parse(&bytes[..]).unwrap();
            prop_assert_eq!(h.packet().total(),bytes.len());
            prop_assert_eq!(usize::from(tag.tag()[2]),h.ip_len());
        }
    }
}

#[test]
fn host_llc_negotiation_full_frames_checksums_and_restart() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, ctrl, pci) = booted(supported());
    let mut radio = Device::new(ctrl, s.alloc(4096, 128), &mut flows, &mut slots);
    radio.start_extended(&s, DEPTHS, Wake::None, BOTH).unwrap();
    let mut control = Control::new(s.alloc(256, 128), s.alloc(256, 128));
    s.with_device(|m, _| {
        let mut peer = brcmfmac_model::Station::new(KEY.source.0, vec![]);
        peer.values
            .insert((0, String::from("cap")), b"cfg host_sfhllc rco \0".to_vec());
        m.station = Some(peer);
    });
    radio.create(&s, KEY).unwrap();
    radio.poll(&s, Ring::Control).unwrap();
    let mut dma = s.alloc(256, 64);
    let initial = HostFrame::prepare(HEADER, &mut dma, 0, 1, None).unwrap();
    assert_eq!(
        radio.transmit_llc(&s, 2, initial, 3, 0),
        Err(Unsupported::Ipc.into())
    );
    assert_eq!(radio.outstanding().count(), 0);
    let mut cap = [0; 64];
    let offloads = s
        .run(
            control
                .session(&mut radio, &s, 0, |_| panic!())
                .discover_offloads(&mut cap),
        )
        .unwrap();
    assert_eq!(
        offloads,
        Offloads {
            host_llc: true,
            rx_checksum: true
        }
    );
    assert_eq!(
        radio.record_offloads(b"rco host_sfh"),
        Err(Fault::Response { code: 262 }.into())
    );
    assert_eq!(radio.offloads(), offloads);
    for i in 0u64..8 {
        let (v6, tcp) = (i & 1 == 1, i & 2 == 2);
        let mut eth = header(v6);
        let bytes = packet(v6, tcp);
        let cso = (i < 4).then(|| Checksum::partial(&bytes[..]).unwrap());
        if i >= 4 {
            eth.ethertype = [0x80f3, 0x8137, 0x8100, 0x888e][i as usize - 4];
        }
        dma.write_bytes(32 + HostFrame::PREFIX, &bytes);
        let frame = HostFrame::prepare(eth, &mut dma, 32, bytes.len(), cso).unwrap();
        assert_eq!(
            frame.segment(),
            Segment::new(dma.bus_addr_at(32), 22 + bytes.len() as u32)
        );
        assert_eq!(
            radio.transmit_llc(&s, 2, frame, 8, i),
            Err(Invalid::Frame.into())
        );
        let id = radio.transmit_llc(&s, 2, frame, 3, i).unwrap();
        assert_eq!(
            radio.outstanding().collect::<Vec<_>>(),
            vec![(
                id,
                Packet::Transmit {
                    flow: 2,
                    segment: frame.segment(),
                    cookie: i
                }
            )]
        );
        assert!(
            matches!(radio.poll(&s,Ring::Transmit),Ok(Poll::Item(Completion::Transmit{status:0,cookie,..}))if cookie==i)
        );
        s.with_device(|m, _| {
            let post = m.tx_posts.last().unwrap();
            assert_eq!(post[8..22], eth.encode());
            assert_eq!(post[22], 0x71);
            let tx = m.transmitted.last().unwrap();
            assert_eq!(tx[..14], eth.encode());
            if i < 4 {
                assert_eq!(raw_ip::verify(&tx[14..]), Ok(Status::Valid));
            } else {
                assert_eq!(tx[14..], bytes);
            }
        });
    }
    let stop = HostFrame::prepare(HEADER, &mut dma, 0, 1, None).unwrap();
    let token = radio.transmit_llc(&s, 2, stop, 3, 8).unwrap();
    s.run(radio.stop(&s, &pci)).unwrap();
    let mut returned = vec![];
    assert_eq!(
        radio.drain_stopped(|id, packet| returned.push((id, packet))),
        Ok(None)
    );
    assert_eq!(
        returned,
        vec![(
            token,
            Packet::Transmit {
                flow: 2,
                segment: stop.segment(),
                cookie: 8
            }
        )]
    );
    assert_eq!(radio.offloads(), Offloads::default());
}

#[test]
fn host_llc_preflight_and_capability_boundaries() {
    use hw::BusAddr;
    let parsed = Offloads::parse(b" host_sfhllc2 rco_v0\0 host_sfhllc rco ").unwrap();
    assert_eq!(parsed, Offloads::default());
    assert_eq!(
        Offloads::parse(b"rco\thost_sfhllc\0"),
        Ok(Offloads {
            host_llc: true,
            rx_checksum: true
        })
    );
    for invalid in [&b""[..], b"rco", b"host_sfhllc \xff\0"] {
        assert_eq!(
            Offloads::parse(invalid),
            Err(Fault::Response { code: 262 }.into())
        );
    }
    let (s, _, _) = booted(supported());
    let mut dma = s.alloc(128, 16);
    dma.write_bytes(0, &[0x99; 128]);
    for (off, body) in [(0, 0), (usize::MAX, 1), (1, usize::MAX), (80, 27)] {
        assert!(HostFrame::prepare(HEADER, &mut dma, off, body, None).is_err());
    }
    let sum = Checksum::partial(&packet(false, true)[..]).unwrap();
    assert_eq!(
        HostFrame::prepare(header(true), &mut dma, 1, 49, Some(sum)),
        Err(Invalid::Frame.into())
    );
    let mut unchanged = [0; 128];
    dma.read_bytes(0, &mut unchanged);
    assert_eq!(unchanged, [0x99; 128]);
    for (addr, len) in [(1, 22), (1, 65536), (u64::MAX - 22, 23)] {
        assert_eq!(
            HostFrame::new(HEADER, Segment::new(BusAddr(addr), len), None),
            Err(Invalid::Frame.into())
        );
    }
    let s = Segment::new(BusAddr(16), 65535);
    let mut invalid = HEADER;
    invalid.ethertype = 1500;
    assert_eq!(HostFrame::new(invalid, s, None), Err(Invalid::Frame.into()));
    assert_eq!(
        HostFrame::new(HEADER, s, None).unwrap().prefix()[12..14],
        65521u16.to_be_bytes()
    );
}

proptest! {
    #[test]
    fn host_llc_prefix(ty in 0x600u16..=u16::MAX, n in 23u32..=65535) {
        let eth=Header{ethertype:ty,..HEADER};
        let frame=HostFrame::new(eth,Segment::new(hw::BusAddr(16),n),None).unwrap();
        let bytes=frame.prefix();
        prop_assert_eq!(&bytes[..12],&eth.encode()[..12]);
        prop_assert_eq!(&bytes[12..14],&((n-14) as u16).to_be_bytes());
        prop_assert_eq!(&bytes[14..20],&[0xaa,0xaa,3,0,0,if matches!(ty,0x80f3|0x8137){248}else{0}]);
        prop_assert_eq!(&bytes[20..],&ty.to_be_bytes());
    }
}
