//! Audio descriptors, address layout and request vectors.
use proptest::prelude::*;
use qcom_uaudio::{
    Descriptors, Direction, Endpoint, Format, Request, Speed, Token, Window,
    descriptor::basic,
    wire::{REQUEST, interval},
};
use qcom_uaudio_model::{CONFIG, PAGE, PLAY, resources};
use usb_audio::PcmFormats;
#[test]
fn matches_class_host_formats() {
    for (code, fmt) in [
        (0, PcmFormats::S8),
        (1, PcmFormats::U8),
        (2, PcmFormats::S16_LE),
        (3, PcmFormats::S16_BE),
        (10, PcmFormats::S24_3LE),
        (11, PcmFormats::S24_3BE),
        (14, PcmFormats::S32_LE),
    ] {
        let format = Format::decode(code).unwrap();
        assert_eq!(format.pcm_mask(), fmt.0);
        assert_eq!(Some(u32::from(format.width())), fmt.sample_bytes());
    }
    assert!(Format::decode(18).is_err());
}
#[test]
fn sample_bits_and_packet_limits() {
    let mut d = resources(PLAY.token, PAGE * 2, false).descriptors;
    d.subslot = 4;
    d.bits = 32;
    let pcm = Request {
        format: Format::S24Le,
        ..PLAY
    };
    assert!(d.check(pcm, Speed::High).is_err());
    d.bits = 24;
    d.check(pcm, Speed::High).unwrap();
    d.data.descriptor.max_packet_size = 1024;
    let frame = Request {
        interval_us: Some(1000),
        ..pcm
    };
    assert!(d.check(frame, Speed::Full).is_err());
    d.data.descriptor.max_packet_size = 0x800 | 0x64;
    d.check(pcm, Speed::High).unwrap();
    assert!(d.check(pcm, Speed::Super).is_err());
    assert!(d.check(frame, Speed::Full).is_err());
    d.data.descriptor.max_packet_size = 1025;
    assert!(d.check(pcm, Speed::High).is_err());
}
#[test]
fn rates_and_intervals() {
    assert_eq!(interval(Speed::Full, 1000), Ok(0));
    assert_eq!(interval(Speed::High, 1_000), Ok(3));
    assert_eq!(interval(Speed::Super, 125 << 15), Ok(15));
    for bad in [0, 124, 126, 375, 125 << 16, u32::MAX] {
        assert!(interval(Speed::High, bad).is_err());
    }
    assert!(interval(Speed::Low, 1000).is_err());
}
#[test]
fn class_two_and_basic_audio() {
    let ctrl = [9, 36, 1, 0, 2, 1, 9, 0, 0];
    let alt = [
        9, 4, 4, 1, 1, 1, 2, 0x20, 0, 16, 36, 1, 1, 0, 1, 1, 0, 0, 0, 2, 3, 0, 0, 0, 0, 6, 36, 2,
        1, 2, 16, 7, 5, 2, 5, 0xc0, 0, 1,
    ];
    let d = Descriptors::parse(&ctrl, &alt, 2, None, None).unwrap();
    d.check(PLAY, Speed::High).unwrap();
    assert_eq!(d.delay, None);
    assert_eq!(d.revision, Some(0x200));
    assert_eq!(d.data.encode(), [7, 5, 2, 5, 0xc0, 0, 1, 0, 0]);
    for n in 0..alt.len() {
        assert!(Descriptors::parse(&ctrl, &alt[..n], 2, None, None).is_err());
    }
    let basic_alt = [9, 4, 4, 1, 1, 1, 2, 0x30, 0, 7, 5, 2, 5, 0x26, 1, 1];
    let b = Descriptors::parse(&[], &basic_alt, 2, None, Some(0x22)).unwrap();
    assert_eq!((b.subslot, b.channels, b.bits), (3, 2, 24));
    assert!(b.check(PLAY, Speed::High).is_err());
    assert!(Descriptors::parse(&[], &basic_alt, 2, None, Some(1)).is_err());
    assert_eq!(basic(0x90), Some((3, 1)));
    assert_eq!(basic(0x62), Some((2, 1)));
    assert_eq!(basic(0xc4), Some((2, 2)));
    assert_eq!(basic(0x123), None);
}
#[test]
fn misaligned_or_aliased_memory() {
    let mut r = resources(PLAY.token, PAGE * 2, false);
    let w = CONFIG.window;
    let p = w.plan(0, PLAY, &r).unwrap();
    assert_eq!(p.data.iova, w.base + w.page);
    assert_eq!(p.transfer.iova, w.base + 3 * w.page);
    assert_eq!(w.buffer_bytes(u32::MAX), Ok(24 * PAGE));
    assert_eq!(w.buffer_bytes(0), Ok(PAGE));
    assert!(w.end(usize::MAX).is_err());
    r.transfer.physical = r.data.physical;
    assert!(w.plan(0, PLAY, &r).is_err());
    r.transfer.physical = 1;
    assert!(w.plan(0, PLAY, &r).is_err());
    r.transfer.physical = u64::MAX - u64::from(PAGE) + 1;
    assert!(w.plan(0, PLAY, &r).is_err());
    let w = Window {
        base: 0xffff_f000,
        ..w
    };
    assert!(w.end(1).is_err());
}
#[test]
fn qmi_request_required_fields() {
    let mut raw = [0; REQUEST];
    let n = PLAY.encode(&mut raw, 42).unwrap();
    assert_eq!(n, REQUEST);
    let msg = qmi::Message::parse(&raw).unwrap();
    assert_eq!(msg.u32(2), Ok(0x2_0000));
    assert_eq!(msg.u32(0x10), Ok(2));
    assert_eq!(msg.u32(0x12), Ok(48_000));
    assert_eq!(Request::parse(msg), Ok(PLAY));
    raw[7] = 0x70;
    assert!(Request::parse(qmi::Message::parse(&raw).unwrap()).is_err());
    raw[7] = 1;
    raw[11] = 4;
    assert!(Request::parse(qmi::Message::parse(&raw).unwrap()).is_err());
}
proptest! {
    #[test]
    fn packet_rounding(rate in 1..=u32::MAX,interval in 1..=16u8,channels in 1..=255u8,subslot in 1..=4u8,full in any::<bool>()){
        let speed=if full{Speed::Full}else{Speed::High};
        let periods=if full{1_000_u64}else{8_000};
        let peak=u64::from(rate)<<(interval-1);
        let frame=u64::from(channels)*u64::from(subslot);
        let packet=qcom_uaudio::descriptor::nominal_payload(speed,interval,rate,channels,subslot);
        if let Ok(n)=packet {
            let bytes=u64::from(n);
            prop_assert!(bytes>0 && bytes%frame==0);
            let frames=bytes/frame;
            prop_assert!(frames*periods>=peak);
            prop_assert!((frames-1)*periods<peak);
        }else{
            prop_assert!(peak>(u64::from(u32::MAX)/frame)*periods);
        }
    }
    #[test]
    fn token_roundtrip(card in any::<u16>(),device in any::<u8>(),tx in any::<bool>()){
        let t=Token{card,device,direction:if tx{Direction::Playback}else{Direction::Capture}};
        prop_assert_eq!(Token::decode(t.encode()),Ok(t));
    }
    #[test]
    fn descriptor_boundaries(b in prop::collection::vec(any::<u8>(),0..80)){
        if let Ok(ep)=Endpoint::parse(&b){
            let bytes=ep.encode();prop_assert_eq!(&bytes[..b.len()],b.as_slice());
        }
        if let Ok(d)=Descriptors::parse(&b,&b,1,None,Some(0x22)){
            prop_assert!(d.channels!=0&&d.subslot!=0);
        }
    }
    #[test]
    fn request_roundtrip(n in any::<u32>(),channels in 1u32..=255,rate_hz in 1u32..200_000,interval_us in prop::option::of(any::<u32>()),fmt in 0u32..18){
        let req=Request{buffer_bytes:n,format:Format::decode(fmt).unwrap(),channels,rate_hz,interval_us,..PLAY};
        let mut b=[0;REQUEST];
        let used=req.encode(&mut b,31).unwrap();
        prop_assert_eq!(Request::parse(qmi::Message::parse(&b[..used]).unwrap()),Ok(req));
    }
    #[test]
    fn page_rounding(req in any::<u32>(),shift in 12u32..=16){
        let page=1<<shift;
        let w=Window{base:page,page,sid:5};
        let bytes=w.buffer_bytes(req).unwrap();
        prop_assert_eq!(bytes%page,0);
        prop_assert_eq!(bytes,(req.div_ceil(page)).clamp(1,24)*page);
    }
}

#[test]
fn capacity_and_clock() {
    use qcom_uaudio::descriptor::nominal_payload;
    assert_eq!(nominal_payload(Speed::Full, 1, 44_100, 2, 2), Ok(180));
    assert_eq!(nominal_payload(Speed::High, 1, 44_100, 2, 2), Ok(24));
    assert_eq!(nominal_payload(Speed::High, 4, 48_000, 2, 3), Ok(288));
    assert!(nominal_payload(Speed::High, 0, 1, 1, 1).is_err());
    assert!(nominal_payload(Speed::Full, 16, u32::MAX, 255, 4).is_err());
    let mut d = resources(PLAY.token, 2 * PAGE, false).descriptors;
    d.data.descriptor.max_packet_size = 23;
    assert!(d.check(PLAY, Speed::High).is_err());
    d.data.descriptor.max_packet_size = 24;
    d.check(PLAY, Speed::High).unwrap();
    let b = Descriptors::parse(
        &[],
        &[9, 4, 4, 1, 1, 1, 2, 0x30, 0, 7, 5, 2, 5, 0xc4, 0, 4],
        2,
        None,
        Some(0x22),
    )
    .unwrap();
    let r = Request {
        interval_us: Some(1_000),
        ..PLAY
    };
    assert!(
        b.check(
            Request {
                rate_hz: 44_100,
                ..r
            },
            Speed::High
        )
        .is_err()
    );
    b.check(r, Speed::High).unwrap();
}

#[test]
fn class_association_and_boundary() {
    use usb::config::{Configuration, ParseContext};
    use usb_model::audio::{Uac1Speaker, Uac2Interface};
    let ctx = ParseContext::new(Speed::High, 0x0200);
    let mut raw = Uac2Interface::device().config_descriptor();
    let parse = |b: &[u8]| Configuration::<8, 16>::parse(b, b.len(), ctx).unwrap();
    let c = parse(&raw);
    let d = Descriptors::from_configuration(&c, 0, 1, 2, 1, Some(0x81)).unwrap();
    assert_eq!((d.revision, d.subslot, d.bits), (Some(0x200), 2, 16));
    assert!(Descriptors::from_configuration(&c, 0, 1, 2, 1, None).is_err());
    assert!(Descriptors::from_configuration(&c, 0, 1, 2, 1, Some(0x82)).is_err());
    assert!(Descriptors::from_configuration(&c, 2, 1, 2, 1, Some(0x81)).is_err());
    let small = Configuration::<8, 16, 80>::parse(raw.as_slice(), raw.len(), ctx).unwrap();
    assert!(Descriptors::from_configuration(&small, 0, 1, 2, 1, Some(0x81)).is_err());
    let full = Configuration::<4, 1>::parse(raw.as_slice(), raw.len(), ctx).unwrap();
    assert!(Descriptors::from_configuration(&full, 0, 1, 2, 1, Some(0x81)).is_err());
    // IAD shortened so the control and stream are in separate functions.
    assert_eq!(&raw[9..13], &[8, 11, 0, 3]);
    raw[12] = 1;
    assert!(Descriptors::from_configuration(&parse(&raw), 0, 1, 2, 1, Some(0x81)).is_err());
    let mut speaker = Uac1Speaker::device().config_descriptor();
    let ctl = |b: &[u8]| {
        Configuration::<8, 16>::parse(b, b.len(), ParseContext::new(Speed::Full, 0x0110)).unwrap()
    };
    let c = ctl(&speaker);
    Descriptors::from_configuration(&c, 0, 1, 1, 1, None).unwrap();
    // UAC1 AC header lists a different AS interface.
    speaker[c.interface(0, 0).unwrap().extra.start + 8] = 2;
    assert!(Descriptors::from_configuration(&ctl(&speaker), 0, 1, 1, 1, None).is_err());
}

#[test]
fn last_page_requires_a_representable_tagged_end() {
    let mut w = Window {
        base: 0xfffe_5000,
        page: 4096,
        sid: 0xffff_fffe,
    };
    assert_eq!(w.end(1), Ok(1 << 32));
    w.sid = u32::MAX;
    assert!(w.end(1).is_err());
    let r = resources(PLAY.token, 2 * PAGE, false);
    let mut plan = CONFIG.window.plan(0, PLAY, &r).unwrap();
    let bytes = plan.encode(w.sid).unwrap();
    assert_eq!(bytes[4..8], [0xff; 4]);
    plan.transfer.iova = 0xffff_e000;
    assert!(plan.encode(w.sid).is_err());
    assert!(plan.encode(w.sid - 1).is_ok());
    plan.transfer.iova = 0xffff_f000;
    assert!(plan.encode(0).is_err());
    plan.transfer.iova = 0x2000;
    plan.transfer.backing.bus.len = 0;
    assert!(plan.encode(0).is_err());
    plan.transfer.backing.bus.len = PAGE;
    plan.transfer.backing.bus.addr = hw::BusAddr(u64::MAX - 7);
    assert!(plan.encode(0).is_err());
}
proptest! {
    #[test]
    fn full_extent_tag(sid:u32,iova:u32,len:u32){
        let mut mapping=CONFIG.window.plan(0,PLAY,&resources(PLAY.token,2*PAGE,false)).unwrap().transfer;
        mapping.iova=iova;
        mapping.backing.bus.len=len;
        let tagged=mapping.tagged(sid);
        let end=u128::from(iova)+u128::from(len);
        let large=(u128::from(sid)<<32)+end;
        prop_assert_eq!(tagged.is_ok(),len>0&&end<=(1<<32)&&large<=u128::from(u64::MAX));
        if let Ok(base)=tagged{
            prop_assert_eq!(base,u64::from(iova)|(u64::from(sid)<<32));
        }
    }
}
