//! DSI message framing, panel state and link bandwidth.
use dsi::{Channel, Client, Dsi, Error, Flags, Format, Response, dcs, link::Lanes, packet, ty};
use dsi_model::{CHANNEL, CLIENT, LINK, Panel, bus};
use hw::error::Kind;
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
#[test]
fn write_and_read() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    s.run(CLIENT.write(&mut b, &s, &[dcs::SLEEP_OUT])).unwrap();
    s.run(CLIENT.write(&mut b, &s, &[dcs::DISPLAY_ON])).unwrap();
    s.run(CLIENT.brightness(&mut b, &s, 0x1234)).unwrap();
    assert_eq!(b.log[0].kind, ty::DCS_SHORT);
    assert_eq!(b.log[2].kind, ty::DCS_LONG);
    assert_eq!(b.log[2].data, [0x51, 0x12, 0x34]);
    let mut bytes = [0; 3];
    assert_eq!(
        s.run(CLIENT.read(&mut b, &s, dcs::GET_POWER, &mut bytes)),
        Ok(1)
    );
    assert_eq!(bytes[0], 0x9c);
    assert_eq!(
        s.run(CLIENT.read(&mut b, &s, dcs::READ_BRIGHTNESS, &mut bytes)),
        Ok(2)
    );
    assert_eq!(bytes[..2], [0x12, 0x34]);
    b.target::<Panel>(CHANNEL)
        .unwrap()
        .replies
        .insert(dcs::GET_ID, vec![0x5a, 0x12, 0x33]);
    s.run(CLIENT.max_return(&mut b, &s, 3)).unwrap();
    assert_eq!(
        s.run(CLIENT.read(&mut b, &s, dcs::GET_ID, &mut bytes)),
        Ok(3)
    );
    assert_eq!(bytes, [0x5a, 0x12, 0x33]);
    let err = s.run(CLIENT.read(&mut b, &s, dcs::GET_ID, &mut bytes[..2]));
    assert_eq!(err, Err(Kind::Device));
    b.inject(0, Kind::Gone);
    assert_eq!(s.run(CLIENT.write(&mut b, &s, &[0x11])), Err(Kind::Gone));
}
#[test]
fn limits() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    for (kind, data, rx) in [
        (ty::DCS_SHORT, &[0x51, 1][..], 0),
        (ty::DCS_LONG, &[], 0),
        (ty::PPS, &[0; 127], 0),
        (ty::MAX_RETURN, &[0, 0], 0),
        (ty::READ_1, &[1], 0),
        (ty::READ_2, &[1], 1),
        (ty::DCS_PARAM, &[0x55], 1),
        (ty::LONG, &vec![0; 65536], 0),
        (0xff, &[], 0),
    ] {
        assert!(
            s.run(b.transfer(&s, CLIENT.message(kind, data), &mut [0; 1][..rx]))
                .is_err()
        );
    }
    assert!(CLIENT.message(ty::DCS_SHORT, &[0x11, 0]).header(0).is_ok());
    assert_eq!(b.log.len(), 0);
    assert!(Channel::new(4).is_none());
    assert_eq!(packet::crc(b"123456789"), 0x6f91);
}
#[test]
fn replies() {
    for (id, dcs, len) in [
        (0x11, false, 1),
        (0x12, false, 2),
        (0x21, true, 1),
        (0x22, true, 2),
    ] {
        let mut bytes = [id, 0x52, 0x84, 0];
        bytes[3] = packet::ecc(u32::from_le_bytes(bytes));
        let payload = Response::parse(&bytes, CHANNEL, dcs).unwrap();
        assert_eq!(payload, &bytes[1..=len]);
        assert!(Response::parse(&bytes, CHANNEL, !dcs).is_err());
        bytes[3] ^= 4;
        assert_eq!(Response::parse(&bytes, CHANNEL, dcs), Err(Error::Ecc));
    }
    assert_eq!(Response::decode(2, CHANNEL, true), Ok(Response::Ack));
    assert_eq!(
        Response::decode(0x12_3402, CHANNEL, true),
        Err(Error::Ack(0x1234))
    );
    assert_eq!(Response::decode(0x41, CHANNEL, true), Err(Error::Channel));
}
#[test]
fn timings() {
    assert_eq!(LINK.mode.vrefresh(), 60);
    assert_eq!(LINK.lane_rate(), Ok(199_584_000));
    assert_eq!(LINK.active_rate(), Ok(138_240_000));
    assert_eq!(LINK.row_bytes(), Ok(2400));
    let mut config = LINK;
    config.format = Format::Rgb666;
    assert_eq!(config.row_bytes(), Ok(1800));
    config.format = Format::Rgb888;
    config.compression = Some(dsc::Config {
        geometry: dsc::Geometry {
            width: 800,
            height: 480,
            slice_width: 400,
            slice_height: 16,
        },
        version: dsc::Version::V1_2,
        profile: dsc::Profile::Rgb444,
        id: 0,
    });
    assert_eq!(config.row_bytes(), Ok(800));
    assert_eq!(config.lane_rate(), Ok(66_528_000));
    config.mode.hdisplay = 700;
    assert_eq!(config.validate(), Err(Error::Compression));
    config.mode.htotal = 888;
    config.mode.hsync_end = 999;
    assert_eq!(config.validate(), Err(Error::Timing));
    config.lanes = 5;
    assert_eq!(config.validate(), Err(Error::Lanes));
    assert_eq!(Lanes::new([0, 2, 1, 3]).unwrap().mask(2), Ok(5));
    assert!(Lanes::new([1, 2, 1, 0]).is_err());
}
#[test]
fn futures() {
    let mut b = bus();
    let hal = hw::NopHal::new();
    let mut reply = [0; 2];
    {
        let f = CLIENT.write(&mut b, &hal, &[0x11]);
        hw::testing::assert_send(&f);
        println!("write {}", size_of_val(&f));
    }
    {
        let f = CLIENT.read(&mut b, &hal, 0x0a, &mut reply);
        hw::testing::assert_send(&f);
        println!("read {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn parity(word:u32){
        let mut ecc=0;
        for (i,v) in [0x7,0xb,0xd,0xe,0x13,0x15,0x16,0x19,0x1a,0x1c,0x23,0x25,0x26,0x29,0x2a,0x2c,0x31,0x32,0x34,0x38,0x1f,0x2f,0x37,0x3b].into_iter().enumerate(){if word&(1<<i)!=0{ecc^=v;}}
        prop_assert_eq!(packet::ecc(word),ecc);
    }
    #[test]
    fn dcs_header(vc in 0u8..4,bytes in prop::collection::vec(any::<u8>(),1..180)){
        let c=Client{channel:Channel::new(vc).unwrap(),flags:Flags::LP};
        let hdr=c.command(&bytes).header(0).unwrap();
        let kind=match bytes.len(){1=>5,2=>0x15,_=>0x39};
        prop_assert_eq!(hdr.id,vc*64+kind);
        if bytes.len()<=2{prop_assert_eq!(&hdr.data[..bytes.len()],bytes.as_slice());}
        else{prop_assert_eq!(hdr.payload(),bytes.len());}
    }
    #[test]
    fn receive(vc in 0u8..4,payload in prop::collection::vec(any::<u8>(),1..300)){
        let channel=Channel::new(vc).unwrap();
        let header=packet::Header{id:0x1c|vc<<6,data:(payload.len()as u16).to_le_bytes(),long:true};
        let mut bytes=header.wire().to_vec();bytes.extend_from_slice(&payload);
        bytes.extend_from_slice(&packet::crc(&payload).to_le_bytes());
        prop_assert_eq!(Response::parse(&bytes,channel,true),Ok(payload.as_slice()));
        bytes[4]^=1;prop_assert_eq!(Response::parse(&bytes,channel,true),Err(Error::Crc));
    }
    #[test]
    fn lanes(pads in prop::array::uniform4(0u8..7),count in 1u8..5){
        let map=Lanes::new(pads);
        let mut ordered=pads;ordered.sort_unstable();
        prop_assert_eq!(map.is_ok(),ordered==[0,1,2,3]);
        if let Ok(m)=map{let expected:u8=pads[..usize::from(count)].iter().map(|&n|1u8<<n).sum();prop_assert_eq!(m.mask(count),Ok(expected));}
    }
}

#[test]
fn variable_refresh_and_interface_width() {
    let slow = LINK.with_vfp_refresh(30).unwrap();
    assert_eq!(LINK.active_clocks(), Ok(800));
    assert_eq!(slow.mode.clock_khz, LINK.mode.clock_khz);
    assert_eq!(slow.mode.vtotal, 1050);
    assert_eq!(slow.mode.vsync_start, 1018);
    assert_eq!(slow.mode.vsync_end, 1021);
    assert_eq!(slow.with_vfp_refresh(60), Ok(LINK));
    for rate in [0, 1_000, 100_000, u32::MAX] {
        assert_eq!(LINK.with_vfp_refresh(rate), Err(Error::Timing));
    }
    let mut link = LINK;
    link.traffic = dsi::Traffic::Command;
    assert_eq!(link.with_vfp_refresh(30), Err(Error::Timing));
    link.compression = Some(dsc::Config {
        geometry: dsc::Geometry {
            width: 800,
            height: 480,
            slice_width: 400,
            slice_height: 40,
        },
        profile: dsc::Profile::Rgb444,
        version: dsc::Version::V1_1,
        id: 0,
    });
    assert_eq!(link.active_clocks(), Ok(267));
}
proptest! {
    #[test]
    fn preserve_blanking(fps in 0..1_000_u32) {
        if let Ok(v)=LINK.with_vfp_refresh(fps) {
            let m=v.mode;
            prop_assert_eq!(m.vrefresh(),fps);
            prop_assert_eq!(m.vtotal-m.vsync_end,LINK.mode.vtotal-LINK.mode.vsync_end);
            prop_assert_eq!(m.vsync_end-m.vsync_start,LINK.mode.vsync_end-LINK.mode.vsync_start);
            prop_assert!(m.vsync_start>=m.vdisplay);
            prop_assert_eq!(m.htotal,LINK.mode.htotal);
            prop_assert_eq!(m.clock_khz,LINK.mode.clock_khz);
        }
    }
}

#[test]
fn command_window() {
    use dsi::{Traffic, Window};
    use fb::Rect;
    let r = Rect::new(31, 75, 500, 183);
    assert_eq!(LINK.window(r), Err(Error::Timing));
    let mut link = LINK;
    link.traffic = Traffic::Command;
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    s.run(CLIENT.window(&mut b, &s, link.window(r).unwrap()))
        .unwrap();
    assert_eq!(b.log[0].data, [dcs::COLUMN, 0, 31, 2, 18]);
    assert!(!b.log[0].flags.last);
    assert_eq!(b.log[1].data, [dcs::PAGE, 0, 75, 1, 1]);
    assert!(b.log[1].flags.last);
    let p = b.target::<Panel>(CHANNEL).unwrap();
    assert_eq!(p.columns, Some([31, 530]));
    assert_eq!(p.pages, Some([75, 257]));
    for r in [
        Rect::new(-1, 1, 2, 2),
        Rect::new(0, 0, 0, 1),
        Rect::new(0, 0, 801, 1),
        Rect::new(0, 1, 800, 480),
    ] {
        assert_eq!(link.window(r), Err(Error::Timing));
    }
    let max = Window::new(Rect::new(65535, 65535, 1, 1)).unwrap();
    assert_eq!(max.columns(), [dcs::COLUMN, 255, 255, 255, 255]);
    assert_eq!(
        Window::new(Rect::new(65535, 65535, 2, 1)),
        Err(Error::Timing)
    );
}

#[test]
fn compressed_window() {
    use fb::Rect;
    let mut link = LINK;
    link.traffic = dsi::Traffic::Command;
    link.compression = Some(dsc::Config {
        geometry: dsc::Geometry {
            width: 800,
            height: 480,
            slice_width: 400,
            slice_height: 40,
        },
        version: dsc::Version::V1_2,
        profile: dsc::Profile::Rgb444,
        id: 0,
    });
    assert!(link.window(Rect::new(400, 40, 400, 80)).is_ok());
    for region in [
        Rect::new(1, 0, 399, 80),
        Rect::new(0, 1, 400, 79),
        Rect::new(0, 0, 400, 79),
        Rect::new(0, 0, 401, 80),
    ] {
        assert_eq!(link.window(region), Err(Error::Compression));
    }
}
