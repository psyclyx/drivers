//! Binary firmware checks, ICE, slave mode and wake.
use hw::{NopHal, testing::assert_send, time::ms};
use ili7807s::{
    Command, Controller, Coordinates, Error, Fault, Firmware, Report, State, Wait, firmware::crc32,
    wire,
};
use ili7807s_model::{Fault as Inject, Panel, image, packet};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use spi_model::{SimSpi, TargetBus};

fn setup() -> (Sim<FlatRegs>, SimSpi, Controller) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimSpi::new(TargetBus::default().with(1, Panel::default())),
        Controller::new(ili7807s_model::CLIENT, (1080, 2400)).unwrap(),
    )
}
fn panel(spi: &mut SimSpi) -> &mut Panel {
    spi.bus.target(1).unwrap()
}

fn load(data: &[u8]) {
    let fw = Firmware::parse(data).unwrap();
    let (s, mut spi, mut c) = setup();
    let id = s
        .run_within(ms(350), c.start(&mut spi, &s, &fw))
        .unwrap()
        .unwrap();
    assert_eq!(id, 0x7807_1701);
    assert_eq!(c.state(), State::Running);
    assert!(!panel(&mut spi).programming());
    assert_eq!(panel(&mut spi).resets, 1);
    assert_eq!(fw.info().coordinates, Coordinates::Pixels);
    for b in fw.blocks() {
        let start = b.address as usize;
        let end = start + b.bytes.len();
        let mem = panel(&mut spi).data();
        assert_eq!(&mem[start..end], b.bytes);
        assert!(mem[end..end.next_multiple_of(4)].iter().all(|v| *v == 255));
    }
    assert!(
        spi.bus
            .messages
            .iter()
            .all(|(cs, v)| *cs == 1 && v.len() <= 2053)
    );
    panel(&mut spi).queue(&packet(1079, 2399));
    let Report::Touch(frame) = s.run(c.report(&mut spi, &s)).unwrap() else {
        panic!()
    };
    let p = frame.get(0).unwrap();
    assert_eq!((p.x, p.y, p.major), (1079, 2399, 15));
}
#[test]
fn boot_iram() {
    assert_eq!(crc32(b"123456789"), 0x0376_e6e7);
    load(&image());
    if let Some(path) = std::env::var_os("ILI7807S_IMAGE") {
        let data = std::fs::read(path).unwrap();
        println!(
            "{} bytes, {:?}",
            data.len(),
            Firmware::parse(&data).unwrap().info()
        );
        load(&data);
    }
}
#[test]
fn corrupt_headers_or_content() {
    let b = image();
    for off in [4, 7, 130, 131, 132, 135, 147, 260, b.len() - 1] {
        let mut bad = b.clone();
        bad[off] ^= 0xff;
        assert!(Firmware::parse(&bad).is_err(), "{off}");
    }
    assert!(Firmware::parse(&b[..100]).is_err());
}
#[test]
fn crc_timeout_and_recovery() {
    let data = image();
    let fw = Firmware::parse(&data).unwrap();
    let (s, mut spi, mut c) = setup();
    panel(&mut spi).inject(Inject::Stall(true));
    assert!(matches!(
        s.run_within(ms(80), c.start(&mut spi, &s, &fw)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Crc,
            ..
        }))
    ));
    assert_eq!(c.state(), State::Failed);
    assert!(!panel(&mut spi).programming());
    panel(&mut spi).inject(Inject::Stall(false));
    panel(&mut spi).inject(Inject::Corrupt(1));
    assert_eq!(
        s.run(c.start(&mut spi, &s, &fw)),
        Err(Error::Device(Fault::Crc))
    );
    assert!(!panel(&mut spi).programming());
    assert_eq!(panel(&mut spi).resets, 0);
    panel(&mut spi).inject(Inject::Corrupt(0));
    s.run(c.start(&mut spi, &s, &fw)).unwrap();
}
#[test]
fn sleep_and_wake() {
    let (s, mut spi, mut c) = setup();
    s.run(c.adopt(&mut spi, &s, Coordinates::Pixels)).unwrap();
    s.run(c.command(&mut spi, &s, Command::Charging(true)))
        .unwrap();
    assert_eq!(panel(&mut spi).commands[2], [1, 0x11, 0]);
    s.run(c.command(&mut spi, &s, Command::Gesture([9, 0, 1])))
        .unwrap();
    assert_eq!(c.state(), State::Gesture);
    let mut data = [0; 170];
    data[..10].copy_from_slice(&[0xaa, 0x58, 0, 0, 0x12, 0x34, 0x56, 0x23, 0x45, 0x67]);
    data[36] = 90;
    data[169] = data[..169].iter().copied().fold(0u8, u8::wrapping_sub);
    panel(&mut spi).queue(&data);
    assert_eq!(
        s.run(c.report(&mut spi, &s)),
        Ok(Report::Gesture(touch::gesture::Gesture {
            score: Some(90),
            ..touch::gesture::Gesture::new(
                0x58,
                touch::gesture::Kind::DoubleTap,
                (0x134, 0x256),
                (0x134, 0x256)
            )
        }))
    );
}
#[test]
fn bad_slave_handshake() {
    let (s, mut spi, mut c) = setup();
    s.run(c.adopt(&mut spi, &s, Coordinates::Raw)).unwrap();
    panel(&mut spi).queue(&[0; 43]);
    assert_eq!(
        s.run(c.report(&mut spi, &s)),
        Err(Error::Device(Fault::Packet))
    );
    assert_eq!(c.state(), State::Running);
    panel(&mut spi).inject(Inject::Ack(7));
    assert_eq!(
        s.run(c.report(&mut spi, &s)),
        Err(Error::Device(Fault::Ack(7)))
    );
    assert_eq!(c.state(), State::Failed);
}

#[test]
fn panel_geometry() {
    for size in [(0, 1), (1, 0)] {
        assert!(matches!(
            Controller::new(ili7807s_model::CLIENT, size),
            Err(Error::Invalid(ili7807s::Invalid::Size))
        ));
        assert_eq!(
            wire::decode(&packet(1, 1), Coordinates::Raw, size),
            Err(Error::Invalid(ili7807s::Invalid::Size))
        );
    }
    for b in [packet(2048, 100), packet(50, 2048)] {
        assert_eq!(
            wire::decode(&b, Coordinates::Raw, (720, 1280)),
            Err(Error::Device(Fault::Packet))
        );
        assert!(wire::decode(&b, Coordinates::Pixels, (2400, 3200)).is_ok());
    }
    let (s, mut spi, _) = setup();
    let mut c = Controller::new(ili7807s_model::CLIENT, (600, 1024)).unwrap();
    s.run(c.adopt(&mut spi, &s, Coordinates::Raw)).unwrap();
    panel(&mut spi).queue(&packet(1024, 512));
    let Report::Touch(f) = s.run(c.report(&mut spi, &s)).unwrap() else {
        panic!()
    };
    let p = f.get(0).unwrap();
    assert_eq!((p.x, p.y), (300, 256));
}
proptest! {
    #[test]
    fn scaled(x in 0u16..2048,y in 0u16..2048,idx in 0usize..43,width in 1..=u16::MAX,height in 1..=u16::MAX){
        let mut b=packet(x,y);
        let Report::Touch(f)=wire::decode(&b,Coordinates::Raw,(width,height)).unwrap() else {panic!()};
        let p=f.get(0).unwrap();
        prop_assert_eq!(u32::from(p.x),u32::from(x)*u32::from(width)/2048);
        prop_assert_eq!(u32::from(p.y),u32::from(y)*u32::from(height)/2048);
        b[idx]^=1;
        prop_assert!(wire::decode(&b,Coordinates::Pixels,(width,height)).is_err());
    }
}
#[test]
fn send() {
    let mut c = Controller::new(ili7807s_model::CLIENT, (720, 1280)).unwrap();
    let h = NopHal::new();
    let mut spi = qcom_geni::Controller::new(
        hw::testing::PresetMmio(&[
            (qcom_geni::regs::GENI_FW_REVISION_RO.offset, 0x100),
            (qcom_geni::regs::SE_HW_PARAM_0.offset, 0x2010_0000),
            (qcom_geni::regs::SE_HW_PARAM_1.offset, 0x2010_0000),
        ]),
        qcom_geni::Config::holi(qcom_geni::Protocol::Spi, 24_000_000),
    )
    .unwrap();
    let data = image();
    let fw = Firmware::parse(&data).unwrap();
    let f = c.start(&mut spi, &h, &fw);
    assert_send(&f);
    println!("start {}", size_of_val(&f));
    drop(f);
    let f = c.report(&mut spi, &h);
    assert_send(&f);
    println!("report {}", size_of_val(&f));
}

#[test]
fn check_while_irq_pending() {
    let (s, mut bus, mut ctl) = setup();
    s.run(ctl.adopt(&mut bus, &s, Coordinates::Raw)).unwrap();
    panel(&mut bus).queue(&packet(4, 6));
    s.run(ctl.check(&mut bus, &s)).unwrap();
    assert!(bus.bus.irq_asserted(1));
    assert_eq!(bus.bus.messages.last().unwrap().1, [0x82, 0, 0, 0]);
    assert!(matches!(
        s.run(ctl.report(&mut bus, &s)),
        Ok(Report::Touch(_))
    ));
    assert!(!bus.bus.irq_asserted(1));
    panel(&mut bus).inject(Inject::Ack(0x80));
    assert_eq!(s.run(ctl.check(&mut bus, &s)), Err(Fault::Ack(0x80).into()));
    assert_eq!(ctl.state(), State::Failed);
    panel(&mut bus).inject(Inject::Ack(0xa3));
    let data = image();
    let fw = Firmware::parse(&data).unwrap();
    s.run(ctl.start(&mut bus, &s, &fw)).unwrap();
    assert_eq!(ctl.state(), State::Running);
    panel(&mut bus).vanish();
    assert_eq!(s.run(ctl.check(&mut bus, &s)), Err(Error::Gone));
    assert_eq!(s.run(ctl.start(&mut bus, &s, &fw)), Err(Error::Gone));
}

#[test]
fn not_ready_and_stale_firmware() {
    let (s, mut bus, mut ctl) = setup();
    panel(&mut bus).inject(Inject::Status(0x51));
    assert!(matches!(
        s.run_within(ms(250), ctl.adopt(&mut bus, &s, Coordinates::Raw)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Boot,
            ..
        }))
    ));
    assert_eq!(ctl.state(), State::Failed);
    let mut bad = Panel::new(ili7807s_model::ModelConfig { pid: 0x9881_0000 });
    assert_eq!(bad.config().pid, 0x9881_0000);
    bad.queue(&packet(1, 1));
    let mut bus = SimSpi::new(TargetBus::default().with(1, bad));
    let data = image();
    let fw = Firmware::parse(&data).unwrap();
    assert_eq!(
        s.run(ctl.start(&mut bus, &s, &fw)),
        Err(ili7807s::Unsupported::Chip(0x9881_0000).into())
    );
    assert_eq!(panel(&mut bus).resets, 0);
    assert!(!panel(&mut bus).programming());
}

fn checksum(b: &mut [u8]) {
    let last = b.len() - 1;
    b[last] = b[..last].iter().copied().fold(0u8, u8::wrapping_sub);
}

#[test]
fn wake_commands_and_high_reports() {
    use ili7807s::{Config, Resolution};
    use touch::gesture::Kind;
    let (s, mut bus, _) = setup();
    let mut ctl = Controller::with_config(
        ili7807s_model::CLIENT,
        (1440, 3200),
        Config {
            resolution: Resolution::High,
            stop_sense: true,
            ..Config::LINUX
        },
    )
    .unwrap();
    s.run(ctl.adopt(&mut bus, &s, Coordinates::Raw)).unwrap();
    let mut touch = [0xff; 72];
    touch[0] = 0x5b;
    touch[49..54].copy_from_slice(&[0x1f, 0xff, 0x10, 0, 67]);
    checksum(&mut touch);
    panel(&mut bus).queue(&touch);
    let Report::Touch(frame) = s.run(ctl.report(&mut bus, &s)).unwrap() else {
        panic!()
    };
    let p = frame.get(9).unwrap();
    assert_eq!((p.x, p.y, p.major), (1439, 1600, 67));
    assert!(frame.get(0).is_none());
    s.run(ctl.command(&mut bus, &s, Command::Gesture([1, 2, 3])))
        .unwrap();
    let cmd = &panel(&mut bus).commands;
    assert_eq!(cmd[2], [1, 1, 0]);
    assert_eq!(cmd[3], [0xf6, 0xf3]);
    assert_eq!(cmd[4], [0xf3]);
    for i in [5, 7, 9] {
        assert_eq!(cmd[i], [0xa3; 9]);
    }
    assert_eq!(cmd[6], [0xf6, 1]);
    assert_eq!(cmd[8], [1, 10, 8, 1, 2, 3]);
    assert_eq!(cmd[10], [1, 10, 2]);
    let mut wake = [0; 221];
    wake[..2].copy_from_slice(&[0xaa, 0x69]);
    wake[36..45].copy_from_slice(&[8, 0, 8, 0, 24, 0, 24, 0, 1]);
    wake[46] = 80;
    checksum(&mut wake);
    panel(&mut bus).queue(&wake);
    let Report::Gesture(g) = s.run(ctl.report(&mut bus, &s)).unwrap() else {
        panic!()
    };
    assert_eq!(
        (g.kind, g.clockwise, g.score),
        (Kind::Circle, Some(true), Some(80))
    );
    assert_eq!(
        g.points,
        [(720, 800), (360, 1600), (720, 2400), (1080, 1600)].map(Some)
    );
    wake[0] = 0xae;
    wake[1] = 11;
    checksum(&mut wake);
    panel(&mut bus).queue(&wake);
    assert_eq!(s.run(ctl.report(&mut bus, &s)), Ok(Report::Rejected(11)));
    assert_eq!(ctl.state(), State::Gesture);
}

#[test]
fn double_swipe_and_control_points() {
    let mut wake = [0; 170];
    wake[..2].copy_from_slice(&[0xaa, 0x6f]);
    wake[10..16].copy_from_slice(&[1, 1, 2, 3, 4, 5]);
    wake[16..22].copy_from_slice(&[6, 7, 8, 9, 10, 11]);
    checksum(&mut wake);
    let Report::Gesture(g) = wire::decode(&wake, Coordinates::Pixels, (1024, 2400)).unwrap() else {
        panic!()
    };
    assert_eq!(g.kind, touch::gesture::Kind::DoubleSwipe);
    assert_eq!(g.points[..2], [Some((1, 258)), Some((4, 773))]);
    let mut v = [0; 221];
    v[..2].copy_from_slice(&[0xaa, 0x68]);
    v[24..28].copy_from_slice(&[0x12, 0x34, 0x56, 0x78]);
    checksum(&mut v);
    let Report::Gesture(g) = wire::decode(&v, Coordinates::Pixels, (0x2000, 0x6000)).unwrap()
    else {
        panic!()
    };
    assert_eq!(g.points[1], Some((0x1234, 0x5678)));
    for i in 0..v.len() {
        let mut damaged = v;
        damaged[i] ^= 1;
        assert!(wire::decode(&damaged, Coordinates::Pixels, (80, 90)).is_err());
    }
}

#[test]
fn image_extent_and_remap_collisions() {
    let mut b = image();
    let second: [u8; 6] = b[138..144].try_into().unwrap();
    b[144..150].copy_from_slice(&second);
    assert!(Firmware::parse(&b).is_err());
    let mut b = image();
    b[22..26].fill(255);
    assert!(Firmware::parse(&b).is_err());
    let mut b = image();
    b[8..11].copy_from_slice(&[2, 8, 0x74]);
    assert!(Firmware::parse(&b).is_err());
}

proptest! {
    #[test]
    fn scale_high(x in 0u16..8192,y in 0u16..8192,idx in 0usize..10,width in 1..=u16::MAX,height in 1..=u16::MAX){
        let mut b=[255;72];
        b[0]=0x5b;
        let start=4+idx*5;
        b[start..start+2].copy_from_slice(&x.to_be_bytes());
        b[start+2..start+4].copy_from_slice(&y.to_be_bytes());
        checksum(&mut b);
        let Report::Touch(f)=wire::decode(&b,Coordinates::Raw,(width,height)).unwrap() else {panic!()};
        let p=f.get(idx as u8).unwrap();
        prop_assert_eq!(u32::from(p.x),u32::from(x)*u32::from(width)/8192);
        prop_assert_eq!(u32::from(p.y),u32::from(y)*u32::from(height)/8192);
    }
}
