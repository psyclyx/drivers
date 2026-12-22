//! Bootloader and point data.
use hw::{NopHal, testing::assert_send, time::ms};
use nt36672c::{
    Command, Controller, Error, Fault, Firmware, Invalid, Report, State, Unsupported, Wait, wire,
};
use nt36672c_model::{Panel, footer, image, packet};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use spi_model::{SimSpi, TargetBus};

fn setup(version: u8) -> (Sim<FlatRegs>, SimSpi, Controller) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimSpi::new(TargetBus::default().with(0, Panel::new(version))),
        Controller::new(nt36672c_model::CLIENT),
    )
}
fn panel(spi: &mut SimSpi) -> &mut Panel {
    spi.bus.target(0).unwrap()
}

fn boot(data: &[u8]) {
    let fw = Firmware::parse(data).unwrap();
    let (s, mut spi, mut c) = setup(fw.version());
    let id = s
        .run_within(ms(200), c.start(&mut spi, &s, &fw))
        .unwrap()
        .unwrap();
    assert_eq!(id.version, (fw.version(), 2));
    assert_eq!(id.project, 0x1234);
    assert_eq!(c.state(), State::Running);
    assert!(spi.bus.messages.iter().all(|m| m.1.len() <= 513));
    let mem = panel(&mut spi).data();
    for p in fw.partitions() {
        let start = p.address as usize;
        assert_eq!(&mem[start..start + p.bytes.len()], p.bytes);
    }
    for (reg, p) in [[0x3f128, 0x3f118, 0x3f100], [0x3f12c, 0x3f130, 0x3f104]]
        .into_iter()
        .zip(fw.partitions())
    {
        assert_eq!(&mem[reg[0]..reg[0] + 3], &p.address.to_le_bytes()[..3]);
        assert_eq!(
            &mem[reg[1]..reg[1] + 3],
            &(p.bytes.len() - 1).to_le_bytes()[..3]
        );
        assert_eq!(&mem[reg[2]..reg[2] + 4], &p.crc.to_le_bytes());
    }
    assert_eq!(mem[0x3f30e], 0x85);
}

#[test]
fn engineering_reset_before_release() {
    let data = image();
    let fw = Firmware::parse(&data).unwrap();
    let (s, mut spi, mut c) = setup(fw.version());
    s.run_within(ms(200), async {
        c.hold(&mut spi, &s).await.unwrap();
        assert_eq!(c.state(), State::Attached);
        c.start(&mut spi, &s, &fw).await.unwrap();
    })
    .unwrap();
    // nvt_eng_reset, then the page of the bootloader reset.
    let wanted: [&[u8]; 3] = [&[0xff, 0xff, 0xff], &[0x80, 0x5a], &[0xff, 7, 0xe1]];
    let sent = spi.bus.messages.iter().map(|m| &m.1[..]);
    assert!(sent.take(3).eq(wanted));
}

#[test]
fn partitions_and_crc() {
    let data = image();
    let fw = Firmware::parse(&data).unwrap();
    assert_eq!(
        fw.partitions().map(|p| p.bytes.len()).collect::<Vec<_>>(),
        [517, 30, 64, 8]
    );
    boot(&data);
}

// Developer check using externally supplied panel images.
#[test]
fn panel_images() {
    if let Some(paths) = std::env::var_os("NT36672C_IMAGES") {
        for path in std::env::split_paths(&paths) {
            let data = std::fs::read(&path).unwrap();
            println!("{} {} bytes", path.display(), data.len());
            boot(&data);
        }
    }
}

#[test]
fn never_boot_a_partial_image() {
    let original = image();
    for offset in [
        0, 4, 8, 12, 16, 20, 0x30, 0x34, 0x38, 0x400, 0x404, 0x408, 4096, 8188,
    ] {
        let mut bytes = original.clone();
        bytes[offset..offset + 4].fill(255);
        footer(&mut bytes);
        assert_eq!(
            Firmware::parse(&bytes).unwrap_err(),
            Error::Invalid(Invalid::Image)
        );
    }
    assert!(Firmware::parse(&original[..8195]).is_err());
    assert!(Firmware::parse(&[]).is_err());
}
#[test]
fn boot_failures_and_recovery() {
    let data = image();
    let fw = Firmware::parse(&data).unwrap();
    let (s, mut spi, mut c) = setup(9);
    assert_eq!(
        s.run(c.report(&mut spi, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    panel(&mut spi).data()[0x1f64e] = 42;
    assert_eq!(
        s.run(c.start(&mut spi, &s, &fw)),
        Err(Error::Unsupported(Unsupported::Trim))
    );
    panel(&mut spi).data()[0x1f64e] = 12;
    panel(&mut spi).inject(nt36672c_model::Fault::BootStall(true));
    assert!(matches!(
        s.run_within(ms(500), c.start(&mut spi, &s, &fw)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Boot,
            ..
        }))
    ));
    assert_eq!(c.state(), State::Failed);
    panel(&mut spi).inject(nt36672c_model::Fault::BootStall(false));
    spi.inject(spi_model::Fault::FailAfter(75));
    assert!(matches!(
        s.run(c.start(&mut spi, &s, &fw)),
        Err(Error::Device(Fault::Bus(_)))
    ));
    s.run(c.start(&mut spi, &s, &fw)).unwrap();
    assert_eq!(c.state(), State::Running);
}

#[test]
fn points_modes_and_gesture() {
    let (s, mut spi, mut c) = setup(9);
    s.run(c.adopt(&mut spi, &s)).unwrap();
    s.run(c.command(&mut spi, &s, Command::Charging(true)))
        .unwrap();
    let mut b = [0; 64];
    b[..12].copy_from_slice(&[81, 0x43, 0x95, 0x7f, 0, 56, 10, 0, 0, 0, 11, 0]);
    b[62] = 2;
    panel(&mut spi).queue(packet(&b));
    assert!(spi.bus.irq_asserted(0));
    let Report::Touch(f) = s.run(c.report(&mut spi, &s)).unwrap() else {
        panic!()
    };
    assert!(!spi.bus.irq_asserted(0));
    assert_eq!(f.active(), 513);
    let contact = f.get(9).unwrap();
    assert_eq!(
        (contact.x, contact.y, contact.major, contact.pressure),
        (1079, 2399, 1, 568)
    );
    assert_eq!(f.get(0).unwrap().pressure, 1);
    s.run(c.command(&mut spi, &s, Command::Gesture)).unwrap();
    assert_eq!(panel(&mut spi).commands, [0x53, 0x13]);
    let mut circle = [0; 43];
    circle[..11].copy_from_slice(&[240, 1, 18, 4, 1, 7, 0, 8, 0, 19, 0]);
    circle[23..27].copy_from_slice(&[0x11, 3, 0x2f, 0]);
    circle[42] = 0x20;
    panel(&mut spi).queue(packet(&circle));
    let report = s.run(c.report(&mut spi, &s)).unwrap();
    let Report::Gesture(gesture) = report else {
        panic!()
    };
    assert_eq!(gesture.code, 18);
    assert_eq!(gesture.kind, touch::gesture::Kind::Circle);
    assert_eq!(gesture.start, (260, 7));
    assert_eq!(gesture.end, (0x311, 47));
    assert_eq!(gesture.points[0], Some((8, 19)));
    assert_eq!(gesture.clockwise, Some(true));
}
#[test]
fn integrity_and_watchdog() {
    let (s, mut spi, mut c) = setup(9);
    s.run(c.adopt(&mut spi, &s)).unwrap();
    panel(&mut spi).queue([0x77; 78]);
    assert_eq!(s.run(c.report(&mut spi, &s)), Ok(Report::Esd));
    panel(&mut spi).queue([1; 78]);
    assert_eq!(
        s.run(c.report(&mut spi, &s)),
        Err(Error::Device(Fault::Checksum))
    );
    for _ in 0..3 {
        panel(&mut spi).queue([0xfd; 78]);
        assert_eq!(s.run(c.report(&mut spi, &s)), Ok(Report::Retry));
    }
    panel(&mut spi).queue([0xfe; 78]);
    assert_eq!(
        s.run(c.report(&mut spi, &s)),
        Err(Error::Device(Fault::Watchdog))
    );
    assert_eq!(c.state(), State::Failed);
}
proptest! {
    #[test]
    fn object_roundtrip(slot in 0u8..10, x in 0u16..1080,y in 0u16..2400,p in 0u16..1024){
        let mut b=[0;64];
        b[..6].copy_from_slice(&[(slot+1)*8+2,(x>>4) as u8,(y>>4) as u8,(x as u8)<<4 | y as u8&15,3,p as u8]);
        b[62]=(p>>8) as u8;
        let Report::Touch(f)=wire::decode(&packet(&b),false).unwrap() else{panic!()};
        let c=f.get(slot).unwrap();
        prop_assert_eq!((c.x,c.y,c.pressure),(x,y,p.clamp(1,1000)));
    }
    #[test]
    fn header_fuzz(i in 0usize..64,v in any::<u32>()){
        let mut b=image();
        b[i..i+4].copy_from_slice(&v.to_le_bytes());
        footer(&mut b);
        if let Ok(fw)=Firmware::parse(&b){
            for p in fw.partitions(){
                prop_assert!(!p.bytes.is_empty());
                prop_assert!((p.address as usize)+p.bytes.len()<=0x3_0000);
            }
        }
    }
}
#[test]
fn send() {
    let mut c = Controller::new(nt36672c_model::CLIENT);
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
fn crc_checked_before_and_after_transfer() {
    use nt36672c_model::Fault as Inject;
    for i in [64, 0x411, 24, 28] {
        let mut data = image();
        data[i] ^= 1;
        footer(&mut data);
        assert_eq!(Firmware::parse(&data).unwrap_err(), Invalid::Image.into());
    }
    let data = image();
    let fw = Firmware::parse(&data).unwrap();
    for offset in [0, 0x27045] {
        let (s, mut spi, mut c) = setup(9);
        panel(&mut spi).inject(Inject::Corrupt(offset));
        s.run(c.start(&mut spi, &s, &fw)).unwrap();
        assert_eq!(panel(&mut spi).downloads(), 2);
        let mem = panel(&mut spi).data();
        assert_eq!(mem[0x3f133], 4);
        assert_eq!(mem[0x3f120..0x3f128], data[24..32]);
        assert!(c.boot_crc().is_none());
    }
}

#[test]
fn code_fault_requires_display_owner() {
    use nt36672c_model::Fault as Inject;
    let data = image();
    let fw = Firmware::parse(&data).unwrap();
    let (s, mut spi, mut c) = setup(9);
    assert_eq!(
        s.run(c.request_display_off(&mut spi, &s)),
        Err(Invalid::State.into())
    );
    panel(&mut spi).inject(Inject::BadInstruction(true));
    assert_eq!(s.run(c.start(&mut spi, &s, &fw)), Err(Fault::Crc(5).into()));
    assert_eq!(panel(&mut spi).downloads(), 3);
    let crc = c.boot_crc().unwrap();
    assert!(crc.display_recovery());
    assert_eq!(crc.instruction ^ 1, fw.partitions().next().unwrap().crc);
    assert_eq!(crc.data, fw.partitions().nth(1).unwrap().crc);
    assert!(!panel(&mut spi).display_off());
    panel(&mut spi).inject(Inject::DisplayBusy(true));
    assert!(matches!(
        s.run(c.request_display_off(&mut spi, &s)),
        Err(Error::Timeout {
            waiting_for: Wait::Display,
            ..
        })
    ));
    assert!(!panel(&mut spi).display_off());
    panel(&mut spi).inject(Inject::DisplayBusy(false));
    panel(&mut spi).inject(Inject::DisplayRetry(2));
    s.run(c.request_display_off(&mut spi, &s)).unwrap();
    assert!(panel(&mut spi).display_off());
    assert_eq!(
        s.run(c.request_display_off(&mut spi, &s)),
        Err(Invalid::State.into())
    );
    panel(&mut spi).inject(Inject::BadInstruction(false));
    s.run(c.start(&mut spi, &s, &fw)).unwrap();
    assert_eq!(c.state(), State::Running);
}

#[test]
fn data_fault_never_requests_display_off() {
    use nt36672c_model::Fault as Inject;
    let (s, mut spi, _) = setup(9);
    let mut config = nt36672c::Config::LINUX;
    config.retries.download = 0;
    let mut c = Controller::with_config(nt36672c_model::CLIENT, config);
    let data = image();
    panel(&mut spi).inject(Inject::Corrupt(0x27040));
    assert_eq!(
        s.run(c.start(&mut spi, &s, &Firmware::parse(&data).unwrap())),
        Err(Fault::Crc(6).into())
    );
    assert_eq!(panel(&mut spi).downloads(), 1);
    assert!(!c.boot_crc().unwrap().display_recovery());
    assert_eq!(
        s.run(c.request_display_off(&mut spi, &s)),
        Err(Invalid::State.into())
    );
}

#[test]
fn esd_timer_refresh_and_sleep() {
    let (s, mut spi, mut c) = setup(9);
    s.run(c.adopt(&mut spi, &s)).unwrap();
    s.advance(ms(4000));
    assert!(!c.esd_expired(&s));
    panel(&mut spi).queue([0x77; 78]);
    assert_eq!(s.run(c.report(&mut spi, &s)), Ok(Report::Esd));
    s.advance(ms(2000));
    assert!(!c.esd_expired(&s));
    panel(&mut spi).queue(packet(&[9, 2, 3]));
    s.run(c.report(&mut spi, &s)).unwrap();
    s.advance(ms(1900));
    panel(&mut spi).queue(packet(&[]));
    s.run(c.report(&mut spi, &s)).unwrap();
    s.advance(ms(101));
    assert!(c.esd_expired(&s));
    s.run(c.command(&mut spi, &s, Command::Headset(true)))
        .unwrap();
    assert!(!c.esd_expired(&s));
    s.run(c.command(&mut spi, &s, Command::Gesture)).unwrap();
    s.advance(ms(4000));
    assert!(!c.esd_expired(&s));
}

#[test]
fn edge_commands_and_reissue() {
    use touch::control::Edge;
    let (s, mut spi, mut c) = setup(9);
    s.run(c.adopt(&mut spi, &s)).unwrap();
    panel(&mut spi).inject(nt36672c_model::Fault::Nack(2));
    for edge in [Edge::Portrait, Edge::Landscape90, Edge::Landscape270] {
        s.run(c.command(&mut spi, &s, Command::Edge(edge))).unwrap();
    }
    assert_eq!(
        panel(&mut spi).packets(),
        [[0x7a, 40], [0x7a, 40], [0x7a, 40], [0x7c, 40], [0x7b, 40]]
    );
    for cmd in [
        Command::Charging(false),
        Command::Headset(true),
        Command::Headset(false),
        Command::Game(true),
        Command::Game(false),
        Command::Hopping(true),
        Command::FixedFrequency(false),
    ] {
        s.run(c.command(&mut spi, &s, cmd)).unwrap();
    }
    assert_eq!(
        &panel(&mut spi).commands[5..],
        &[0x51, 0x77, 0x78, 0x7d, 0x7e, 0x73, 0x76]
    );
    panel(&mut spi).inject(nt36672c_model::Fault::Stuck(true));
    assert!(matches!(
        s.run(c.command(&mut spi, &s, Command::Sleep)),
        Err(Error::Timeout {
            waiting_for: Wait::Command,
            ..
        })
    ));
    assert_eq!(&panel(&mut spi).commands[12..], &[0x11; 5]);
    assert_eq!(c.state(), State::Failed);
}

#[test]
fn gesture_geometry() {
    use touch::gesture::Kind;
    for (id, kind, last, n) in [
        (13, Kind::LetterW, 4, 3),
        (14, Kind::VeeUp, 2, 1),
        (15, Kind::DoubleTap, 0, 0),
        (17, Kind::LetterM, 4, 3),
        (18, Kind::Circle, 5, 4),
        (31, Kind::VeeLeft, 2, 1),
        (32, Kind::VeeRight, 2, 1),
        (33, Kind::VeeDown, 2, 1),
        (34, Kind::DoubleSwipe, 2, 2),
        (23, Kind::SwipeLeft, 1, 0),
        (22, Kind::SwipeDown, 1, 0),
    ] {
        let mut b = [0; 43];
        if id >= 30 {
            b[..3].copy_from_slice(&[240, 1, id]);
        } else {
            b[0] = id << 3;
        }
        for i in 0..6 {
            b[3 + 4 * i..7 + 4 * i].copy_from_slice(&[i as u8, 1, i as u8, 2]);
        }
        let Report::Gesture(g) = wire::decode(&packet(&b), true).unwrap() else {
            panic!()
        };
        assert_eq!((g.kind, g.code), (kind, id));
        assert_eq!(g.end, (256 + last, 512 + last));
        assert_eq!(g.points.iter().flatten().count(), n);
    }
    assert_eq!(
        wire::decode(&packet(&[248]), true),
        Err(Fault::Object.into())
    );
}

#[test]
fn contacts_cannot_wake_and_spi_fault_stops_service() {
    let (h, mut bus, mut ctl) = setup(1);
    h.run(ctl.adopt(&mut bus, &h)).unwrap();
    h.run(ctl.command(&mut bus, &h, Command::Gesture)).unwrap();
    for id in 1..=10 {
        panel(&mut bus).queue(packet(&[(id << 3) | 1]));
        assert_eq!(h.run(ctl.report(&mut bus, &h)), Ok(Report::Retry));
        panel(&mut bus).queue(packet(&[0xf0, 1, id]));
        assert_eq!(h.run(ctl.report(&mut bus, &h)), Ok(Report::Retry));
    }
    bus.inject(spi_model::Fault::FailAfter(5));
    assert!(matches!(
        h.run(ctl.report(&mut bus, &h)),
        Err(Error::Device(Fault::Bus(_)))
    ));
    assert_eq!(ctl.state(), State::Failed);
    h.run(ctl.adopt(&mut bus, &h)).unwrap();
    panel(&mut bus).vanish();
    assert_eq!(h.run(ctl.report(&mut bus, &h)), Err(Error::Gone));
    assert_eq!(ctl.state(), State::Failed);
    assert_eq!(h.run(ctl.adopt(&mut bus, &h)), Err(Error::Gone));
}

#[test]
fn watchdog_survives_tuning() {
    let (h, mut bus, mut ctl) = setup(9);
    h.run(ctl.adopt(&mut bus, &h)).unwrap();
    for _ in 0..3 {
        panel(&mut bus).queue([0xfd; 78]);
        assert_eq!(h.run(ctl.report(&mut bus, &h)), Ok(Report::Retry));
        h.run(ctl.command(&mut bus, &h, Command::Game(true)))
            .unwrap();
    }
    panel(&mut bus).queue([0xfe; 78]);
    assert_eq!(h.run(ctl.report(&mut bus, &h)), Err(Fault::Watchdog.into()));
    assert_eq!(ctl.state(), State::Failed);
}
