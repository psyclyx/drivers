//! Legacy I²C boot, object programming and continuation boundaries.
use hw::{NopHal, testing::assert_send, time::ms};
use i2c::ErrorKind;
use i2c_model::{Fault as I2cFault, SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};
use syna_tcm::{
    Config, Controller, Error, Event, Fault, Format, I2cEndpoint, Invalid, Protocol, Retries,
    Setting, State, Unsupported,
};
use syna_tcm_model::{
    Injection, ModelConfig,
    legacy::{CLIENT, I2cPanel},
    touch,
};
const MODEL: ModelConfig = ModelConfig {
    bounds: [1080, 2400, 8],
    matrix: [18, 32],
    max_write: 11,
    format_size: 128,
    ..ModelConfig::new(Protocol::V1)
};
fn world() -> (Sim<FlatRegs>, SimI2c) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimI2c::new(TargetBus::new().with(CLIENT.addr, I2cPanel::new(MODEL))),
    )
}
fn device(bus: &mut SimI2c) -> &mut I2cPanel {
    bus.bus.target_mut(CLIENT.addr).unwrap()
}
#[test]
fn legacy_extension() {
    for gesture in [false, true] {
        let (h, mut bus) = world();
        let mut packet = [0; 17];
        let mut out = [0; 2048];
        let cfg = Config {
            format: Format::Extended { gesture },
            ..Config::I2C
        };
        let mut c =
            Controller::with_config(I2cEndpoint::new(CLIENT, &mut packet).unwrap(), 14, cfg);
        let info = h.run(c.start(&mut bus, &h, &mut out)).unwrap();
        assert_eq!(info.max, (1080, 2400));
        assert_eq!(info.objects, 8);
        assert_eq!((info.rows, info.cols), (18, 32));
        let target = device(&mut bus);
        assert_eq!(target.config().max_write, 11);
        assert_eq!(target.continuations, 12);
        let (cmd, data) = &target.panel.commands[1];
        assert_eq!(*cmd, 0x26);
        assert_eq!(data.len(), 128);
        let at = if gesture { 2 } else { 0 };
        assert_eq!(&data[at..at + 11], &[1, 6, 4, 7, 4, 8, 12, 9, 12, 3, 0]);
        let event = [1, 0x12, 0x34, 0x61, 0x45];
        target.panel.queue(0x11, &event[1 - usize::from(gesture)..]);
        let Event::Touch(t, None) = h.run(c.report(&mut bus, &h, &mut out)).unwrap() else {
            panic!("missing touch");
        };
        assert_eq!(t.gesture, u8::from(gesture));
        let contact = t.frame.get(2).unwrap();
        assert_eq!((contact.x, contact.y), (0x134, 0x456));
        h.run(c.configure(&mut bus, &h, &mut out, Setting::Charging(true)))
            .unwrap();
        h.run(c.sleep(&mut bus, &h, &mut out)).unwrap();
        h.run(c.wake(&mut bus, &h, &mut out)).unwrap();
        assert_eq!(c.state(), State::Running);
    }
}
#[test]
fn continuation_edges() {
    let mut packet = [0; 64];
    let mut buf = [0; 2048];
    for cap in [4, 5, 7, 13, 14, 15, 18, 25, 26, 27, 50, 51, 64] {
        let (h, mut bus) = world();
        let mut c = Controller::i2c(CLIENT, &mut packet[..cap], 17).unwrap();
        h.run(c.start(&mut bus, &h, &mut buf)).unwrap();
        device(&mut bus).panel.queue(0x11, &touch(3, 150, 987));
        let Event::Touch(t, None) = h.run(c.report(&mut bus, &h, &mut buf)).unwrap() else {
            panic!("capacity {cap}");
        };
        assert_eq!(t.frame.get(3).unwrap().y, 987);
        assert_eq!(h.run(c.report(&mut bus, &h, &mut buf)), Ok(Event::Idle));
    }
    assert!(matches!(
        Controller::i2c(CLIENT, &mut packet[..3], 19),
        Err(Error::Invalid(Invalid::Buffer))
    ));
}
#[test]
fn retry_and_disconnect() {
    let (h, mut bus) = world();
    let mut packet = [0; 64];
    let mut buf = [0; 2048];
    let mut c = Controller::i2c(CLIENT, &mut packet, 19).unwrap();
    bus.inject(I2cFault::Fail {
        kind: ErrorKind::ArbitrationLost,
        times: 2,
    });
    h.run(c.start(&mut bus, &h, &mut buf)).unwrap();
    assert!(h.now() >= hw::Instant::ZERO + ms(40));
    device(&mut bus).inject(Injection::Reset);
    assert_eq!(
        h.run(c.report(&mut bus, &h, &mut buf)),
        Err(Error::Device(Fault::Reset))
    );
    assert_eq!(c.state(), State::Failed);
    bus.vanish();
    assert_eq!(h.run(c.start(&mut bus, &h, &mut buf)), Err(Error::Gone));
}
#[test]
fn errors() {
    let (h, mut bus) = world();
    let mut packet = [0; 64];
    let mut buf = [0; 2048];
    let cfg = Config {
        retries: Retries {
            i2c: 1,
            ..Retries::LINUX
        },
        ..Config::I2C
    };
    let mut c = Controller::with_config(I2cEndpoint::new(CLIENT, &mut packet).unwrap(), 17, cfg);
    device(&mut bus).inject(Injection::Corrupt);
    assert_eq!(
        h.run(c.start(&mut bus, &h, &mut buf)),
        Err(Error::Device(Fault::Packet))
    );
    device(&mut bus).vanish();
    let before = bus.transfers;
    assert_eq!(
        h.run(c.start(&mut bus, &h, &mut buf)),
        Err(Error::Device(Fault::I2c(ErrorKind::NoAck)))
    );
    assert_eq!(bus.transfers - before, 2);
    let bad = I2cPanel::new(ModelConfig {
        format_size: 64,
        ..MODEL
    });
    bus.bus.attach(CLIENT.addr, bad);
    let cfg = Config {
        format: Format::Extended { gesture: false },
        ..cfg
    };
    let mut c = Controller::with_config(I2cEndpoint::new(CLIENT, &mut packet).unwrap(), 17, cfg);
    assert_eq!(
        h.run(c.start(&mut bus, &h, &mut buf)),
        Err(Error::Unsupported(Unsupported::Format))
    );
}
#[test]
fn send() {
    let mut adapter = qcom_geni::Controller::new(
        hw::testing::PresetMmio(&[
            (qcom_geni::regs::GENI_FW_REVISION_RO.offset, 0x300),
            (qcom_geni::regs::SE_HW_PARAM_0.offset, 0x2010_0000),
            (qcom_geni::regs::SE_HW_PARAM_1.offset, 0x2010_0000),
        ]),
        qcom_geni::Config::holi(qcom_geni::Protocol::I2c { hz: 400_000 }, 19_200_000),
    )
    .unwrap();

    let mut packet = [0; 32];
    let mut out = [0; 2048];
    let mut c = Controller::i2c(CLIENT, &mut packet, 17).unwrap();
    let h = NopHal::new();
    let f = c.start(&mut adapter, &h, &mut out);
    assert_send(&f);
    println!("i2c start {}", size_of_val(&f));
    drop(f);
    let f = c.report(&mut adapter, &h, &mut out);
    assert_send(&f);
    println!("i2c report {}", size_of_val(&f));
}

proptest::proptest! {
    #[test]
    fn fragmented_report(cap in 4_usize..=70, max_write in 3_u16..=130,
                         x in 0_u16..=1080, y in 0_u16..=2400) {
        let (h, mut bus) = world();
        bus.bus.attach(CLIENT.addr, I2cPanel::new(ModelConfig {max_write,..MODEL}));
        let mut packet=[0;70];
        let mut buf=[0;2048];
        let mut c=Controller::with_config(I2cEndpoint::new(CLIENT, &mut packet[..cap]).unwrap(),17,
            Config{format:Format::Extended{gesture:false}, ..Config::I2C});
        h.run(c.start(&mut bus,&h,&mut buf)).unwrap();
        let tag = (u32::from(y) << 20 | u32::from(x) << 8 | 0x13).to_le_bytes();
        device(&mut bus).panel.queue(0x11,&tag);
        let Event::Touch(t,None)=h.run(c.report(&mut bus,&h,&mut buf)).unwrap() else {panic!("contact lost")};
        let contact=t.frame.get(3).unwrap();
        proptest::prop_assert_eq!((contact.x,contact.y),(x,y));
    }
}
