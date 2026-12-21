//! End-to-end I²C scenarios on an EEPROM with realistic write busy time.
use at24::{Chip, Config, Controller, Error, Fault, Geometry, Invalid, State, Unsupported, Wait};
use at24_model::{EepromModel, Fault as TargetFault, ModelConfig, install};
use hw::{Instant, time::ms};
use i2c::{Addr, ErrorKind, Msg};
use i2c_model::{BusEvent, Fault as BusFault, SimI2c};
use sim::{DMA_BASE, FlatRegs, Sim};

const BASE: Addr = Addr::new(0x50);
const SECOND: Addr = Addr::new(0x51);

fn setup(chip: Chip, page: u16) -> (Sim<FlatRegs>, SimI2c, Controller) {
    let mut bus = SimI2c::default();
    install(&mut bus.bus, ModelConfig::new(BASE, chip, page)).unwrap();
    let mut cfg = Config::new(BASE, chip);
    cfg.page_size = page;
    let c = Controller::new(cfg).unwrap();
    (Sim::new(FlatRegs::new(0), DMA_BASE), bus, c)
}

#[test]
fn bank_and_page_transitions_with_acknowledge_polling() {
    let (s, mut bus, mut c) = setup(Chip::C08, 16);
    assert_eq!(bus.bus.addresses().len(), 4);
    s.run(c.start(&mut bus, &s)).unwrap();
    let bytes = core::array::from_fn::<_, 49, _>(|i| i as u8);
    s.run(c.write(&mut bus, &s, 250, &bytes)).unwrap();
    assert_eq!(c.completed(), 49);
    assert_eq!(s.now(), Instant::ZERO + ms(20));
    let first = bus.bus.target::<EepromModel>(BASE).unwrap();
    let second = bus.bus.target::<EepromModel>(SECOND).unwrap();
    assert_eq!((first.writes(), second.writes()), (1, 3));
    assert_eq!(&first.data()[250..], &bytes[..6]);
    assert_eq!(&second.data()[..43], &bytes[6..]);
    assert_eq!(second.data()[43], 0xff);
    bus.bus.clear_events();
    let mut out = [0; 49];
    s.run(c.read(&mut bus, &s, 250, &mut out)).unwrap();
    assert_eq!(out, bytes);
    let starts: Vec<_> = bus
        .bus
        .events()
        .iter()
        .filter_map(|e| match e {
            BusEvent::Start {
                addr,
                read,
                ack: true,
            } => Some((*addr, *read)),
            _ => None,
        })
        .collect();
    assert_eq!(
        starts,
        [(BASE, false), (BASE, true), (SECOND, false), (SECOND, true)]
    );
    s.run(c.stop(&mut bus, &s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}

#[test]
fn sixteen_bit_word_address_and_io_limit_are_independent_of_page_size() {
    let (s, mut bus, c) = setup(Chip::C1024, 256);
    let mut cfg = *c.config();
    cfg.io_limit = 53;
    let mut c = Controller::new(cfg).unwrap();
    s.run(c.start(&mut bus, &s)).unwrap();
    bus.bus.clear_events();
    let data = [0x55; 181];
    s.run(c.write(&mut bus, &s, 0xffbd, &data)).unwrap();
    assert_eq!(
        &bus.bus.events()[1..3],
        &[
            BusEvent::Write {
                byte: 0xff,
                ack: true
            },
            BusEvent::Write {
                byte: 0xbd,
                ack: true
            }
        ]
    );
    assert_eq!(bus.bus.target::<EepromModel>(BASE).unwrap().writes(), 2);
    assert_eq!(bus.bus.target::<EepromModel>(SECOND).unwrap().writes(), 3);
    let mut out = [0; 181];
    s.run(c.read(&mut bus, &s, 0xffbd, &mut out)).unwrap();
    assert_eq!(out, data);
}

#[test]
fn validates_configuration_and_request_before_talking_to_a_target() {
    for bad in [
        Addr::new(0),
        Addr::new(0x7c),
        Addr::new(0x51),
        Addr::ten(0x50).unwrap(),
    ] {
        assert!(matches!(
            Geometry::new(Chip::C08, bad, 16, 128),
            Err(Invalid::Base(_))
        ));
    }
    for page in [0, 15, 512] {
        assert_eq!(
            Geometry::new(Chip::C08, BASE, page, 128),
            Err(Invalid::Page(page))
        );
    }
    for limit in [0, 129] {
        assert_eq!(
            Geometry::new(Chip::C08, BASE, 16, limit),
            Err(Invalid::Limit(limit))
        );
    }
    let (s, mut bus, mut c) = setup(Chip::C08, 16);
    assert_eq!(
        s.run(c.write(&mut bus, &s, 0, &[0])),
        Err(Invalid::State.into())
    );
    assert_eq!(bus.transfers, 0);
    s.run(c.start(&mut bus, &s)).unwrap();
    assert_eq!(
        s.run(c.write(&mut bus, &s, 1021, &[0; 4])),
        Err(Invalid::Range {
            offset: 1021,
            len: 4
        }
        .into())
    );
    assert!(s.run(c.read(&mut bus, &s, u32::MAX, &mut [0])).is_err());
    s.run(c.write(&mut bus, &s, 1024, &[])).unwrap();
    s.run(c.read(&mut bus, &s, 1024, &mut [])).unwrap();
    assert_eq!(bus.transfers, 1);
}

#[test]
fn protection_is_enforced_in_software_and_detected_in_hardware() {
    let (s, mut bus, mut c) = setup(Chip::C08, 16);
    let mut read_only = *c.config();
    read_only.read_only = true;
    let mut ro = Controller::new(read_only).unwrap();
    s.run(ro.start(&mut bus, &s)).unwrap();
    assert_eq!(
        s.run(ro.write(&mut bus, &s, 0, &[0])),
        Err(Unsupported::ReadOnly.into())
    );
    assert_eq!(bus.transfers, 1);
    s.run(ro.stop(&mut bus, &s)).unwrap();
    s.run(c.start(&mut bus, &s)).unwrap();
    bus.bus
        .target_mut::<EepromModel>(SECOND)
        .unwrap()
        .inject(TargetFault::Protect(true));
    assert_eq!(
        s.run(c.write(&mut bus, &s, 253, &[2; 5])),
        Err(Fault::Verify(256).into())
    );
    assert_eq!(c.completed(), 3);
    assert_eq!(
        c.state(),
        State::Uncertain {
            offset: 256,
            len: 2
        }
    );
    assert_eq!(bus.bus.target::<EepromModel>(SECOND).unwrap().writes(), 0);
    s.run(c.start(&mut bus, &s)).unwrap();
    let m = bus.bus.target_mut::<EepromModel>(SECOND).unwrap();
    m.inject(TargetFault::Protect(false));
    m.inject(TargetFault::Corrupt);
    assert_eq!(
        s.run(c.write(&mut bus, &s, 256, &[2; 2])),
        Err(Fault::Verify(256).into())
    );
    s.run(c.stop(&mut bus, &s)).unwrap();
}

#[test]
fn never_replays_a_failed_program() {
    let (s, mut bus, mut c) = setup(Chip::C02, 8);
    s.run(c.start(&mut bus, &s)).unwrap();
    bus.bus
        .target_mut::<EepromModel>(BASE)
        .unwrap()
        .inject(TargetFault::DataNak);
    assert_eq!(
        s.run(c.write(&mut bus, &s, 0, &[1, 2])),
        Err(Fault::Bus(ErrorKind::DataNak).into())
    );
    assert_eq!(bus.transfers, 2);
    assert_eq!(c.state(), State::Uncertain { offset: 0, len: 2 });
    s.run(c.start(&mut bus, &s)).unwrap();
    assert_eq!(bus.bus.target::<EepromModel>(BASE).unwrap().writes(), 0);
    bus.inject(BusFault::Fail {
        kind: ErrorKind::ArbitrationLost,
        times: 1,
    });
    assert_eq!(
        s.run(c.read(&mut bus, &s, 0, &mut [0])),
        Err(Fault::Bus(ErrorKind::ArbitrationLost).into())
    );
    assert_eq!(c.state(), State::Ready);
}

#[test]
fn programming_watchdog_leaves_the_affected_bank_uncertain() {
    let (s, mut bus, c) = setup(Chip::C08, 16);
    let mut cfg = *c.config();
    cfg.timeouts.ready = hw::Bound::new(ms(3), ms(1));
    let mut c = Controller::new(cfg).unwrap();
    s.run(c.start(&mut bus, &s)).unwrap();
    assert!(matches!(
        s.run_within(ms(4), c.write(&mut bus, &s, 259, &[0; 6])),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Ready(259),
            ..
        }))
    ));
    assert_eq!(
        c.state(),
        State::Uncertain {
            offset: 259,
            len: 6
        }
    );
    s.run(c.stop(&mut bus, &s)).unwrap();
    assert_eq!(s.now(), Instant::ZERO + ms(5));
    assert_eq!(bus.bus.target::<EepromModel>(SECOND).unwrap().writes(), 1);
}

#[test]
fn cancelled_write_is_recoverable_without_replay() {
    let (s, mut bus, mut c) = setup(Chip::C08, 16);
    s.run(c.start(&mut bus, &s)).unwrap();
    assert!(
        s.run_within(ms(2), c.write(&mut bus, &s, 17, &[7; 23]))
            .is_none()
    );
    assert_eq!(
        c.state(),
        State::Uncertain {
            offset: 17,
            len: 15
        }
    );
    assert_eq!(c.completed(), 0);
    s.run(c.start(&mut bus, &s)).unwrap();
    let mut data = [0; 16];
    s.run(c.read(&mut bus, &s, 17, &mut data)).unwrap();
    assert_eq!(data[..15], [7; 15]);
    assert_eq!(data[15], 0xff);
    assert_eq!(bus.bus.target::<EepromModel>(BASE).unwrap().writes(), 1);
}

#[test]
fn target_disappearance_is_distinct_from_host_removal() {
    let (s, mut bus, mut c) = setup(Chip::C08, 16);
    s.run(c.start(&mut bus, &s)).unwrap();
    bus.bus.target_mut::<EepromModel>(SECOND).unwrap().vanish();
    assert!(matches!(
        s.run_within(ms(26), c.read(&mut bus, &s, 253, &mut [0; 8])),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Ready(256),
            ..
        }))
    ));
    assert_eq!(c.completed(), 3);
    bus.vanish();
    assert_eq!(s.run(c.read(&mut bus, &s, 0, &mut [0])), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
    assert_eq!(s.run(c.start(&mut bus, &s)), Err(Error::Gone));
    s.run(c.stop(&mut bus, &s)).unwrap();
}

#[test]
fn model_page_write_wrap_and_busy_are_real() {
    let (_, mut bus, _) = setup(Chip::C08, 8);
    bus.bus
        .execute(&mut [Msg::write(BASE, &[15, 1, 2])])
        .unwrap();
    assert!(!bus.bus.start(BASE, false));
    assert_eq!(
        bus.bus.tick(Instant::ZERO + ms(1)),
        Some(Instant::ZERO + ms(5))
    );
    assert_eq!(bus.bus.tick(Instant::ZERO + ms(5)), None);
    let m = bus.bus.target::<EepromModel>(BASE).unwrap();
    assert_eq!(m.data()[15], 1);
    assert_eq!(m.data()[8], 2);
    assert_eq!(m.data()[16], 0xff);
}

#[test]
fn nvmem_crosses_bank() {
    let (s, mut bus, mut eeprom) = setup(Chip::C08, 16);
    s.run(eeprom.start(&mut bus, &s)).unwrap();
    s.run(eeprom.write(&mut bus, &s, 255, &[0xc0, 0x02]))
        .unwrap();
    let cell = nvmem::Cell::bits(255, 2, 6, 4).unwrap();
    assert_eq!(s.run(cell.read(&mut eeprom, &mut bus, &s)), Ok(11));
    bus.bus.clear_events();
    assert_eq!(
        s.run(cell.write(&mut eeprom, &mut bus, &s, 16)),
        Err(hw::Kind::Invalid)
    );
    assert_eq!(bus.bus.events().len(), 0);
    s.run(cell.write(&mut eeprom, &mut bus, &s, 5)).unwrap();
    let mut bytes = [0; 2];
    s.run(eeprom.read(&mut bus, &s, 255, &mut bytes)).unwrap();
    assert_eq!(bytes, [0x40, 0x01]);
}
