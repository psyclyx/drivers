//! The pad from its reset to its reports, over the ideal adapter.

mod common;

use common::*;
use core::time::Duration;
use hw::{Instant, Kind};
use i2c::ErrorKind;
use i2c_model::{BusEvent, Fault as BusFault};
use rmi4::{Buttons, Config, Error, Fault, Invalid, Rmi4, Sensor, State, Tool, Unsupported};
use rmi4_model::{FIRMWARE, ModelConfig, Rmi4Model, Touch};

const BOTH: [ModelConfig; 2] = [ModelConfig::clickpad(), ModelConfig::newer()];

#[test]
fn attaching_touches_nothing() {
    let (sim, mut bus, mut pad) = world(Rmi4Model::new(BOTH[0]), CLICKPAD);
    assert_eq!(pad.state(), State::Attached);
    assert!(pad.info().is_none());
    let r = sim.run(pad.attention(&mut bus, &sim));
    assert_eq!(r, Err(Error::Invalid(Invalid::NotStarted)));
    assert_eq!(bus.0.bus.events(), []);
}

#[test]
fn both_generations_say_the_same_about_themselves() {
    for cfg in BOTH {
        let (sim, mut bus, pad, info) = started(cfg);
        assert_eq!(info.properties.name(), "TM0000-001");
        assert_eq!((info.properties.manufacturer, info.firmware), (1, FIRMWARE));
        assert_eq!(
            info.sensor,
            Some(Sensor {
                max_x: 1936,
                max_y: 1057,
                x_mm: 96,
                y_mm: 52,
                contacts: 5
            })
        );
        assert!(info.clickpad && !info.bootloader && pad.has_pass());
        assert_eq!((info.buttons, info.stick_buttons), (1, 3));
        assert_eq!(pad.state(), State::Running);
        // Linux waits this long after the reset.
        assert!(sim.now().since(Instant::ZERO) >= Duration::from_millis(30));
        let m = model(&mut bus);
        assert_eq!(m.stats().naks, 0);
        // Configured, and all enabled but the relative reports and the port.
        assert_eq!(m.register(0x60) & 0x83, 0x80);
        let port = m.function(0x03).unwrap().mask() as u8;
        let relative = 1 << 3;
        assert_eq!(m.register(0x61), !(port | relative) & 0x3f);
    }
}

#[test]
fn only_the_pads_address_is_used() {
    let (_, mut bus, _, _) = started(BOTH[0]);
    let _ = model(&mut bus);
    for e in bus.0.bus.events() {
        if let BusEvent::Start { addr, ack, .. } = e {
            assert_eq!((*addr, *ack), (rmi4::ADDR, true));
        }
    }
}

#[test]
fn fingers_come_from_the_far_edge() {
    for cfg in BOTH {
        let (sim, mut bus, mut pad, _) = started(cfg);
        assert_eq!(heard(&sim, &mut bus, &mut pad), None);
        model(&mut bus).touch(&[finger(100, 57), None, finger(1900, 1057)]);
        let r = heard(&sim, &mut bus, &mut pad).unwrap();
        let t = r.touches.unwrap();
        let c = t[0].unwrap();
        assert_eq!((c.tool, c.x, c.y, c.z), (Tool::Finger, 100, 1000, 60));
        assert_eq!((c.wx, c.wy), (4, 5));
        assert_eq!(t[1], None);
        assert_eq!(t[2].map(|c| (c.x, c.y)), Some((1900, 0)));
        assert_eq!((r.buttons, r.restarted), (None, false));
        model(&mut bus).touch(&[]);
        let r = heard(&sim, &mut bus, &mut pad).unwrap();
        assert!(r.touches.unwrap().iter().all(Option::is_none));
    }
}

#[test]
fn a_pad_may_know_a_palm() {
    let (sim, mut bus, mut pad, _) = started(BOTH[1]);
    let palm = Touch {
        palm: true,
        ..finger(5, 5).unwrap()
    };
    model(&mut bus).touch(&[Some(palm)]);
    let r = heard(&sim, &mut bus, &mut pad).unwrap();
    assert_eq!(r.touches.unwrap()[0].unwrap().tool, Tool::Palm);
}

#[test]
fn the_click_and_the_sticks_buttons() {
    for cfg in BOTH {
        let (sim, mut bus, mut pad, _) = started(cfg);
        for (pins, want) in [
            (0b00_0001, Buttons { pad: 1, stick: 0 }),
            (0b00_1001, Buttons { pad: 1, stick: 1 }),
            (0b01_0000, Buttons { pad: 0, stick: 2 }),
            (0b10_0000, Buttons { pad: 0, stick: 4 }),
            (0, Buttons::default()),
        ] {
            model(&mut bus).press(pins);
            let r = heard(&sim, &mut bus, &mut pad).unwrap();
            assert_eq!((r.buttons, r.touches), (Some(want), None));
        }
    }
}

#[test]
fn without_a_port_the_sticks_pins_are_the_pads() {
    let cfg = ModelConfig {
        pass: false,
        ..BOTH[0]
    };
    let (sim, mut bus, mut pad) = world(
        Rmi4Model::new(cfg),
        Config::SYNAPTICS.with_stick_buttons(true),
    );
    let info = sim.run(pad.start(&mut bus, &sim)).unwrap();
    assert_eq!((info.buttons, info.stick_buttons), (4, 0));
    assert!(!info.clickpad);
    let r = sim.run(pad.pass_write(&mut bus, &sim, 0xff));
    assert_eq!(r, Err(Error::Unsupported(Unsupported::PassThrough)));
}

#[test]
fn the_device_behind_the_pad_is_heard_when_it_is_open() {
    let m = Rmi4Model::new(BOTH[0]).with_device(|b| vec![0xfa, !b]);
    let (sim, mut bus, mut pad) = world(m, CLICKPAD);
    sim.run(pad.start(&mut bus, &sim)).unwrap();
    // Spoken before anybody listened.
    model(&mut bus).pass(&[0xaa, 0x00]);
    assert_eq!(heard(&sim, &mut bus, &mut pad), None);
    sim.run(pad.pass_open(&mut bus, &sim)).unwrap();
    sim.run(pad.pass_write(&mut bus, &sim, 0xf2)).unwrap();
    assert_eq!(model(&mut bus).sent(), [0xf2]);
    let r = heard(&sim, &mut bus, &mut pad).unwrap();
    let got: Vec<u8> = r.passed.bytes().iter().map(|b| b.data).collect();
    assert_eq!(got, [0xfa, 0x0d]);
    model(&mut bus).pass_broken(3);
    let r = heard(&sim, &mut bus, &mut pad).unwrap();
    assert!(r.passed.bytes()[0].parity);
    sim.run(pad.pass_close(&mut bus, &sim)).unwrap();
    model(&mut bus).pass(&[1]);
    assert_eq!(heard(&sim, &mut bus, &mut pad), None);
}

#[test]
fn the_mapping_table_is_reused() {
    let (sim, mut bus, mut pad, _) = started(BOTH[0]);
    let mut before = None;
    for i in 0..4 {
        model(&mut bus).touch(&[finger(i, i)]);
        heard(&sim, &mut bus, &mut pad).unwrap();
        let now = model(&mut bus).stats().mapped;
        if i > 0 {
            assert_eq!(before, Some(now), "a report costs no more entries");
        }
        before = Some(now);
    }
}

#[test]
fn a_pad_that_restarts_is_configured_again() {
    for cfg in BOTH {
        let (sim, mut bus, mut pad, _) = started(cfg);
        sim.run(pad.pass_open(&mut bus, &sim)).unwrap();
        model(&mut bus).touch(&[finger(1, 1)]);
        heard(&sim, &mut bus, &mut pad).unwrap();
        let mask = model(&mut bus).register(0x61);
        model(&mut bus).restart();
        // Its mapping table is empty, so the first transfer fails.
        assert!(model(&mut bus).take_attention());
        assert!(sim.run(pad.attention(&mut bus, &sim)).is_err());
        let r = sim.run(pad.look(&mut bus, &sim)).unwrap();
        assert!(r.restarted);
        assert!(r.touches.unwrap().iter().all(Option::is_none));
        assert_eq!(model(&mut bus).register(0x61), mask);
        assert_eq!(model(&mut bus).register(0x60) & 0x80, 0x80);
        model(&mut bus).touch(&[finger(7, 7)]);
        let r = heard(&sim, &mut bus, &mut pad).unwrap();
        assert_eq!(r.touches.unwrap()[0].map(|c| c.x), Some(7));
    }
}

#[test]
fn sleeping_and_waking() {
    let (sim, mut bus, mut pad, _) = started(BOTH[0]);
    sim.run(pad.suspend(&mut bus, &sim)).unwrap();
    assert_eq!(pad.state(), State::Asleep);
    assert_eq!(model(&mut bus).register(0x60) & 0x03, 1);
    sim.run(pad.resume(&mut bus, &sim, false)).unwrap();
    assert_eq!(model(&mut bus).register(0x60) & 0x03, 0);
    // Without power in between.
    sim.run(pad.suspend(&mut bus, &sim)).unwrap();
    model(&mut bus).reset();
    sim.run(pad.resume(&mut bus, &sim, true)).unwrap();
    assert_eq!(pad.state(), State::Running);
    model(&mut bus).touch(&[finger(7, 7)]);
    assert!(heard(&sim, &mut bus, &mut pad).is_some());
}

#[test]
fn what_is_not_such_a_pad_is_refused() {
    let odd = ModelConfig {
        version: 1,
        ..BOTH[0]
    };
    let (sim, mut bus, mut pad) = world(Rmi4Model::new(odd), CLICKPAD);
    let r = sim.run(pad.start(&mut bus, &sim));
    assert_eq!(r, Err(Error::Unsupported(Unsupported::Version(1))));

    let (sim, mut bus, mut pad) = world(Rmi4Model::new(BOTH[0]), CLICKPAD);
    model(&mut bus).vanish();
    assert_eq!(sim.run(pad.start(&mut bus, &sim)), Err(Error::Gone));

    // An adapter that cannot hear the pad.
    let (sim, bus, mut pad) = world(Rmi4Model::new(BOTH[0]), CLICKPAD);
    let mut bare = i2c::Emulated(i2c_model::SimI2c::new(bus.0.bus));
    let r = sim.run(pad.start(&mut bare, &sim));
    assert_eq!(r, Err(Error::Unsupported(Unsupported::Adapter)));
    assert_eq!(bare.0.bus.events(), []);

    assert_eq!(
        Rmi4::new(i2c::Client::new(i2c::Addr::new(0x00)), CLICKPAD),
        Err(Invalid::Address)
    );
}

#[test]
fn an_error_of_the_bus_is_passed_on_and_looked_past() {
    let (sim, mut bus, mut pad, _) = started(BOTH[0]);
    model(&mut bus).press(1);
    bus.0.inject(BusFault::Fail {
        kind: ErrorKind::ArbitrationLost,
        times: 1,
    });
    let e = sim.run(pad.attention(&mut bus, &sim)).unwrap_err();
    assert!(matches!(e, Error::Device(Fault::Bus(_))));
    assert_eq!(e.kind(), Kind::Device);
    let r = sim.run(pad.look(&mut bus, &sim)).unwrap();
    assert_eq!(r.buttons, Some(Buttons { pad: 1, stick: 0 }));
    assert!(r.touches.is_some() && !r.restarted);
}

/// Every transfer of the start fails once: an error each time, and the next
/// start works.
#[test]
fn a_start_can_fail_anywhere_and_be_repeated() {
    let (sim, mut bus, mut pad) = world(Rmi4Model::new(BOTH[1]), CLICKPAD);
    sim.run(pad.start(&mut bus, &sim)).unwrap();
    let all = bus.0.transfers;
    for n in 0..all {
        let (sim, bus, mut pad) = world(Rmi4Model::new(BOTH[1]), CLICKPAD);
        let mut bus = i2c::Emulated(FailAt(bus.0, n));
        let r = sim.run(pad.start(&mut bus, &sim));
        // The one that Linux ignores.
        if let Ok(info) = r {
            assert_eq!(Some(info), pad.info(), "transfer {n} of {all}");
            continue;
        }
        sim.run(pad.start(&mut bus, &sim)).expect("again");
    }
}

/// An adapter that loses the arbitration of one transfer.
struct FailAt(i2c_model::SimI2c, u64);

impl i2c::Adapter for FailAt {
    type Error = ErrorKind;
    fn functionality(&self) -> i2c::Func {
        self.0.functionality()
    }
}

impl i2c::I2c for FailAt {
    fn transfer<H: hw::Sleep + hw::Diag + ?Sized>(
        &mut self,
        hal: &H,
        msgs: &mut [i2c::Msg<'_>],
    ) -> impl Future<Output = Result<(), ErrorKind>> {
        if self.0.transfers == self.1 {
            self.0.inject(BusFault::Fail {
                kind: ErrorKind::ArbitrationLost,
                times: 1,
            });
        }
        self.0.transfer(hal, msgs)
    }
}
