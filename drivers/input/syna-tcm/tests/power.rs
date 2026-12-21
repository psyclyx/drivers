//! Complete powered suspend and resume with the shared IRQ worker.
use hw::{Kind, NopHal, error::BusError, testing::assert_send, time::ms};
use i2c_model::SimI2c;
use spi_model::{SimSpi, TargetBus};
use syna_tcm::{
    Controller, Error, Fault, Protocol, Setting, State, Timeouts,
    dynamic::{Field, Wake},
    power::{Cold, Panel, Policy, Reset, Sensing},
};
use syna_tcm_model::{CLIENT, Injection, ModelConfig, Panel as Sensor, legacy};
use touch::power::{Error as Failure, Session, State as Power};
use touch_power::{Controller as Sequencer, Delivery};
use touch_power_model::{Bank, ModelConfig as Levels, Op, Pin, Supply, Votes, clock, config};

fn spi(protocol: Protocol) -> SimSpi {
    SimSpi::new(TargetBus::default().with(0, Sensor::new(protocol)))
}
fn chip(bus: &mut SimSpi) -> &mut Sensor {
    bus.bus.target(0).unwrap()
}
const ACTIVE: [Setting; 3] = [
    Setting::Value(Field::CoordinateFilter, 1),
    Setting::Rate(1),
    Setting::Value(Field::Heatmap, 4),
];

#[test]
fn int2_suspend_and_wake() {
    for protocol in [Protocol::V1, Protocol::V2] {
        let h = clock();
        let mut bus = spi(protocol);
        let mut c = Controller::new(CLIENT, 8);
        let mut buf = [0; 2048];
        let mut panel = Panel::new(&mut c, &mut buf, &ACTIVE, Policy::INT2).unwrap();
        let mut session = Session::new();
        let mut power = Sequencer::new(config()).unwrap();
        let mut pins = Bank::new(Levels { high: true });
        let mut supplies = [Supply(0), Supply(1)];
        let mut votes = Votes::default();
        let mut port = power
            .port(
                &mut pins,
                &mut supplies,
                &mut votes,
                Bank::select,
                async || Ok(()),
            )
            .unwrap();
        assert!(
            !h.run(session.start(&mut panel, &mut bus, &h, &mut port))
                .unwrap()
        );
        assert_eq!(chip(&mut bus).parameters[0xf8], 1);
        chip(&mut bus).inject(Injection::Reset);
        h.run(session.suspend(&mut panel, &mut bus, &h, &mut port))
            .unwrap();
        assert_eq!(session.state(), Power::Asleep);
        assert!(chip(&mut bus).sleeping);
        chip(&mut bus).parameters[9] = 1;
        h.run(session.resume(&mut panel, &mut bus, &h, &mut port))
            .unwrap();
        let sensor = chip(&mut bus);
        assert!(!sensor.sleeping);
        assert_eq!(sensor.parameters[9], 0);
        assert_eq!(sensor.parameters[0xf8], 1);
        assert_eq!(sensor.parameters[0xfc], 4);
        let commands: Vec<_> = sensor
            .commands
            .iter()
            .filter(|(cmd, _)| *cmd != 7 && *cmd != 10)
            .map(|v| v.0)
            .collect();
        assert!(commands.ends_with(&[0x2c, 0x2d, 0x23, 0x24, 2, 0x20, 0x25, 0x24, 0x24, 0x24]));
        assert!(!commands.contains(&0x27));
        h.run(session.stop(&h, &mut port)).unwrap();
        assert_eq!(
            pins.log
                .iter()
                .filter(|op| **op == Op::Output(Pin::Reset, false))
                .count(),
            2
        );
        assert_eq!(votes.writes.len(), 4);
    }
}

#[test]
fn reset_retries_and_failure_keep_irq_masked() {
    let h = clock();
    let mut bus = spi(Protocol::V2);
    let mut c = Controller::new(CLIENT, 8);
    let mut buf = [0; 2048];
    let mut panel = Panel::new(&mut c, &mut buf, &ACTIVE, Policy::INT2).unwrap();
    let mut session = Session::new();
    let mut power = Sequencer::new(config()).unwrap();
    let mut pins = Bank::new(Levels { high: true });
    let mut supplies = [Supply(0), Supply(1)];
    let mut votes = Votes::default();
    {
        let mut port = power
            .port(
                &mut pins,
                &mut supplies,
                &mut votes,
                Bank::select,
                async || Ok(()),
            )
            .unwrap();
        h.run(session.start(&mut panel, &mut bus, &h, &mut port))
            .unwrap();
        let error = h
            .run(session.suspend(&mut panel, &mut bus, &h, &mut port))
            .unwrap_err();
        assert_eq!(error, Failure::Panel(Error::Device(Fault::Status(4))));
    }
    assert_eq!(power.delivery(), Delivery::Masked);
    assert_eq!(
        pins.log
            .iter()
            .filter(|op| **op == Op::Output(Pin::Reset, false))
            .count(),
        4
    );
    assert_eq!(session.state(), Power::Busy);
    assert!(!chip(&mut bus).sleeping);
    let mut port = power
        .port(
            &mut pins,
            &mut supplies,
            &mut votes,
            Bank::select,
            async || Ok(()),
        )
        .unwrap();
    h.run(session.stop(&h, &mut port)).unwrap();
    assert_eq!(power.held(), 0);
}
#[test]
fn unconfirmed_firmware_rejection() {
    let h = clock();
    let mut bus = spi(Protocol::V2);
    let mut c = Controller::new(CLIENT, 8);
    let mut buf = [0; 2048];
    let mut panel = Panel::new(&mut c, &mut buf, &ACTIVE, Policy::STANDARD).unwrap();
    let mut session = Session::new();
    let mut power = Sequencer::new(config()).unwrap();
    let mut pins = Bank::new(Levels { high: true });
    let mut supplies = [Supply(0), Supply(1)];
    let mut votes = Votes::default();
    let mut port = power
        .port(
            &mut pins,
            &mut supplies,
            &mut votes,
            Bank::select,
            async || Ok(()),
        )
        .unwrap();
    h.run(session.start(&mut panel, &mut bus, &h, &mut port))
        .unwrap();
    h.run(session.suspend(&mut panel, &mut bus, &h, &mut port))
        .unwrap();
    chip(&mut bus).inject(Injection::Reject(0x24));
    let error = h
        .run(session.resume(&mut panel, &mut bus, &h, &mut port))
        .unwrap_err();
    assert_eq!(error.bus_kind(), Kind::Device);
    assert_eq!(session.state(), Power::Busy);
    assert_eq!(c.state(), State::Failed);
    assert_eq!(power.delivery(), Delivery::Masked);
}
#[test]
fn gestures_for_hub() {
    let h = clock();
    let mut bus = spi(Protocol::V2);
    let mut c = Controller::new(CLIENT, 8);
    let mut buf = [0; 2048];
    let policy = Policy {
        cold: Cold::Prepared,
        sensing: Sensing::Gesture(Wake::Hold),
        ..Policy::STANDARD
    };
    let mut session = Session::new();
    let mut power = Sequencer::new(config()).unwrap();
    let mut pins = Bank::new(Levels { high: true });
    let mut supplies = [Supply(0), Supply(1)];
    let mut votes = Votes::default();
    let mut port = power
        .port(
            &mut pins,
            &mut supplies,
            &mut votes,
            Bank::select,
            async || Ok(()),
        )
        .unwrap();
    h.run(session.prepare(&h, &mut port)).unwrap();
    h.run(c.identify(&mut bus, &h, &mut buf)).unwrap();
    let mut panel = Panel::new(&mut c, &mut buf, &ACTIVE, policy).unwrap();
    h.run(session.start(&mut panel, &mut bus, &h, &mut port))
        .unwrap();
    h.run(session.suspend(&mut panel, &mut bus, &h, &mut port))
        .unwrap();
    let sensor = chip(&mut bus);
    assert_eq!(
        (
            sensor.sleeping,
            sensor.parameters[9],
            sensor.parameters[0xfe],
            sensor.parameters[0xfc]
        ),
        (false, 1, 2, 1)
    );
    h.run(session.resume(&mut panel, &mut bus, &h, &mut port))
        .unwrap();
    assert_eq!(chip(&mut bus).parameters[9], 0);
    assert_eq!(chip(&mut bus).parameters[0xfc], 4);
    h.run(session.stop(&h, &mut port)).unwrap();
}

#[test]
fn software_reset_over_fragmented_i2c() {
    let h = clock();
    let mut bus = SimI2c::new(i2c_model::TargetBus::new().with(
        legacy::CLIENT.addr,
        legacy::I2cPanel::new(ModelConfig::new(Protocol::V1)),
    ));
    let mut buf = [0; 2048];
    let mut packet = [0; 6];
    let mut c = Controller::i2c(legacy::CLIENT, &mut packet, 0).unwrap();
    let mut power = Sequencer::new(config()).unwrap();
    let mut pins = Bank::new(Levels { high: true });
    let mut supplies = [Supply(0), Supply(1)];
    let mut votes = Votes::default();
    let mut port = power
        .port(
            &mut pins,
            &mut supplies,
            &mut votes,
            Bank::select,
            async || Ok(()),
        )
        .unwrap();
    let mut session = Session::new();
    let policy = Policy {
        cold: Cold::Detect,
        sensing: Sensing::Int2(Reset::Software(Timeouts::RESET)),
        reset_retries: 0,
    };
    let mut panel = Panel::new(&mut c, &mut buf, &ACTIVE, policy).unwrap();
    h.run(session.start(&mut panel, &mut bus, &h, &mut port))
        .unwrap();
    let start = h.now();
    h.run(session.suspend(&mut panel, &mut bus, &h, &mut port))
        .unwrap();
    assert!(h.now().since(start) >= ms(200));
    h.run(session.resume(&mut panel, &mut bus, &h, &mut port))
        .unwrap();
    h.run(session.stop(&h, &mut port)).unwrap();
    let sensor: &mut legacy::I2cPanel = bus.bus.target_mut(legacy::CLIENT.addr).unwrap();
    assert!(sensor.panel.commands.contains(&(4, Vec::new())));
    assert_eq!(sensor.panel.parameters[0xf8], 1);
}

fn size(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn send() {
    let mut bus =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::SPI_CONFIG).unwrap();
    let mut session = Session::new();
    let mut power = Sequencer::new(config()).unwrap();
    let mut pins = Bank::new(Levels { high: true });
    let mut supplies = [Supply(0), Supply(1)];
    let mut votes = Votes::default();
    let mut port = power
        .port(
            &mut pins,
            &mut supplies,
            &mut votes,
            Bank::select,
            async || Ok(()),
        )
        .unwrap();
    let mut c = Controller::new(CLIENT, 8);
    let mut buf = [0; 2048];
    let mut panel = Panel::new(&mut c, &mut buf, &ACTIVE, Policy::INT2).unwrap();
    size(
        "start with IRQ",
        session.start(&mut panel, &mut bus, &NopHal, &mut port),
    );
    size(
        "suspend with IRQ",
        session.suspend(&mut panel, &mut bus, &NopHal, &mut port),
    );
    size(
        "resume with IRQ",
        session.resume(&mut panel, &mut bus, &NopHal, &mut port),
    );
}

#[test]
fn retained_gesture_irq_and_reload() {
    let h = clock();
    let mut bus = spi(Protocol::V2);
    let sensor = chip(&mut bus);
    sensor.format.splice(..0, [0x10, 8]);
    let mut controller = Controller::new(CLIENT, 8);
    let mut buf = [0; 2048];
    let policy = Policy {
        sensing: Sensing::Gesture(Wake::Tap),
        ..Policy::STANDARD
    };
    let mut session = Session::new();
    let mut power = Sequencer::new(config()).unwrap();
    let mut pins = Bank::new(Levels { high: true });
    let mut supplies = [Supply(0), Supply(1)];
    let mut votes = Votes::default();
    let mut port = power
        .port(
            &mut pins,
            &mut supplies,
            &mut votes,
            Bank::select,
            async || Ok(()),
        )
        .unwrap();
    {
        let mut panel = Panel::new(&mut controller, &mut buf, &ACTIVE, policy).unwrap();
        h.run(session.start(&mut panel, &mut bus, &h, &mut port))
            .unwrap();
        h.run(session.suspend_wake(&mut panel, &mut bus, &h, &mut port))
            .unwrap();
        assert_eq!(session.state(), Power::Wake);
        h.run(session.reload(&mut panel, &mut bus, &h, &mut port))
            .unwrap();
        assert_eq!(session.state(), Power::Wake);
    }
    chip(&mut bus).queue(0x11, &[6, 0, 0, 0]);
    let syna_tcm::Event::Touch(touch, None) =
        h.run(controller.report(&mut bus, &h, &mut buf)).unwrap()
    else {
        panic!()
    };
    assert_eq!(touch.gesture, 6);
    let mut panel = Panel::new(&mut controller, &mut buf, &ACTIVE, policy).unwrap();
    h.run(session.resume(&mut panel, &mut bus, &h, &mut port))
        .unwrap();
    assert_eq!(session.state(), Power::Running);
    h.run(session.stop(&h, &mut port)).unwrap();
}
