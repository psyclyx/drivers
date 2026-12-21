//! Logical power controls with physical GPIO polarity and pad detection.
use gpio::{Input, Line, Output};
use gpio_model::{Injection, Model, ModelConfig};
use hw::{Kind, time::ms};
use i2c_model::SimI2c;
use ra9530::{
    Capacitors, Controller, Error, Fault, Mode, Reason, Receiver, State,
    outputs::{Bank, Baseline, Config, Control, Hold, Pin, Rail, Timeouts},
    regs::{CMFET, TX_CONFLICT, VOUT_SET},
};
use ra9530_model::{CONFIG, RECEIVER, Radio, TRANSMITTER};
use sim::{DMA_BASE, FlatRegs, Sim};
fn line(pin: usize) -> Line<usize> {
    Line {
        pin,
        active_low: matches!(pin, 0 | 3),
    }
}
fn config() -> Config<usize> {
    Config {
        enable: line(0),
        control: Control::Shared,
        direct: Some(line(1)),
        hold: Some(Hold {
            ldo: line(2),
            detect: line(3),
        }),
        baseline: Some(Baseline {
            normal_mv: 5000,
            boost_mv: 5200,
        }),
        handshake: true,
        timeouts: Timeouts {
            absent: ms(200),
            ..Timeouts::LINUX
        },
    }
}
struct Run {
    hal: Sim<FlatRegs>,
    pins: Model<5>,
    bank: Bank<usize>,
    controller: Controller,
    bus: SimI2c,
}
impl Run {
    fn new(mode: u8) -> Self {
        let hal = Sim::new(FlatRegs::new(0), DMA_BASE);
        let pins = Model::new(ModelConfig {
            levels: [true, false, false, false, false],
            delay: ms(0),
        });
        let bank = Bank::new(config()).unwrap();
        let mut controller = Controller::new(CONFIG).unwrap();
        let radio = Radio::new(ra9530_model::ModelConfig {
            mode,
            ..ra9530_model::ModelConfig::default()
        });
        let mut bus = SimI2c::new(radio.bus());
        hal.run(controller.start(&mut bus, &hal)).unwrap();
        Self {
            hal,
            pins,
            bank,
            controller,
            bus,
        }
    }
    fn drive(&mut self, pin: Pin, value: bool) -> ra9530::Result<()> {
        self.hal.run(
            self.bank
                .port(&mut self.pins, Some(&mut self.controller))
                .drive(&mut self.bus, &self.hal, pin, value),
        )
    }
    fn read(&mut self, pin: Pin) -> bool {
        self.hal
            .run(
                self.bank
                    .port(&mut self.pins, Some(&mut self.controller))
                    .sense(&mut self.bus, &self.hal, pin),
            )
            .unwrap()
    }
    fn radio(&mut self) -> &mut Radio {
        self.bus.bus.target_mut(CONFIG.addr).unwrap()
    }
    fn detect(&mut self) -> bool {
        self.hal
            .run(
                self.bank
                    .port(&mut self.pins, None)
                    .detect(&mut self.bus, &self.hal),
            )
            .unwrap()
    }
    fn transmit(&mut self) -> ra9530::Result<()> {
        self.hal.run(self.bank.transmit(
            &mut self.bus,
            &self.hal,
            &mut self.controller,
            TRANSMITTER,
        ))
    }
    fn check(&mut self) -> ra9530::Result<()> {
        self.hal.run(
            self.bank
                .check_tx(&mut self.bus, &self.hal, &self.controller),
        )
    }
}
#[test]
fn logical_gpio_and_recovery() {
    for i in 0..16 {
        assert_eq!(Pin::decode(i).is_ok(), matches!(i, 1 | 3..=7 | 15));
    }
    let mut cfg = config();
    cfg.direct = Some(line(3));
    assert!(Bank::new(cfg).is_err());
    let mut r = Run::new(2);
    r.drive(Pin::Receiver, true).unwrap();
    assert!(r.read(Pin::Bus));
    r.drive(Pin::Direct, true).unwrap();
    assert_eq!(r.pins.levels(), &[false, true, false, false, false]);
    r.pins.inject(Injection::Failure(1, Kind::Device));
    assert!(
        r.hal
            .run(r.bank.port(&mut r.pins, None).isolate(&mut r.bus, &r.hal))
            .is_err()
    );
    assert!(r.pins.levels()[0]);
    r.hal
        .run(r.bank.port(&mut r.pins, None).isolate(&mut r.bus, &r.hal))
        .unwrap();
    assert_eq!(r.pins.levels(), &[true, false, false, false, false]);
}
#[test]
fn hold_debounce_and_release() {
    let mut r = Run::new(2);
    r.bank.online(true);
    r.drive(Pin::Hold, true).unwrap();
    r.drive(Pin::Receiver, false).unwrap();
    r.bank.online(false);
    assert!(r.bank.held() && r.bank.reported_online() && r.read(Pin::Hold));
    r.pins.inject(Injection::Input(3, true));
    assert!(r.detect());
    assert_eq!(r.bank.next(), Some(r.hal.now() + ms(200)));
    r.hal.advance(ms(120));
    r.pins.inject(Injection::Input(3, false));
    assert!(r.detect());
    assert_eq!(r.bank.next(), None);
    r.pins.inject(Injection::Input(3, true));
    assert!(r.detect());
    r.hal.advance(ms(201));
    assert!(!r.detect());
    assert!(!r.read(Pin::Hold));
    assert!(!r.bank.reported_online());
    r.bank.online(true);
    r.drive(Pin::Hold, true).unwrap();
    assert_eq!(r.bank.next(), Some(r.hal.now() + ms(3000)));
    r.bank.online(false);
    r.drive(Pin::Hold, false).unwrap();
    assert_eq!(r.bank.next(), Some(r.hal.now() + ms(2000)));
    r.hal.advance(ms(2000));
    assert!(!r.detect());
}
#[test]
fn hold_latches_until_physical_dc_returns() {
    let mut r = Run::new(2);
    assert!(r.drive(Pin::Hold, true).is_err());
    r.bank.online(true);
    r.drive(Pin::Hold, true).unwrap();
    r.bank.online(false);
    r.drive(Pin::Hold, false).unwrap();
    assert!(r.bank.held());
    r.bank.online(true);
    assert_eq!(r.bank.next(), None);
    assert!(!r.bank.held() && r.bank.reported_online());
}
#[test]
fn reverse_handshake_retries_only_after_stop() {
    let mut r = Run::new(0);
    r.drive(Pin::Receiver, true).unwrap();
    assert!(r.drive(Pin::TxReady, true).is_err());
    r.drive(Pin::TxAvailable, true).unwrap();
    assert_eq!(r.transmit(), Err(Error::Device(Fault::Reverse)));
    r.drive(Pin::TxReady, true).unwrap();
    r.transmit().unwrap();
    assert_eq!(r.controller.state(), State::Transmitting);
    assert!(r.read(Pin::TxReady));
    r.check().unwrap();
    r.radio().raise(TX_CONFLICT);
    assert_eq!(
        r.check(),
        Err(Error::Device(Fault::Protection(TX_CONFLICT)))
    );
    r.drive(Pin::TxReady, false).unwrap();
    assert_eq!(r.bank.rail(), Rail::Retry);
    assert!(r.bank.restart_handshake().is_err());
    assert!(r.check().is_err());
    assert!(r.drive(Pin::TxReady, true).is_err());
    r.hal
        .run(r.bank.stop_tx(&mut r.bus, &r.hal, &mut r.controller))
        .unwrap();
    r.bank.restart_handshake().unwrap();
    assert!(!r.read(Pin::TxAvailable));
    assert_eq!(r.controller.state(), State::Stopped);
}
#[test]
fn dedicated_qi_terminates_over_command_port() {
    for terminate in [false, true] {
        let mut r = Run::new(2);
        let cfg = Config {
            control: Control::Separate {
                qi: line(4),
                reason: Reason::Full,
                normal: Capacitors::OneTwo,
            },
            ..config()
        };
        r.bank = Bank::new(cfg).unwrap();
        r.drive(Pin::Bus, true).unwrap();
        r.drive(Pin::Receiver, true).unwrap();
        r.bank.online(true);
        assert_eq!(r.radio().reg[CMFET as usize], 0xc0);
        r.radio().terminate = terminate;
        let result = r.drive(Pin::Receiver, false);
        assert_eq!(
            result,
            if terminate {
                Ok(())
            } else {
                Err(Error::Device(Fault::Powered))
            }
        );
        assert_eq!(r.radio().ept.len(), if terminate { 1 } else { 3 });
        assert_eq!(r.radio().reg[CMFET as usize], 0);
        assert!(r.read(Pin::Bus));
        assert!(!r.read(Pin::Receiver));
    }
}
#[test]
fn bpp_output_adjustment_is_mode_specific() {
    let mut r = Run::new(1);
    let receiver = Receiver {
        profile: Mode::Basic,
        output_mv: 5000,
        current_ma: 700,
        ..RECEIVER
    };
    r.hal
        .run(r.controller.receive(&mut r.bus, &r.hal, receiver))
        .unwrap();
    r.drive(Pin::Baseline, true).unwrap();
    assert_eq!(r.radio().word(VOUT_SET), 520);
    assert!(r.read(Pin::Baseline));
    r.drive(Pin::Baseline, false).unwrap();
    assert_eq!(r.radio().word(VOUT_SET), 500);
    r.radio().set(VOUT_SET, 900);
    assert!(r.drive(Pin::Baseline, true).is_err());
    assert_eq!(r.radio().word(VOUT_SET), 900);
}
