//! AUX polarity, power and recovery on cancellation and removal.
use gpio::{Line, Output};
use gpio_model::{Injection, Model, ModelConfig};
use hw::{Diag, Kind, Sleep, time::us, wait::delay};
use i2c_model::{PauseAfter, SimI2c};
use max77759::{
    Controller, Error, Fault, Invalid, Mode,
    Orientation::{self, Cc1, Cc2},
    Rp,
    aux::{Config, Mux, State},
    regs::{CC_STATUS, TCPC_CTRL, VENDOR_SBUSW_CTRL as SBU},
};
use max77759_model::{ADDRESS, CONFIG, Port, Target};
use regulator::{FixedLevel, Level, Manager};
use sim::{DMA_BASE, FlatRegs, Sim};

const CFG: Config<usize> = Config {
    level: 2,
    enable: Some(Line {
        pin: 0,
        active_low: true,
    }),
    select: Some(Line {
        pin: 1,
        active_low: false,
    }),
};

fn setup(product: u8, line: Orientation, source: bool) -> (Sim<FlatRegs>, SimI2c, Controller) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut peer = Port::new(product, 2);
    peer.vbus(5000);
    peer.regs[CC_STATUS as usize] = match (source, line) {
        (false, Cc1) => 0x13,
        (false, Cc2) => 0x1c,
        (true, Cc1) => 0x06,
        (true, Cc2) => 0x09,
    };
    peer.regs[SBU as usize] = 0x12;
    let mut b = SimI2c::new(peer.bus());
    let mut c = Controller::new(CONFIG);
    h.run(c.start(&mut b, &h)).unwrap();
    let role = if source {
        Mode::Source(Rp::Default)
    } else {
        Mode::Sink
    };
    h.run(c.role(&mut b, &h, role)).unwrap();
    h.run(c.orient(&mut b, &h, line)).unwrap();
    (h, b, c)
}
fn target(b: &mut SimI2c) -> &mut Port {
    &mut b.bus.target_mut::<Target>(ADDRESS).unwrap().device
}
fn route(b: &mut SimI2c) -> u8 {
    target(b).regs[SBU as usize]
}

struct Rail(u16);
impl Level for Rail {
    type Error = Kind;
    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        h: &H,
        value: u16,
    ) -> Result<(), Kind> {
        self.0 = value;
        delay(h, us(10)).await;
        Ok(())
    }
}
fn pins() -> Model<2> {
    Model::new(ModelConfig {
        levels: [false, true],
        delay: us(10),
    })
}

#[test]
fn both_switches_and_external_polarity() {
    for (product, line, expect) in [
        (0x59, Cc1, 9),
        (0x59, Cc2, 9),
        (0x79, Cc1, 0x80),
        (0x79, Cc2, 0xc0),
    ] {
        for source in [true, false] {
            let (h, mut b, mut c) = setup(product, line, source);
            let mut gpio = pins();
            let mut rail = Rail(0);
            let mut aux = Mux::new(CFG).unwrap();
            assert_eq!(
                h.run(
                    aux.bind(&mut gpio, &mut rail, &mut ())
                        .enable(&mut c, &mut b, &h, line)
                ),
                Err(Invalid::State.into())
            );
            h.run(
                aux.bind(&mut gpio, &mut rail, &mut ())
                    .isolate(&mut c, &mut b, &h),
            )
            .unwrap();
            assert_eq!(aux.state(), State::Isolated);
            assert_eq!(route(&mut b), 0);
            assert_eq!(gpio.levels(), &[true, false]);
            let before = h.now();
            h.run(
                aux.bind(&mut gpio, &mut rail, &mut ())
                    .enable(&mut c, &mut b, &h, line),
            )
            .unwrap();
            assert_eq!(aux.state(), State::Active(line));
            assert_eq!(route(&mut b), expect);
            assert_eq!(rail.0, 2);
            assert_eq!(gpio.levels(), &[false, line == Cc2]);
            assert_eq!(gpio.attempts[2].at.since(before), us(10));
            assert_eq!(gpio.attempts[2].pin, 1);
            assert_eq!(gpio.attempts[3].pin, 0);
            assert_eq!(
                h.run(
                    aux.bind(&mut gpio, &mut rail, &mut ())
                        .enable(&mut c, &mut b, &h, line)
                ),
                Err(Invalid::State.into())
            );
            h.run(
                aux.bind(&mut gpio, &mut rail, &mut ())
                    .isolate(&mut c, &mut b, &h),
            )
            .unwrap();
            assert_eq!(rail.0, 0);
            assert_eq!(gpio.levels(), &[true, false]);
            assert_eq!(route(&mut b), 0);
        }
    }
}

#[test]
fn invalid_configuration_orientation_and_rejected_votes() {
    for cfg in [
        Config { level: 0, ..CFG },
        Config {
            select: CFG.enable,
            ..CFG
        },
    ] {
        assert!(matches!(Mux::new(cfg), Err(Error::Invalid(Invalid::Aux))));
    }
    let (h, mut b, mut c) = setup(0x79, Cc2, false);
    let mut aux = Mux::new(Config::internal(2)).unwrap();
    let mut rail = FixedLevel(1);
    h.run(
        aux.bind(&mut (), &mut rail, &mut ())
            .isolate(&mut c, &mut b, &h),
    )
    .unwrap();
    for (cc, orient, line) in [
        (0x1c, 1, Cc1),
        (0x1c, 0, Cc2),
        (0x30, 1, Cc2),
        (0x1f, 1, Cc2),
        (0, 1, Cc2),
    ] {
        target(&mut b).regs[CC_STATUS as usize] = cc;
        target(&mut b).regs[TCPC_CTRL as usize] = orient;
        assert_eq!(
            h.run(
                aux.bind(&mut (), &mut rail, &mut ())
                    .enable(&mut c, &mut b, &h, line)
            ),
            Err(Invalid::Orientation.into())
        );
        assert_eq!(aux.state(), State::Isolated);
    }
    target(&mut b).regs[CC_STATUS as usize] = 0x1c;
    assert_eq!(
        h.run(
            aux.bind(&mut (), &mut rail, &mut ())
                .enable(&mut c, &mut b, &h, Cc2)
        ),
        Err(Fault::Switch(Kind::Unsupported).into())
    );
    assert_eq!(aux.state(), State::Changing);
    assert_eq!(route(&mut b), 0);
}

#[test]
fn cancellation_during_rail_gpio_and_switch_io() {
    // Put a completion delay after every I2C operation including writes.
    // The target can already be switched when the future is dropped.
    for connecting in [true, false] {
        let mut boundaries = 0;
        for i in 0..=22 {
            let (h, b, mut c) = setup(0x79, Cc2, false);
            let mut b = PauseAfter::every(b, us(10));
            let mut gpio = pins();
            let mut aux = Mux::new(CFG).unwrap();
            let mut rail = Rail(0);
            let mut manager = Manager::<2>::new();
            h.run(manager.port(&mut rail, 0).unwrap().level(&mut (), &h, 1))
                .unwrap();
            let result = {
                let mut vote = manager.port(&mut rail, 1).unwrap();
                let mut supply = ();
                let mut binding = aux.bind(&mut gpio, &mut vote, &mut supply);
                h.run(binding.isolate(&mut c, &mut b, &h)).unwrap();
                let deadline = us(i * 10 + 5);
                if connecting {
                    h.run_within(deadline, binding.enable(&mut c, &mut b, &h, Cc2))
                } else {
                    h.run(binding.enable(&mut c, &mut b, &h, Cc2)).unwrap();
                    h.run_within(deadline, binding.isolate(&mut c, &mut b, &h))
                }
            };
            if let Some(r) = result {
                r.unwrap();
                break;
            }
            boundaries += 1;
            if route(b.inner_mut()) != 0 {
                assert_eq!(rail.0, 2);
                assert_eq!(gpio.levels(), &[false, true]);
            }
            assert!(matches!(aux.state(), State::Changing | State::Isolated));
            h.run(manager.recover(&mut rail, &mut (), &h)).unwrap();
            let mut vote = manager.port(&mut rail, 1).unwrap();
            h.run(
                aux.bind(&mut gpio, &mut vote, &mut ())
                    .isolate(&mut c, &mut b, &h),
            )
            .unwrap();
            assert_eq!(aux.state(), State::Isolated);
            assert_eq!(route(b.inner_mut()), 0);
            assert_eq!(gpio.levels(), &[true, false]);
            assert_eq!(rail.0, 1);
            assert_eq!(manager.demand(), 1);
        }
        assert_eq!(boundaries, if connecting { 17 } else { 5 });
    }
}

#[test]
fn detach_during_gpio_access() {
    struct Control;
    impl Output<SimI2c> for Control {
        type Error = Kind;
        type Pin = usize;
        async fn drive<H: Sleep + Diag + ?Sized>(
            &mut self,
            b: &mut SimI2c,
            h: &H,
            pin: usize,
            high: bool,
        ) -> Result<(), Kind> {
            delay(h, us(2)).await;
            if pin == 0 && !high {
                target(b).regs[CC_STATUS as usize] = 0;
            }
            Ok(())
        }
    }
    let (h, mut b, mut c) = setup(0x79, Cc1, false);
    let mut aux = Mux::new(CFG).unwrap();
    let mut rail = Rail(0);
    h.run(
        aux.bind(&mut Control, &mut rail, &mut ())
            .isolate(&mut c, &mut b, &h),
    )
    .unwrap();
    assert_eq!(
        h.run(
            aux.bind(&mut Control, &mut rail, &mut ())
                .enable(&mut c, &mut b, &h, Cc1)
        ),
        Err(Invalid::Orientation.into())
    );
    assert_eq!(route(&mut b), 0);
    assert_eq!(aux.state(), State::Changing);
    assert_eq!(rail.0, 2);
    h.run(
        aux.bind(&mut Control, &mut rail, &mut ())
            .isolate(&mut c, &mut b, &h),
    )
    .unwrap();
    assert_eq!(rail.0, 0);
}

#[test]
fn failed_gpio_switch_readback_and_removal() {
    let (h, mut b, mut c) = setup(0x79, Cc1, false);
    let mut aux = Mux::new(CFG).unwrap();
    let mut gpio = pins();
    let mut rail = Rail(0);
    for failure in [0, 1, 2] {
        h.run(
            aux.bind(&mut gpio, &mut rail, &mut ())
                .isolate(&mut c, &mut b, &h),
        )
        .unwrap();
        let fault = if failure == 2 {
            target(&mut b).ignore = Some(SBU);
            Fault::Sbu(0)
        } else {
            gpio.inject(Injection::Failure(failure, Kind::Timeout));
            Fault::Switch(Kind::Timeout)
        };
        assert_eq!(
            h.run(
                aux.bind(&mut gpio, &mut rail, &mut ())
                    .enable(&mut c, &mut b, &h, Cc1)
            ),
            Err(fault.into())
        );
        assert_eq!(aux.state(), State::Changing);
        assert_eq!(route(&mut b), 0);
    }
    h.run(
        aux.bind(&mut gpio, &mut rail, &mut ())
            .isolate(&mut c, &mut b, &h),
    )
    .unwrap();
    h.run(
        aux.bind(&mut gpio, &mut rail, &mut ())
            .enable(&mut c, &mut b, &h, Cc1),
    )
    .unwrap();
    target(&mut b).ignore = Some(SBU);
    assert_eq!(
        h.run(
            aux.bind(&mut gpio, &mut rail, &mut ())
                .isolate(&mut c, &mut b, &h)
        ),
        Err(Fault::Sbu(0x80).into())
    );
    assert_eq!(rail.0, 2);
    assert!(!gpio.levels()[0]);
    b.vanish();
    assert_eq!(
        h.run(
            aux.bind(&mut gpio, &mut rail, &mut ())
                .isolate(&mut c, &mut b, &h)
        ),
        Err(Error::Gone)
    );
    h.run(
        aux.bind(&mut gpio, &mut rail, &mut ())
            .release_removed(&mut b, &h),
    )
    .unwrap();
    assert_eq!(rail.0, 0);
    assert_eq!(gpio.levels(), &[true, false]);
    assert_eq!(aux.state(), State::Unknown);
}
