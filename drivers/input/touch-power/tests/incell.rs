//! One retained-power cycle and a firmware reload through GENI and TLMM.
//! Pin numbers and timeouts are synthetic test resources.
use gpio::{Bias, Line, Trigger};
use hw::time::{ms, us};
use mdss_panel::power::{Delays, Power, Retention};
use mdss_panel_model::{Chip, Reset as DisplayReset};
use qcom_geni::{Config as Serial, Controller as Geni, Protocol};
use qcom_geni_model::{GeniModel, ModelConfig};
use qcom_tlmm::{Controller as Tlmm, Mode, Pin};
use qcom_tlmm_model::TlmmModel;
use regulator::{
    FixedLevel,
    sequence::{Sequence, Step},
};
use sim::{DMA_BASE, Sim, SimMmio};
use spi_model::{Target, TargetBus};
use touch::{
    control::{Edge, Panel, Reset as Policy, Setting, Volatile},
    power::{Session, State},
};
use touch_power::{Config, Controller, Rail, Reset, Source};

type Bus = Geni<SimMmio<GeniModel>>;
fn exercise<T: Target, I, D: Volatile<Bus, I, Suspend = S>, S: Copy>(
    chip: Chip,
    cs: u8,
    target: T,
    mut panel: Panel<'_, D, I, S>,
    deep: S,
    check: impl Fn(&mut T),
) {
    let mut device = GeniModel::new(ModelConfig::new(1));
    device.spi = TargetBus::default().with(cs, target);
    let h = Sim::new(device, DMA_BASE);
    let mut bus = Geni::new(h.mmio(), Serial::holi(Protocol::Spi, 24_000_000)).unwrap();
    let gpio = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut bank = Tlmm::new(gpio.mmio());
    let pin = Pin::new(6).unwrap();
    let reset = Pin::new(8).unwrap();
    bank.configure(pin, Mode::Input, Bias::Up, 4).unwrap();
    bank.configure(reset, Mode::Output(true), Bias::None, 2)
        .unwrap();
    let asserted = |low: bool| gpio.with_device(|m, _| m.input(pin, !low));
    asserted(false);
    let mut power = Controller::new(Config {
        irq: Line {
            pin,
            active_low: true,
        },
        trigger: Trigger::Falling,
        reset: Some(Reset {
            line: Line {
                pin: reset,
                active_low: true,
            },
            hold: us(20),
            settle: ms(1),
        }),
        rails: [Rail {
            source: Source::Vote(1),
            on: ms(1),
            off: us(10),
        }],
    })
    .unwrap();
    let mut display = Power::new(
        Line {
            pin: (),
            active_low: true,
        },
        Delays {
            retained_reset: ms(2),
            off_reset: ms(3),
        },
        Sequence::new([Step::new(1)]).unwrap(),
    );
    let mut lcd_reset = DisplayReset::default();
    let mut lcd_rails = [FixedLevel(1)];
    let cfg = mdss_panel_model::config();
    let mut lcd = mdss_panel::Controller::new(&cfg).unwrap();
    let mut dsi = mdss_panel_model::bus(chip);
    let mut session = Session::new();
    let mut rails = [FixedLevel(1)];
    let mut supply = ();
    let mut sync = 0;
    let mut port = power
        .port(
            &mut bank,
            &mut rails,
            &mut supply,
            |_, _| Ok(()),
            async || {
                sync += 1;
                Ok(())
            },
        )
        .unwrap();
    h.run_within(ms(3000), async {
        bus.start(&h).await.unwrap();
        session.prepare(&h, &mut port).await.unwrap();
        display
            .pre_prepare(&mut lcd_rails, &mut lcd_reset, &mut (), &h)
            .await
            .unwrap();
        display
            .prepare(&mut lcd, &mut lcd_reset, &mut (), &h)
            .await
            .unwrap();
        assert!(
            !session
                .start(&mut panel, &mut bus, &h, &mut port)
                .await
                .unwrap()
        );
        lcd.enable(&mut dsi, &h).await.unwrap();
        lcd.post_enable(&mut dsi, &h).await.unwrap();
        for value in [
            Setting::Charging(false),
            Setting::Headset(true),
            Setting::Game(true),
            Setting::Edge(Edge::Landscape90),
            Setting::Charging(true),
        ] {
            panel.set(&mut bus, &h, value).await.unwrap();
        }
        assert!(
            !session
                .suspend_wake(&mut panel, &mut bus, &h, &mut port)
                .await
                .unwrap()
        );
        lcd.disable(&mut dsi, &h).await.unwrap();
        display
            .unprepare(Retention::Keep, &mut lcd_reset, &mut (), &h)
            .await
            .unwrap();
        assert_eq!(display.held(), 1);
        // A wake signal present as we unmask must request immediate service.
        asserted(true);
        assert!(
            session
                .reload(&mut panel, &mut bus, &h, &mut port)
                .await
                .unwrap()
        );
        assert_eq!(session.state(), State::Wake);
        asserted(false);
        display
            .pre_prepare(&mut lcd_rails, &mut lcd_reset, &mut (), &h)
            .await
            .unwrap();
        display
            .prepare(&mut lcd, &mut lcd_reset, &mut (), &h)
            .await
            .unwrap();
        assert!(
            !session
                .resume(&mut panel, &mut bus, &h, &mut port)
                .await
                .unwrap()
        );
        h.with_device(|m, _| check(m.spi.target::<T>(cs).unwrap()));
        lcd.enable(&mut dsi, &h).await.unwrap();
        lcd.post_enable(&mut dsi, &h).await.unwrap();
        lcd.check(&mut dsi, &h).await.unwrap();
        panel.suspend = deep;
        session
            .suspend(&mut panel, &mut bus, &h, &mut port)
            .await
            .unwrap();
        lcd.disable(&mut dsi, &h).await.unwrap();
        display
            .unprepare(Retention::Off, &mut lcd_reset, &mut (), &h)
            .await
            .unwrap();
        session.stop(&h, &mut port).await.unwrap();
        bus.stop(&h).await.unwrap();
        display.off(&mut lcd_rails, &mut (), &h).await.unwrap();
    })
    .expect("in-cell transition timed out");
    assert_eq!(sync, 6);
    assert_eq!(power.held(), 0);
    assert_eq!(display.held(), 0);
    assert_eq!(lcd_reset.levels, [false, true, false, false, true, false]);
    assert_eq!(session.state(), State::Off);
}

#[test]
fn novatek() {
    use nt36672c::{Controller, Firmware, Panel, Suspend};
    let image = nt36672c_model::image();
    let fw = Firmware::parse(&image).unwrap();
    let mut ctl = Controller::new(nt36672c_model::CLIENT);
    let panel = Panel::new(&mut ctl, &fw, Suspend::Gesture, Policy::Pulse);
    exercise(
        Chip::Nt36672c,
        nt36672c_model::CLIENT.cs,
        nt36672c_model::Panel::new(9),
        panel,
        Suspend::Sleep,
        |m| {
            assert_eq!(m.downloads(), 3);
            assert_eq!(m.commands, [0xae, 0x7c, 0x53, 0x77, 0x7d]);
            assert_eq!(m.packets()[1], [0x7c, 40]);
        },
    );
}

#[test]
fn ilitek() {
    use ili7807s::{Controller, Firmware, Panel, Suspend};
    let image = ili7807s_model::image();
    let fw = Firmware::parse(&image).unwrap();
    let mut ctl = Controller::new(ili7807s_model::CLIENT, (720, 1600)).unwrap();
    let panel = Panel::new(&mut ctl, &fw, Suspend::Gesture([1, 0, 0]), Policy::External);
    exercise(
        Chip::Ili7807s,
        ili7807s_model::CLIENT.cs,
        ili7807s_model::Panel::default(),
        panel,
        Suspend::Sleep,
        |m| {
            assert_eq!(m.resets, 3);
            assert_eq!(
                &m.commands[m.commands.len() - 4..],
                [[1, 0x12, 2], [1, 0x11, 0], [1, 0x17, 1], [1, 0x13, 0]]
            );
        },
    );
}

#[test]
fn download_retries_require_a_dedicated_reset() {
    use ili7807s::{Controller as Touch, Firmware, Suspend};
    use ili7807s_model::{CLIENT, Fault, Panel as TargetIc, image};
    use spi_model::SimSpi;
    use touch_power_model::{
        Bank, ModelConfig as Pins, Op, Pin as Signal, Supply, Votes, clock, config,
    };
    let image = image();
    let fw = Firmware::parse(&image).unwrap();
    for (policy, corrupt, attempts, success) in [
        (Policy::External, 1, 1, false),
        (Policy::Pulse, 2, 3, true),
        (Policy::Pulse, 3, 3, false),
    ] {
        let h = clock();
        let mut power = Controller::new(config()).unwrap();
        let mut bank = Bank::new(Pins { high: true });
        let mut supplies = [Supply(6), Supply(2)];
        let mut votes = Votes::default();
        let mut target = TargetIc::default();
        target.inject(Fault::Corrupt(corrupt));
        let mut bus = SimSpi::new(TargetBus::default().with(CLIENT.cs, target));
        let mut ctl = Touch::new(CLIENT, (1080, 2400)).unwrap();
        let mut panel = Panel::new(&mut ctl, &fw, Suspend::Sleep, policy);
        let mut session = Session::new();
        {
            let mut port = power
                .port(
                    &mut bank,
                    &mut supplies,
                    &mut votes,
                    Bank::select,
                    async || Ok(()),
                )
                .unwrap();
            h.run_within(ms(800), async {
                session.prepare(&h, &mut port).await.unwrap();
                let result = session.start(&mut panel, &mut bus, &h, &mut port).await;
                if success {
                    assert_eq!(result, Ok(false));
                } else {
                    assert_eq!(
                        result,
                        Err(touch::power::Error::Panel(ili7807s::Fault::Crc.into()))
                    );
                }
                session.stop(&h, &mut port).await.unwrap();
            })
            .unwrap();
        }
        let target = bus.bus.target::<TargetIc>(CLIENT.cs).unwrap();
        assert_eq!(target.downloads(), attempts);
        assert_eq!(target.resets, u32::from(success));
        assert_eq!(
            bank.log
                .iter()
                .filter(|x| **x == Op::Output(Signal::Reset, true))
                .count(),
            if policy == Policy::Pulse {
                attempts as usize
            } else {
                0
            }
        );
        assert_eq!(session.state(), State::Off);
        assert_eq!(power.held(), 0);
    }
}
