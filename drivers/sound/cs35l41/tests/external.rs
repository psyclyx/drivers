//! Native and GPIO-selected amplifiers sharing the same SPI lines.
mod common;
use cirrus_dsp::Transport;
use cs35l41::{
    Controller, Error, Output, SpiPort, Stream,
    regs::{DEVID, SP_FRAME_RX_SLOT},
};
use cs35l41_model::{Amplifier, CLIENT, LEVEL, ModelConfig, STREAM, target};
use exynos_pinctrl::{
    Controller as Pins, Group, Pin,
    regs::{DAT, PINCTRL},
};
use exynos_pinctrl_model::PinModel;
use exynos_usi::{Config, Controller as Host, regs::SPI};
use exynos_usi_model::{ModelConfig as UsiConfig, SPI_CONFIG, UsiModel};
use gpio::Line;
use hw::time::{ms, us};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use spi::{
    Client,
    external::{Config as Selection, Select, State},
};
use spi_model::{Target, TargetBus};

const ALT: Client = Client { cs: 1, ..CLIENT };
const GROUP: Group = Group::Peric0;

struct Checked {
    pins: Sim<PinModel>,
    external: bool,
    amp: cirrus_dsp_model::Target<Amplifier>,
}
impl Checked {
    fn check(&self) {
        let asserted = self.pins.with_device(|m, _| m.reg(DAT.at(1, 32)) & 2 == 0);
        assert_eq!(asserted, self.external);
    }
}
impl Target for Checked {
    fn select(&mut self) {
        self.check();
        self.amp.select();
    }
    fn exchange(&mut self, byte: u8) -> u8 {
        self.check();
        self.amp.exchange(byte)
    }
    fn deselect(&mut self) {
        self.check();
        self.amp.deselect();
    }
}

fn pair() -> (Sim<UsiModel>, Sim<PinModel>, Line<Pin>, Select) {
    let p = Sim::new(PinModel::new(GROUP), DMA_BASE);
    let line = Line {
        pin: GROUP.pin(1, 1).unwrap(),
        active_low: true,
    };
    let mut pins = Pins::new(p.mmio(), GROUP);
    line.set_direction(&mut pins, Some(false)).unwrap();
    let chip = |external| Checked {
        pins: p.clone(),
        external,
        amp: target(),
    };
    let mut m = UsiModel::new(UsiConfig {
        protocol: SPI_CONFIG.protocol,
    });
    m.external_cs(ALT.cs);
    m.spi = TargetBus::default()
        .with(CLIENT.cs, chip(false))
        .with(ALT.cs, chip(true));
    let sel = Select::new(Selection {
        cs: ALT.cs,
        setup: us(2),
        hold: us(3),
    });
    (Sim::new(m, DMA_BASE), p, line, sel)
}
fn config() -> Config {
    Config {
        input_hz: 16_000_000,
        ..SPI_CONFIG
    }
}

async fn play(
    s: &Sim<UsiModel>,
    amp: &mut Controller,
    bus: &mut impl spi::Spi,
    c: Client,
    rx: [u8; 2],
) {
    let mut io = SpiPort::new(bus, c, 128).unwrap();
    amp.start(&mut io, s).await.unwrap();
    amp.configure(
        &mut io,
        s,
        Stream {
            rx,
            tx: [None; 4],
            ..STREAM
        },
    )
    .await
    .unwrap();
    amp.play(&mut io, s, Output::Direct, LEVEL).await.unwrap();
}

#[test]
fn isolated_chip_selects_through_dual_playback() {
    let (s, p, line, mut sel) = pair();
    let mut host = Host::new(s.mmio(), config()).unwrap();
    let mut pins = Pins::new(p.mmio(), GROUP);
    let mut native = Controller::new(common::config()).unwrap();
    let mut external = Controller::new(common::config()).unwrap();
    s.run_within(ms(500), async {
        host.start(&s).await.unwrap();
        play(&s, &mut native, &mut host, CLIENT, [1, 0]).await;
        {
            let mut secondary = host.secondary(ALT.cs).unwrap();
            let mut port = sel.port(&mut secondary, |active| {
                line.write_checked(&mut pins, active)
            });
            play(&s, &mut external, &mut port, ALT, [0, 1]).await;
        }
        assert_eq!(sel.state(), State::Idle);
        assert!(!line.read(&pins).unwrap());
        s.with_device(|m, _| {
            assert_eq!(m.selection(), 1);
            let mut slots = |client: Client| {
                m.spi
                    .target::<Checked>(client.cs)
                    .unwrap()
                    .amp
                    .device
                    .reg(SP_FRAME_RX_SLOT)
            };
            assert_ne!(slots(CLIENT), slots(ALT));
        });
        let mut io = SpiPort::new(&mut host, CLIENT, 128).unwrap();
        native.shutdown(&mut io, &s).await.unwrap();
        let mut secondary = host.secondary(ALT.cs).unwrap();
        let mut port = sel.port(&mut secondary, |active| {
            line.write_checked(&mut pins, active)
        });
        let mut io = SpiPort::new(&mut port, ALT, 128).unwrap();
        external.shutdown(&mut io, &s).await.unwrap();
        host.stop(&s);
    })
    .expect("hung");
    assert_eq!(sel.state(), State::Idle);
    assert!(!line.read(&pins).unwrap());
    for (trace, map) in [(s.records(), SPI), (p.records(), PINCTRL)] {
        assert_eq!(audit::fences(&trace, map).count(), 0);
        assert_eq!(audit::sync(&trace, map).count(), 0);
    }
}

#[test]
fn cancel_while_asserting_external_then_play_native() {
    use core::{
        pin::pin,
        task::{Context, Waker},
    };
    let (s, p, line, mut sel) = pair();
    let mut host = Host::new(s.mmio(), config()).unwrap();
    let mut pins = Pins::new(p.mmio(), GROUP);
    s.run_within(ms(500), async {
        host.start(&s).await.unwrap();
        {
            let mut secondary = host.secondary(ALT.cs).unwrap();
            let mut port = sel.port(&mut secondary, |active| {
                line.write_checked(&mut pins, active)
            });
            let mut io = SpiPort::new(&mut port, ALT, 128).unwrap();
            let mut fut = pin!(io.read(&s, DEVID));
            assert!(
                fut.as_mut()
                    .poll(&mut Context::from_waker(Waker::noop()))
                    .is_pending()
            );
        }
        assert_eq!(sel.state(), State::Busy);
        assert!(line.read(&pins).unwrap());
        s.with_device(|m, _| assert_eq!(m.spi.messages.len(), 0));
        host.stop(&s);
        sel.release(&s, |active| line.write_checked(&mut pins, active))
            .await
            .unwrap();
        assert_eq!(sel.state(), State::Idle);
        assert!(!line.read(&pins).unwrap());
        host.start(&s).await.unwrap();
        let mut native = Controller::new(common::config()).unwrap();
        play(&s, &mut native, &mut host, CLIENT, [1, 0]).await;
        let mut io = SpiPort::new(&mut host, CLIENT, 128).unwrap();
        native.shutdown(&mut io, &s).await.unwrap();
        host.stop(&s);
    })
    .expect("hung");
}

fn identify(plan: &Removal) -> cs35l41::Result<u32> {
    let (s, p, line, mut sel) = pair();
    let mut host = Host::new(Faulty::new(s.mmio(), plan), config()).unwrap();
    let mut pins = Pins::new(Faulty::new(p.mmio(), plan), GROUP);
    s.run_within(ms(500), async {
        if let Err(e) = host.start(&s).await {
            assert_eq!(e, exynos_usi::Error::Gone);
            return Err(Error::Gone);
        }
        let mut secondary = host.secondary(ALT.cs).unwrap();
        let mut port = sel.port(&mut secondary, |active| {
            line.write_checked(&mut pins, active)
        });
        let mut io = SpiPort::new(&mut port, ALT, 128).unwrap();
        let id = io.read(&s, DEVID).await?;
        assert_eq!(sel.state(), State::Idle);
        assert!(!line.read(&Pins::new(p.mmio(), GROUP)).unwrap());
        Ok(id)
    })
    .expect("hung")
}
#[test]
fn identity_removal_usi_and_gpio() {
    let all = Removal::after(u64::MAX);
    let id = identify(&all).unwrap();
    assert_eq!(id, ModelConfig::default().id);
    println!("{} USI and GPIO accesses", all.accesses());
    for k in 0..=all.accesses() {
        let plan = Removal::after(k);
        match identify(&plan) {
            Ok(value) => {
                assert_eq!(value, id, "k={k}");
                assert_eq!(plan.lost_reads(), 0, "k={k}");
            }
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

#[test]
fn failed_release_retains_ownership_after_the_command() {
    let (s, p, line, mut sel) = pair();
    let mut host = Host::new(s.mmio(), config()).unwrap();
    let mut pins = Pins::new(p.mmio(), GROUP);
    let mut gone = Pins::new(Faulty::new(p.mmio(), Removal::after(0)), GROUP);
    s.run_within(ms(500), async {
        host.start(&s).await.unwrap();
        let mut secondary = host.secondary(ALT.cs).unwrap();
        let mut port = sel.port(&mut secondary, |active| {
            if active {
                line.write_checked(&mut pins, true)
            } else {
                line.write_checked(&mut gone, false)
            }
        });
        let mut io = SpiPort::new(&mut port, ALT, 128).unwrap();
        assert_eq!(io.read(&s, DEVID).await, Err(Error::Gone));
        assert_eq!(sel.state(), State::Busy);
        assert!(line.read(&pins).unwrap());
        s.with_device(|m, _| {
            assert_eq!(m.selection(), 1);
            assert_eq!(m.spi.messages.len(), 1);
            assert_eq!(m.spi.messages[0].0, ALT.cs);
        });
        sel.release(&s, |active| line.write_checked(&mut pins, active))
            .await
            .unwrap();
        assert_eq!(sel.state(), State::Idle);
        assert!(!line.read(&pins).unwrap());
        let mut native = SpiPort::new(&mut host, CLIENT, 128).unwrap();
        assert_eq!(
            native.read(&s, DEVID).await.unwrap(),
            ModelConfig::default().id
        );
        host.stop(&s);
    })
    .expect("hung");
}
