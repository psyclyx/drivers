//! Level interrupt and native 32-bit transfers over real Exynos controllers.
mod common;
use common::*;
use exynos_gnss::{BLOCK, Config, Controller, Pins, Pump, Queue};
use exynos_gnss_model::{Model, Pin as Signal};
use exynos_pinctrl::{Controller as Bank, Group, Mode, Pin, regs::DAT};
use exynos_pinctrl_model::PinModel;
use exynos_usi::{Config as HostConfig, Controller as Host, Protocol};
use exynos_usi_model::{ModelConfig as Engine, UsiModel};
use gpio::{
    Bias, Gpio, Line,
    output::{Pair, Pin as BankPin},
};
use hw::{
    Kind,
    error::BusError,
    time::{ms, us},
};
use ipc::Packet;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use spi_model::TargetBus;

fn kind(e: impl BusError) -> Kind {
    e.bus_kind()
}
const DRIVE: Group = Group::Peric0;
const INPUT: Group = Group::Alive;
type Selection = BankPin<Pin, Pin>;
fn drive() -> Pin {
    DRIVE.pin(0, 1).unwrap()
}
fn ready() -> Pin {
    INPUT.pin(0, 1).unwrap()
}
struct Bridge<'a, G> {
    banks: G,
    outputs: &'a Sim<PinModel>,
    inputs: &'a Sim<PinModel>,
    device: Model,
}
impl<G> Bridge<'_, G> {
    fn refresh(&self) -> Result<(), Kind> {
        let high = self.device.get(Signal::Ready)?;
        self.inputs.with_device(|m, _| m.input(ready(), high));
        Ok(())
    }
}
impl<G: Gpio<Pin = Selection, Error = Kind>> Gpio for Bridge<'_, G> {
    type Pin = Selection;
    type Error = Kind;
    fn get(&self, p: Selection) -> Result<bool, Kind> {
        assert_eq!(p, BankPin::Second(ready()));
        self.refresh()?;
        self.banks.get(p)
    }
    fn set(&mut self, p: Selection, level: bool) -> Result<(), Kind> {
        assert_eq!(p, BankPin::First(drive()));
        self.banks.set(p, level)?;
        let observed = self
            .outputs
            .with_device(|m, _| m.reg(DAT) & (1 << drive().bit()) != 0);
        self.device.set(Signal::Host, observed)
    }
}
fn run(plan: &Removal) -> Result<(), Kind> {
    let protocol = Protocol::Spi {
        cs: SPI.cs,
        feedback: 1,
        setup: us(5),
    };
    let radio = Model::default();
    let mut usi = UsiModel::new(Engine { protocol });
    usi.spi = TargetBus::default().with(SPI.cs, radio.clone());
    let h = Sim::new(usi, DMA_BASE);
    let outputs = Sim::new(PinModel::new(DRIVE), DMA_BASE);
    let inputs = Sim::new(PinModel::new(INPUT), DMA_BASE);
    let result = h
        .run_within(ms(20), async {
            let mut bus = Host::new(
                Faulty::new(h.mmio(), plan),
                HostConfig::zumapro(protocol, 8_000_000),
            )
            .map_err(kind)?;
            bus.start(&h).await.map_err(kind)?;
            let mut output = Bank::new(Faulty::new(outputs.mmio(), plan), DRIVE);
            output
                .configure(drive(), Mode::Output(false), Bias::None, 2)
                .map_err(kind)?;
            let source = Faulty::new(inputs.mmio(), plan);
            let mut input = Bank::new(&source, INPUT);
            input
                .configure(ready(), Mode::Input, Bias::None, 2)
                .map_err(kind)?;
            let irq = input.irq_handle();
            let mut bridge = Bridge {
                banks: Pair(&mut output, &mut input),
                outputs: &outputs,
                inputs: &inputs,
                device: radio.clone(),
            };
            let mut cfg = Config::new(
                SPI,
                Pins {
                    host: Line {
                        pin: BankPin::First(drive()),
                        active_low: false,
                    },
                    ready: Line {
                        pin: BankPin::Second(ready()),
                        active_low: false,
                    },
                },
            );
            cfg.timeouts = fast(&radio).timeouts;
            let mut controller = Controller::new(cfg).unwrap();
            controller.configure(&mut bridge.banks).map_err(kind)?;
            controller.start(&mut bridge, &h).map_err(kind)?;
            let mut rx = [0; BLOCK];
            radio.reply(&[0xff, 0xff, 0xff, 0xff, 0xaa, 0xbb, 0xcc, 0xdd]);
            let level = controller.irq_handle();
            assert_eq!(level.arm(&mut bridge.banks).map_err(kind)?, None);
            let capture = || {
                level
                    .sample(|pin| {
                        assert_eq!(pin, BankPin::Second(ready()));
                        irq.level(ready()).map_err(kind)
                    })
                    .map_err(kind)
            };
            let mut tx = [0; BLOCK];
            let mut arena = [0; BLOCK];
            let mut lengths = [0; 1];
            let mut queue = Queue::new(&mut tx, &mut arena, &mut lengths).unwrap();
            assert!(queue.try_send(&[3, 4, 5, 6, 7]).unwrap());
            let mut request = queue
                .request(&mut controller, &mut bridge, &h)
                .map_err(kind)?;
            bridge.refresh()?;
            let event = capture()?.unwrap();
            assert!(irq.take_irq(ready()).map_err(kind)?);
            assert_eq!(level.mask(&mut bridge.banks).map_err(kind)?, Some(event));
            request.on_irq(event.at(h.now()));
            assert_eq!(
                request
                    .finish(&mut bus, &mut bridge, &h)
                    .await
                    .map_err(kind)?,
                Pump::Exchange {
                    sent: 5,
                    received: 8
                }
            );
            bridge.refresh()?;
            assert_eq!(capture()?, None);
            assert_eq!(queue.try_recv(&mut rx).unwrap(), Some(8));
            assert_eq!(rx[..8], [255, 255, 255, 255, 0xaa, 0xbb, 0xcc, 0xdd]);
            assert_eq!(level.arm(&mut bridge.banks).map_err(kind)?, None);
            controller.suspend(&bridge, &h).map_err(kind)?;
            let expected: [u8; BLOCK] = core::array::from_fn(|i| i as u8 + 3);
            radio.deliver(&expected);
            bridge.refresh()?;
            let interrupt = capture()?.unwrap();
            assert_eq!(
                level.mask(&mut bridge.banks).map_err(kind)?,
                Some(interrupt)
            );
            // If the source survived acknowledgement, rearming returns
            // work with delivery still masked.
            assert_eq!(level.arm(&mut bridge.banks).map_err(kind)?, Some(interrupt));
            controller.on_irq(interrupt.at(h.now()));
            assert!(controller.resume(&bridge, &h).map_err(kind)?);
            let got = controller
                .receive(&mut bus, &mut bridge, &h, &mut rx)
                .await
                .map_err(kind)?;
            assert_eq!(got, BLOCK);
            assert_eq!(rx, expected);
            controller.stop(&mut bridge, &h).map_err(kind)?;
            assert_eq!(radio.pulses(), 1);
            assert_eq!(radio.errors(), 0);
            assert!(!radio.host());
            h.with_device(|m, _| {
                assert_eq!(
                    m.spi.messages,
                    [
                        (SPI.cs, vec![3, 4, 5, 6, 7, 0, 0, 0]),
                        (SPI.cs, vec![0; BLOCK])
                    ]
                );
            });
            bus.stop(&h);
            Ok(())
        })
        .expect("bounded SPI and handshake");
    for (trace, map) in [
        (h.records(), exynos_usi::regs::SPI),
        (inputs.records(), exynos_pinctrl::regs::PINCTRL),
        (outputs.records(), exynos_pinctrl::regs::PINCTRL),
    ] {
        assert_eq!(audit::fences(&trace, map).next(), None);
        assert_eq!(audit::sync(&trace, map).next(), None);
    }
    result
}
#[test]
fn native_spi_and_pins() {
    run(&Removal::after(u64::MAX)).unwrap();
}
#[test]
fn surprise_removal_at_every_access() {
    let clean = Removal::after(u64::MAX);
    run(&clean).unwrap();
    let n = clean.accesses();
    println!("USI and GPIO {n} accesses");
    assert!(n > 100);
    for i in 0..=n {
        let plan = Removal::after(i);
        let result = run(&plan);
        assert_eq!(
            result,
            if plan.lost_reads() == 0 {
                Ok(())
            } else {
                Err(Kind::Gone)
            },
            "i={i}"
        );
    }
}
