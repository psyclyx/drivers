//! Wire the same target to Exynos USI and five pins. Only external
//! levels and their loopback change outside the controller APIs.
mod common;
use common::*;
use exynos_pinctrl::{Controller as Bank, Group, Mode, Pin, regs::DAT};
use exynos_pinctrl_model::PinModel;
use exynos_usi::{Config as HostConfig, Controller as Host, Protocol};
use exynos_usi_model::{ModelConfig as Engine, UsiModel};
use gpio::{Bias, Gpio, Level, Line};
use hw::{
    Kind, Mmio,
    error::BusError,
    time::{ms, us},
};
use probe::{Faulty, Removal, audit};
use qm35::{
    Adapter, Config, Controller, Irq, Layer, Pins, client::Client, diagnostic::Event, image::Image,
    rom::Revision,
};
use qm35_model::{Model, Pin as Signal};
use sim::{DMA_BASE, Sim};
use spi_model::TargetBus;
use uci::{Command, Reply};

fn kind(e: impl BusError) -> Kind {
    e.bus_kind()
}
const GROUP: Group = Group::Peric0;
fn line(bit: u8) -> Line<Pin> {
    Line {
        pin: GROUP.pin(0, bit).unwrap(),
        active_low: bit == 0,
    }
}
fn pins() -> Pins<Pin> {
    Pins {
        reset: Some(line(0)),
        ready: line(1),
        output: line(2),
        exton: Some(line(3)),
        wake: Some(line(4)),
        wake_cs: None,
    }
}
fn target<R>(s: &Sim<UsiModel>, f: impl FnOnce(&mut Model) -> R) -> R {
    s.with_device(|m, _| f(m.spi.target(SPI.cs).unwrap()))
}
struct Bridge<'a, M> {
    bank: Bank<M>,
    gpio: &'a Sim<PinModel>,
    spi: &'a Sim<UsiModel>,
}
const WIRES: [Signal; 5] = [
    Signal::Reset,
    Signal::Ready,
    Signal::Output,
    Signal::Exton,
    Signal::Wake,
];
impl<M: Mmio> Gpio for Bridge<'_, M> {
    type Pin = Pin;
    type Error = Kind;
    fn get(&self, p: Pin) -> Result<bool, Kind> {
        let level = target(self.spi, |radio| radio.get(WIRES[p.bit() as usize]))?;
        self.gpio.with_device(|m, _| m.input(p, level));
        self.bank.get(p).map_err(kind)
    }
    fn set(&mut self, p: Pin, level: bool) -> Result<(), Kind> {
        self.bank.set(p, level).map_err(kind)?;
        let observed = self
            .gpio
            .with_device(|m, _| m.reg(DAT) & (1 << p.bit()) != 0);
        target(self.spi, |radio| {
            radio.set(WIRES[p.bit() as usize], observed)
        })
    }
}
fn run(plan: &Removal, program: bool) -> Result<(), Kind> {
    let protocol = Protocol::Spi {
        cs: SPI.cs,
        feedback: 1,
        setup: us(5),
    };
    let mut usi = UsiModel::new(Engine { protocol });
    usi.spi = TargetBus::default().with(SPI.cs, Model::default());
    let s = Sim::new(usi, DMA_BASE);
    let g = Sim::new(PinModel::new(GROUP), DMA_BASE);
    let r = s
        .run_within(ms(100), async {
            let mut spi = Host::new(
                Faulty::new(s.mmio(), plan),
                HostConfig::zumapro(protocol, 12_000_000),
            )
            .map_err(kind)?;
            spi.start(&s).await.map_err(kind)?;
            let mut bank = Bank::new(Faulty::new(g.mmio(), plan), GROUP);
            for bit in 0..5 {
                bank.configure(line(bit).pin, Mode::Input, Bias::None, 2)
                    .map_err(kind)?;
            }
            let mut bridge = Bridge {
                bank,
                gpio: &g,
                spi: &s,
            };
            let mut l = Adapter::new(&mut spi, &mut bridge);
            let cfg = Config {
                timeouts: fast().timeouts,
                ..Config::new(SPI, pins(), SUPPLIES)
            };
            let mut c = Controller::new(cfg).unwrap();
            c.configure(&mut l.gpio.bank).map_err(kind)?;
            let irq = c.irq_handle();
            irq.arm_edges(&mut l.gpio.bank).map_err(kind)?;
            c.start(&mut l, &s, &mut async |_, _| true)
                .await
                .map_err(kind)?;
            let identity = if program {
                let raw = stitched(4096);
                let image = Image::parse(&raw).unwrap();
                c.program(&mut l, &s, &options(), image)
                    .await
                    .map_err(kind)?
                    .identity
            } else {
                c.identify(&mut l, &s, &options()).await.map_err(kind)?
            };
            assert_eq!(identity.revision, Revision::C2);
            let mut tx = [0; 32];
            let mut rx = [0; 128];
            let mut rsp = [0; 32];
            let mut host = Client::new(&mut tx, &mut rx, &mut rsp).unwrap();
            let msg = Command::DeviceInfo.message(&mut []).unwrap();
            let response = host
                .call(&mut c, &mut l, &s, msg, &mut |_| {})
                .await
                .map_err(kind)?;
            let Reply::Device(info) = response.success().unwrap() else {
                panic!()
            };
            assert_eq!(info.vendor, b"QM35");
            assert!(!l.get(line(2).pin)?);
            assert_eq!(
                irq.arm_output(&mut l.gpio.bank).map_err(kind)?,
                Level::Armed
            );
            c.suspend_on(&l, &s).map_err(kind)?;
            let pattern: [u8; 96] = core::array::from_fn(|i| i as u8);
            target(&s, |radio| radio.deliver(5, &pattern));
            let interrupt = c
                .irq_handle()
                .take_irq(&l, Irq::Output)
                .map_err(kind)?
                .unwrap();
            assert_eq!(
                irq.mask_output(&mut l.gpio.bank).map_err(kind)?,
                Some(interrupt)
            );
            assert_eq!(
                irq.arm_output(&mut l.gpio.bank).map_err(kind)?,
                Level::Pending
            );
            c.on_irq(interrupt);
            assert!(c.resume(&l, &s).map_err(kind)?);
            let block = c.poll(&mut l, &s, &mut rx).await.map_err(kind)?.unwrap();
            let Event::Test(bytes) = block.decode().map_err(kind)? else {
                panic!()
            };
            c.send(&mut l, &s, Layer::Test, bytes).await.map_err(kind)?;
            assert!(!l.get(line(2).pin)?);
            assert_eq!(
                irq.arm_output(&mut l.gpio.bank).map_err(kind)?,
                Level::Armed
            );
            irq.mask(&mut l.gpio.bank).map_err(kind)?;
            c.stop(&mut l, &s, &mut async |_, _| true)
                .await
                .map_err(kind)?;
            target(&s, |radio| {
                assert_eq!(radio.errors, 0);
                assert_eq!(radio.writes.last().unwrap().1, pattern);
            });
            spi.stop(&s);
            Ok(())
        })
        .expect("bounded peripheral and SPI");
    for (trace, map) in [
        (s.records(), exynos_usi::regs::SPI),
        (g.records(), exynos_pinctrl::regs::PINCTRL),
    ] {
        assert_eq!(audit::fences(&trace, map).next(), None);
        assert_eq!(audit::sync(&trace, map).next(), None);
    }
    r
}
#[test]
fn inverted_edges_and_already_pending_output() {
    for present in [false, true] {
        let g = Sim::new(PinModel::new(GROUP), DMA_BASE);
        let mut bank = Bank::new(g.mmio(), GROUP);
        for bit in 0..5 {
            bank.configure(line(bit).pin, Mode::Input, Bias::None, 2)
                .unwrap();
        }
        let low = |bit| Line {
            active_low: true,
            ..line(bit)
        };
        let cfg = Pins {
            ready: low(1),
            output: low(2),
            exton: present.then(|| low(3)),
            wake: None,
            wake_cs: Some(low(4)),
            ..pins()
        };
        let c = Controller::new(Config::new(SPI, cfg, SUPPLIES)).unwrap();
        c.configure(&mut bank).unwrap();
        assert_eq!(g.with_device(|m, _| m.reg(DAT)) & 0x11, 0x10);
        let irq = c.irq_handle();
        irq.arm_edges(&mut bank).unwrap();
        let p = line(1).pin;
        let ext = line(3).pin;
        g.with_device(|m, _| {
            m.input(p, true);
            m.input(ext, true);
        });
        let independent = bank.irq_handle();
        assert!(!independent.take_irq(p).unwrap());
        assert_eq!(independent.take_irq(ext).unwrap(), present);
        if present {
            assert_eq!(irq.take_irq(&bank, Irq::Sleep), Ok(Some(Irq::Sleep)));
        } else {
            assert_eq!(
                irq.take_irq(&bank, Irq::Sleep),
                Err(qm35::Invalid::Wiring.into())
            );
        }
        g.with_device(|m, _| m.input(p, false));
        assert!(independent.take_irq(p).unwrap());
        assert_eq!(irq.take_irq(&bank, Irq::Ready), Ok(Some(Irq::Ready)));
        assert_eq!(irq.arm_output(&mut bank), Ok(Level::Pending));
        assert_eq!(irq.mask_output(&mut bank), Ok(Some(Irq::Output)));
        g.with_device(|m, _| m.input(line(2).pin, true));
        assert_eq!(irq.mask_output(&mut bank), Ok(None));
        assert_eq!(irq.arm_output(&mut bank), Ok(Level::Armed));
        irq.mask(&mut bank).unwrap();
        g.with_device(|m, _| m.vanish());
        assert_eq!(irq.arm_edges(&mut bank), Err(qm35::Error::Gone));
        assert_eq!(irq.mask(&mut bank), Err(qm35::Error::Gone));
    }
}

#[test]
fn exynos_spi_and_gpio() {
    run(&Removal::after(u64::MAX), true).unwrap();
}
#[test]
fn surprise_removal_at_every_access() {
    let clean = Removal::after(u64::MAX);
    run(&clean, false).unwrap();
    let n = clean.accesses();
    println!("USI and GPIO {n} accesses");
    assert!(n > 400);
    for i in 0..=n {
        let plan = Removal::after(i);
        let result = run(&plan, false);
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
