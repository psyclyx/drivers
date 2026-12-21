//! ST54L, external CS and parked MOSI on a single GPIO bank. The
//! simulated card checks both pins while the USI clocks every byte.
use exynos_pinctrl::{
    Controller as Bank, Group, Mode, Pin,
    regs::{CON, DAT, PINCTRL},
};
use exynos_pinctrl_model::PinModel;
use exynos_usi::{Config as Host, Protocol, regs::SPI};
use exynos_usi_model::{ModelConfig, UsiModel, link::fixture};
use gpio::{
    Bias, Line,
    output::{Pair, Pin as Route},
};
use hw::{
    Kind, Mmio,
    error::BusError,
    time::{ms, us},
};
use iso7816::t1::MAX_BLOCK;
use nfc::{Domains, Endpoint, Package};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use spi::external::{Config as Timing, Select, State as Selection};
use spi_model::{Loopback, Target, TargetBus};
use st54spi::{
    Config, Controller, Error, GpioPins, Invalid, Power, Release, State,
    t1::{Card, Config as Gto},
};
use st54spi_model::{CLIENT, t1::Peer};
use std::rc::Rc;

const PORT: Group = Group::Peric0;
const RESET: Group = Group::Alive;
const ENABLE: Group = Group::FarAlive;
const TIMING: Timing = Timing {
    cs: CLIENT.cs,
    setup: us(8),
    hold: us(2),
};
const PHYSICAL: Config = Config::new(CLIENT, Power::St54LEnable);
fn adapter() -> Host {
    Host::zumapro(
        Protocol::Spi {
            cs: CLIENT.cs,
            feedback: 1,
            setup: us(0),
        },
        CLIENT.max_hz * 4,
    )
}
fn pin(group: Group, n: u8) -> Pin {
    group.pin(0, n).unwrap()
}
fn line<P>(pin: P, active_low: bool) -> Line<P> {
    Line { pin, active_low }
}
fn kind(e: impl BusError) -> Kind {
    e.bus_kind()
}
fn mosi<M: Mmio>(bank: &mut Bank<M>, on: bool) -> exynos_pinctrl::Result<()> {
    let (mode, bias) = if on {
        (Mode::Function(2), Bias::None)
    } else {
        (Mode::Output(false), Bias::Down)
    };
    bank.configure(pin(PORT, 0), mode, bias, 2)
}
fn configure<M: Mmio>(bank: &mut Bank<M>) -> exynos_pinctrl::Result<()> {
    bank.configure(pin(PORT, 1), Mode::Output(true), Bias::None, 2)?;
    mosi(bank, false)
}
struct Observed {
    port: Rc<Sim<PinModel>>,
    peer: Peer,
    writes: usize,
    reads: usize,
}
impl Target for Observed {
    fn select(&mut self) {
        self.port.with_device(|m, _| {
            assert_eq!(m.reg(DAT) & 2, 0);
            assert_eq!(m.reg(CON) >> 4 & 15, 1);
        });
        self.peer.select();
    }
    fn exchange(&mut self, tx: u8) -> u8 {
        let driven = self.port.with_device(|m, _| {
            assert_eq!(m.reg(DAT) & 2, 0);
            match m.reg(CON) & 15 {
                2 => true,
                1 => {
                    assert_eq!(m.reg(DAT) & 1, 0);
                    false
                }
                _ => panic!("unstable MOSI"),
            }
        });
        if driven {
            self.writes += 1;
        } else {
            assert_eq!(tx, 0);
            self.reads += 1;
        }
        self.peer.exchange(tx)
    }
    fn deselect(&mut self) {
        self.peer.deselect();
    }
}
fn route<M: Mmio, C>(g: &mut Pair<'_, Bank<M>, C>, on: bool) -> Result<(), Kind> {
    mosi(g.0, on).map_err(kind)
}
#[test]
fn three_banks_shared_power_and_dma() {
    let port = Rc::new(Sim::new(PinModel::new(PORT), DMA_BASE));
    let enable = Sim::new(PinModel::new(ENABLE), DMA_BASE);
    let reset = Sim::new(PinModel::new(RESET), DMA_BASE);
    let mut io = Bank::new(port.mmio(), PORT);
    let mut rst = Bank::new(reset.mmio(), RESET);
    let mut en = Bank::new(enable.mmio(), ENABLE);
    let r = pin(RESET, 0);
    let e = pin(ENABLE, 0);
    let s = pin(PORT, 1);
    let mut selector = Select::new(TIMING);
    configure(&mut io).unwrap();
    rst.configure(r, Mode::Input, Bias::None, 2).unwrap();
    en.configure(e, Mode::Input, Bias::None, 2).unwrap();
    let mut controls = Pair(&mut rst, &mut en);
    let mut pins = GpioPins {
        gpio: Pair(&mut io, &mut controls),
        reset: Some(line(Route::Second(Route::First(r)), false)),
        enable: Some(line(Route::Second(Route::Second(e)), false)),
        select: route,
    };
    let mut package = Package::new(Domains::Separate);
    package.claim(Endpoint::Controller).unwrap();
    package.claim(Endpoint::Element).unwrap();
    pins.prepare(PHYSICAL.power).unwrap();
    let mut gpio = pins
        .selected(&mut selector, line(Route::First(s), true))
        .unwrap();
    let cfg = Gto::GTO;
    let mut peer = Peer::new(cfg.address, cfg.checksum, 160);
    let mut response = [0x67; 282];
    response[280..].copy_from_slice(&[0x90, 0]);
    peer.reply(&response);
    let target = Observed {
        port: Rc::clone(&port),
        peer,
        writes: 0,
        reads: 0,
    };
    let h = fixture::world(adapter(), TargetBus::default().with(CLIENT.cs, target));
    let (mut bus, tokens) = fixture::start(&h, adapter(), 256);
    let mut card = Card::new(PHYSICAL, cfg).unwrap();
    let mut scratch = [0; MAX_BLOCK];
    let mut link = card.shared(&mut bus, &mut gpio, &mut scratch, &mut package);
    let mut cmd = [0x51; 245];
    cmd[..5].copy_from_slice(&[0x80, 0x4c, 0, 1, 240]);
    let mut reply = [0; 300];
    h.run(link.start(&h)).unwrap();
    assert!(
        h.run_within(us(3), link.exchange(&h, &cmd, &mut reply))
            .is_none()
    );
    assert_eq!(h.run(link.recover(&h)), Err(Invalid::State.into()));
    h.run(bus.stop(&h)).unwrap();
    h.run(gpio.release(&h)).unwrap();
    h.run(bus.start(&h)).unwrap();
    let mut link = card.shared(&mut bus, &mut gpio, &mut scratch, &mut package);
    h.run_within(ms(150), async {
        link.recover(&h).await.unwrap();
        let result = link.exchange(&h, &cmd, &mut reply).await.unwrap();
        assert!(result.status.success());
        assert_eq!(result.data, &response[..280]);
        assert!(link.stop(&h).unwrap());
    })
    .unwrap();
    assert_eq!(selector.state(), Selection::Idle);
    assert!(package.claimed(Endpoint::Controller));
    assert!(!package.claimed(Endpoint::Element));
    h.with_device(|m, _| {
        assert!(m.packets.iter().any(|p| p.rx && !p.tx));
        assert!(m.packets.iter().any(|p| p.tx && !p.rx));
        let target = m.port.spi.target::<Observed>(CLIENT.cs).unwrap();
        assert_eq!(target.peer.invalid, 0);
        assert_eq!(target.peer.commands, [cmd]);
        assert!(target.writes > cmd.len());
        assert!(target.reads > response.len());
    });
    fixture::finish(&h, bus, tokens);
    port.with_device(|m, _| {
        assert_eq!(m.reg(DAT) & 3, 2);
        assert_eq!(m.reg(CON) & 0xff, 0x11);
    });
    for bank in [&*port, &enable, &reset] {
        assert_eq!(audit::fences(&bank.records(), PINCTRL).count(), 0);
        assert_eq!(audit::sync(&bank.records(), PINCTRL).count(), 0);
    }
}

fn run(plan: &Removal) -> Result<(), Kind> {
    let gpio = Sim::new(PinModel::new(PORT), DMA_BASE);
    let mut target = UsiModel::new(ModelConfig {
        protocol: adapter().protocol,
    });
    target.spi = TargetBus::default().with(CLIENT.cs, Loopback);
    let h = Sim::new(target, DMA_BASE);
    let mut bank = Bank::new(Faulty::new(gpio.mmio(), plan), PORT);
    configure(&mut bank).map_err(kind)?;
    let reset = line(pin(PORT, 2), false);
    let enable = line(pin(PORT, 3), false);
    let cs = line(pin(PORT, 1), true);
    let mut pins = GpioPins {
        gpio: bank,
        reset: Some(reset),
        enable: Some(enable),
        select: mosi,
    };
    pins.prepare(PHYSICAL.power).map_err(kind)?;
    let mut selector = Select::new(TIMING);
    let mut c = Controller::new(PHYSICAL).unwrap();
    let mut bus = exynos_usi::Controller::new(Faulty::new(h.mmio(), plan), adapter()).unwrap();
    h.run_within(ms(100), async {
        bus.start(&h).await.map_err(kind)?;
        c.start(&mut pins, &h).await.map_err(kind)?;
        let mut line = pins.selected(&mut selector, cs).unwrap();
        c.write(&mut bus, &mut line, &h, &[5, 4])
            .await
            .map_err(kind)?;
        c.read(&mut bus, &mut line, &h, &mut [0; 3])
            .await
            .map_err(kind)?;
        assert_eq!(selector.state(), Selection::Idle);
        c.stop(&mut pins, &h, Release::Idle).map_err(kind)?;
        assert!(!cs.read(&pins.gpio).map_err(kind)?);
        bus.stop(&h);
        Ok::<(), Kind>(())
    })
    .unwrap()?;
    for (records, map) in [(h.records(), SPI), (gpio.records(), PINCTRL)] {
        assert_eq!(audit::fences(&records, map).count(), 0);
        assert_eq!(audit::sync(&records, map).count(), 0);
    }
    Ok(())
}
#[test]
fn shared_bank_removal() {
    let clean = Removal::after(u64::MAX);
    run(&clean).unwrap();
    println!("Shared SPI and GPIO {} accesses", clean.accesses());
    for i in 0..=clean.accesses() {
        let one = Removal::after(i);
        let result = run(&one);
        if one.lost_reads() == 0 {
            result.unwrap();
        } else {
            assert_eq!(result, Err(Kind::Gone), "i={i}");
        }
    }
}

#[test]
fn cancelled_gpio_selection_and_aliases() {
    let gpio = Sim::new(PinModel::new(PORT), DMA_BASE);
    let mut bank = Bank::new(gpio.mmio(), PORT);
    configure(&mut bank).unwrap();
    let mut selector = Select::new(TIMING);
    let reset = line(pin(PORT, 2), false);
    let enable = line(pin(PORT, 3), false);
    let cs = line(pin(PORT, 1), true);
    let mut pins = GpioPins {
        gpio: bank,
        reset: Some(reset),
        enable: None,
        select: mosi,
    };
    let n = gpio.trace().len();
    assert_eq!(pins.prepare(PHYSICAL.power), Err(Invalid::Pins.into()));
    pins.enable = Some(reset);
    assert_eq!(pins.prepare(PHYSICAL.power), Err(Invalid::Pins.into()));
    pins.enable = Some(enable);
    assert!(matches!(
        pins.selected(&mut selector, enable),
        Err(Error::Invalid(Invalid::Pins))
    ));
    assert_eq!(gpio.trace().len(), n);
    pins.prepare(PHYSICAL.power).unwrap();
    let h = Sim::new(
        UsiModel::new(ModelConfig {
            protocol: adapter().protocol,
        }),
        DMA_BASE,
    );
    let mut bus = exynos_usi::Controller::new(h.mmio(), adapter()).unwrap();
    h.run(bus.start(&h)).unwrap();
    let mut c = Controller::new(PHYSICAL).unwrap();
    h.run(c.start(&mut pins, &h)).unwrap();
    let mut line = pins.selected(&mut selector, cs).unwrap();
    assert_eq!(
        h.run_within(us(2), c.write(&mut bus, &mut line, &h, &[7])),
        None
    );
    assert_eq!(c.state(), State::Transferring);
    gpio.with_device(|m, _| {
        assert_eq!(m.reg(DAT) & 2, 0);
        assert_eq!(m.reg(CON) & 15, 2);
    });
    bus.stop(&h);
    assert_eq!(h.run_within(us(1), line.release(&h)), None);
    h.run(line.release(&h)).unwrap();
    assert_eq!(selector.state(), Selection::Idle);
    h.run(c.recover(&mut pins, &h)).unwrap();
    assert!(!cs.read(&pins.gpio).unwrap());
    gpio.with_device(|m, _| assert_eq!(m.reg(CON) & 15, 1));
    c.stop(&mut pins, &h, Release::Idle).unwrap();
}

#[test]
fn selected_send() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    let mut pins = GpioPins {
        gpio: Bank::new(ZeroMmio, PORT),
        reset: Some(line(pin(PORT, 2), false)),
        enable: Some(line(pin(PORT, 3), false)),
        select: mosi,
    };
    let mut selector = Select::new(TIMING);
    let mut gpio = pins
        .selected(&mut selector, line(pin(PORT, 1), true))
        .unwrap();
    let mut c = Card::new(PHYSICAL, Gto::GTO).unwrap();
    let mut spi = exynos_usi::Controller::new(ZeroMmio, adapter()).unwrap();
    let mut scratch = [0; MAX_BLOCK];
    {
        let mut link = c.link(&mut spi, &mut gpio, &mut scratch);
        let mut reply = [0; 2];
        let f = link.exchange(&NopHal, &[0x80, 0, 0, 1], &mut reply);
        assert_send(&f);
        println!("selected_exchange {}", size_of_val(&f));
    }
    let f = gpio.release(&NopHal);
    assert_send(&f);
    println!("selected_release {}", size_of_val(&f));
}
