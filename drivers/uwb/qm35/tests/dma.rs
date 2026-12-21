//! Synthetic radio on the Exynos SPI FIFO, real PL330 instruction
//! stream and three pin controllers. The bridge only connects wires.
mod common;
use common::{SPI, fast, options, two_stage};
use exynos_pinctrl::{Controller as Bank, Group, Mode, Pin, regs::PINCTRL};
use exynos_pinctrl_model::PinModel;
use exynos_usi::{Config as Host, Protocol};
use exynos_usi_model::link::fixture::{self, World};
use gpio::{
    Bias, Gpio, Line,
    output::{Pair, Pin as BankPin},
};
use hw::{
    Kind,
    error::BusError,
    time::{ms, us},
};
use probe::audit;
use qm35::{Adapter, Config, Controller, Irq, Layer, Pins, client::Client, image::Image};
use qm35_model::{Model, Pin as Signal, boot::Fault};
use sim::{DMA_BASE, Sim};
use uci::{Command, Reply};

type Selector = BankPin<Pin, BankPin<Pin, Pin>>;
struct Wire {
    line: Selector,
    signal: Signal,
}
struct Board<'a, P> {
    pins: P,
    host: &'a World,
    wires: [Wire; 5],
    ports: [&'a Sim<PinModel>; 3],
}
fn radio<R>(host: &World, f: impl FnOnce(&mut Model) -> R) -> R {
    host.with_device(|m, _| f(m.port.spi.target::<Model>(SPI.cs).unwrap()))
}
impl<P> Board<'_, P> {
    fn signal(&self, line: Selector) -> Result<Signal, Kind> {
        self.wires
            .iter()
            .find(|w| w.line == line)
            .map(|w| w.signal)
            .ok_or(Kind::Invalid)
    }
    fn input(&self, line: Selector) -> Result<(), Kind> {
        let (idx, pin) = match line {
            BankPin::First(p) => (0, p),
            BankPin::Second(BankPin::First(p)) => (1, p),
            BankPin::Second(BankPin::Second(p)) => (2, p),
        };
        let signal = self.signal(line)?;
        let level = radio(self.host, |r| r.get(signal))?;
        self.ports[idx].with_device(|m, _| m.input(pin, level));
        Ok(())
    }
}
impl<P: Gpio<Pin = Selector, Error = Kind>> Gpio for Board<'_, P> {
    type Pin = Selector;
    type Error = Kind;
    fn get(&self, p: Selector) -> Result<bool, Kind> {
        self.input(p)?;
        self.pins.get(p)
    }
    fn set(&mut self, p: Selector, level: bool) -> Result<(), Kind> {
        let signal = self.signal(p)?;
        self.pins.set(p, level)?;
        radio(self.host, |r| r.set(signal, level))
    }
}
fn pin(group: Group, n: u8) -> Pin {
    group.pin(0, n).unwrap()
}
fn route(pin: Pin) -> Selector {
    match pin.group() {
        Group::Peric0 => BankPin::First(pin),
        Group::Alive => BankPin::Second(BankPin::First(pin)),
        Group::FarAlive => BankPin::Second(BankPin::Second(pin)),
        _ => unreachable!(),
    }
}
fn level(pin: Pin) -> Line<Selector> {
    Line {
        pin: route(pin),
        active_low: false,
    }
}
fn check_lines(g: &Sim<PinModel>) {
    let trace = g.records();
    assert_eq!(audit::fences(&trace, PINCTRL).count(), 0);
    assert_eq!(audit::sync(&trace, PINCTRL).count(), 0);
}
fn install<L: qm35::Link<Pin = Selector> + spi::Select>(
    h: &World,
    c: &mut Controller<Selector>,
    l: &mut L,
) {
    // Includes PIO headers followed by DMA certificate and image chunks,
    // one explicit chunk retransmission and reduced-rate status recovery.
    let bytes = two_stage(4096, 7056);
    let image = Image::parse(&bytes).unwrap();
    let report = h
        .run_within(ms(500), c.program(l, h, &options(), image))
        .unwrap()
        .unwrap();
    assert_eq!(report.updater.unwrap().code, 0);
    radio(h, |r| {
        assert_eq!(r.boot.received, [840, 840, 868, 4096]);
        assert_eq!(r.boot.chunks, [144, 80, 2548, 3072, 3072, 912]);
        assert_eq!(r.boot.errors, 0);
    });
    h.with_device(|m, _| {
        assert!(m.packets.len() >= 12);
        assert!(m.packets.iter().all(|p| p.width == 1 && p.tx));
    });
}
fn traffic<L: qm35::Link<Pin = Selector>>(h: &World, c: &mut Controller<Selector>, l: &mut L) {
    let mut dst = [0; 1024];
    let mut tx = [0; 32];
    let mut reply = [0; 64];
    let mut host = Client::new(&mut tx, &mut dst, &mut reply).unwrap();
    let info = Command::DeviceInfo.message(&mut []).unwrap();
    assert!(matches!(
        h.run(host.call(c, l, h, info, &mut |_| {}))
            .unwrap()
            .success(),
        Ok(Reply::Device(_))
    ));
    c.suspend_on(l, h).unwrap();
    let data: [u8; 775] = core::array::from_fn(|i| i.wrapping_mul(37) as u8);
    radio(h, |r| r.deliver(5, &data));
    assert!(c.resume(l, h).unwrap());
    let block = h.run(c.poll(l, h, &mut dst)).unwrap().unwrap();
    assert_eq!(block.bytes, data);
    h.run(c.send(l, h, Layer::Test, block.bytes)).unwrap();
    radio(h, |r| {
        assert_eq!(r.errors, 0);
        assert_eq!(r.writes.last().unwrap().1, data);
    });
    h.with_device(|m, _| {
        assert!(m.packets.iter().any(|p| p.rx && !p.tx));
        assert!(m.packets.iter().any(|p| p.tx && !p.rx));
        assert!(!m.port.spi.target::<Model>(SPI.cs).unwrap().selected());
    });
}
#[test]
fn firmware_and_runtime() {
    let cfg = Host::zumapro(
        Protocol::Spi {
            cs: SPI.cs,
            feedback: 1,
            setup: us(5),
        },
        4_000_000,
    );
    let mut target = Model::default();
    target.boot.config.updater = true;
    target.boot.inject(Fault::Chunk(1));
    target.boot.inject(Fault::Magic(1));
    let host = fixture::world(cfg, spi_model::TargetBus::default().with(SPI.cs, target));
    let (mut spi, tokens) = fixture::start(&host, cfg, 512);
    let peric = Sim::new(PinModel::new(Group::Peric0), DMA_BASE);
    let alive = Sim::new(PinModel::new(Group::Alive), DMA_BASE);
    let far = Sim::new(PinModel::new(Group::FarAlive), DMA_BASE);
    let mut outputs = Bank::new(peric.mmio(), Group::Peric0);
    let mut input = Bank::new(alive.mmio(), Group::Alive);
    let mut sleep = Bank::new(far.mmio(), Group::FarAlive);
    let reset = pin(Group::Peric0, 4);
    let wake = pin(Group::Peric0, 2);
    let ready = pin(Group::Alive, 0);
    let out = pin(Group::Alive, 1);
    let exton = pin(Group::FarAlive, 3);
    for p in [reset, wake] {
        outputs
            .configure(p, Mode::Output(false), Bias::None, 2)
            .unwrap();
    }
    for p in [ready, out] {
        input.configure(p, Mode::Input, Bias::None, 2).unwrap();
    }
    sleep.configure(exton, Mode::Input, Bias::None, 2).unwrap();
    let irq = input.irq_handle();
    let pins = Pins {
        reset: Some(Line {
            pin: route(reset),
            active_low: true,
        }),
        wake: Some(level(wake)),
        ready: level(ready),
        output: level(out),
        exton: Some(level(exton)),
        wake_cs: None,
    };
    let mut c = Controller::new(Config {
        timeouts: fast().timeouts,
        ..Config::new(SPI, pins, qm35::Rails::NONE)
    })
    .unwrap();
    let wires = [
        (reset, Signal::Reset),
        (wake, Signal::Wake),
        (ready, Signal::Ready),
        (out, Signal::Output),
        (exton, Signal::Exton),
    ]
    .map(|(p, signal)| Wire {
        line: route(p),
        signal,
    });
    let mut inbound = Pair(&mut input, &mut sleep);
    let mut board = Board {
        pins: Pair(&mut outputs, &mut inbound),
        host: &host,
        wires,
        ports: [&peric, &alive, &far],
    };
    c.configure(&mut board.pins).unwrap();
    let handle = c.irq_handle();
    handle.arm_edges(&mut board.pins).unwrap();
    let mut link = Adapter::new(&mut spi, &mut board);
    host.run(c.start(&mut link, &host, &mut async |_, _| true))
        .unwrap();
    link.gpio.input(route(ready)).unwrap();
    let edge = c
        .irq_handle()
        .sample(Irq::Ready, |p| {
            assert_eq!(p, route(ready));
            irq.level(ready).map_err(|e| e.bus_kind())
        })
        .unwrap()
        .unwrap();
    assert!(irq.take_irq(ready).unwrap());
    c.on_irq(edge);
    install(&host, &mut c, &mut link);
    link.gpio.input(route(out)).unwrap();
    assert_eq!(
        handle.arm_output(&mut link.gpio.pins),
        Ok(gpio::Level::Armed)
    );
    traffic(&host, &mut c, &mut link);
    handle.mask(&mut link.gpio.pins).unwrap();
    host.run(c.stop(&mut link, &host, &mut async |_, _| true))
        .unwrap();
    for port in [&peric, &alive, &far] {
        check_lines(port);
    }
    fixture::finish(&host, spi, tokens);
}
