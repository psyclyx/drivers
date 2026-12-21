//! Wake and sleep a real touch-controller driver through simulated
//! touch hardware, AoC queue and mailbox. The panel, SPI, regulator
//! vote, IRQ and pin configuration all pass through their real drivers.
use core::num::NonZeroU16;
use exynos_pinctrl::{Controller as Pins, Group, Mode as Pad};
use exynos_pinctrl_model::PinModel;
use exynos_usi::Controller as Adapter;
use exynos_usi_model::{ModelConfig, SPI_CONFIG, UsiModel};
use google_aoc::{Config, Controller, Image, Kind, Timeouts, regs::REQUEST};
use google_aoc_model::{Layout, Manager, Model, duplex, image, mailbox};
use google_tbn::{Config as Policy, Controller as Negotiator, Gesture, Owner, SERVICE};
use google_tbn::{
    lptw::{Area, Timing, Watcher},
    panel::Handoff,
};
use google_tbn_model::Model as Firmware;
use gpio::{Bias, Line, Trigger};
use hw::{Bound, time::ms};
use hw::{error::BusError, time::us};
use ipc::Packet;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use spi_model::TargetBus;
use syna_tcm::power::{Panel as Driver, Policy as Settings};
use syna_tcm::{Controller as Touch, Protocol};
use syna_tcm_model::{CLIENT, Panel};
use touch::power::Mode;
use touch_power::{Config as SupplyConfig, Controller as Power, Rail, Reset, Source};
use touch_power_model::{Supply, Votes};
const IPC: usize = 256;

struct Echo<'a, P> {
    s: &'a Sim<Model>,
    port: P,
    service: &'a google_aoc_model::Service,
    firmware: &'a mut Firmware,
}
impl<P: Packet> Packet for Echo<'_, P> {
    type Error = P::Error;
    fn generation(&self) -> Option<u64> {
        self.port.generation()
    }
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, P::Error> {
        if !self.port.try_send(bytes)? {
            return Ok(false);
        }
        self.s.with_bus(|bus| {
            let mem = &mut bus.region_mut(DMA_BASE)[IPC..];
            let raw = self.service.down.recv(mem).unwrap();
            assert_eq!(raw, bytes);
            assert!(self.firmware.try_send(&raw).unwrap());
            let mut buf = [0; 64];
            while let Some(n) = self.firmware.try_recv(&mut buf).unwrap() {
                assert!(self.service.up.send(mem, &buf[..n]));
            }
        });
        Ok(true)
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>, P::Error> {
        self.port.try_recv(bytes)
    }
}
fn map(e: impl BusError) -> hw::Kind {
    e.bus_kind()
}

async fn exercise<P: Packet>(
    s: &Sim<Model>,
    plan: &Removal,
    c: &mut Negotiator,
    link: &mut Echo<'_, P>,
) -> Result<(), hw::Kind> {
    let user = c.register().map_err(map)?;
    c.handoff(s, Owner::Hub).map_err(map)?;
    let mut handoff = Handoff::new(user, NonZeroU16::new(5).unwrap());
    let group = Group::Alive;
    let irq = group.pin(0, 1).unwrap();
    let rst = group.pin(0, 2).unwrap();
    let bank = Sim::new(PinModel::new(group), DMA_BASE);
    let m = Faulty::new(bank.mmio(), plan);
    let mut pins = Pins::new(&m, group);
    let level = pins.irq_handle();
    bank.with_device(|b, _| b.input(irq, true));
    let mut power = Power::new(SupplyConfig {
        irq: Line {
            pin: irq,
            active_low: true,
        },
        trigger: Trigger::Low,
        reset: Some(Reset {
            line: Line {
                pin: rst,
                active_low: true,
            },
            hold: us(3),
            settle: us(10),
        }),
        rails: [Rail {
            source: Source::Vote(3),
            on: us(2),
            off: us(1),
        }],
    })
    .map_err(map)?;
    let attention = power.irq_handle();
    let mut regulators = [Supply(0)];
    let mut supply = Votes::default();
    let mut platform = power
        .port(
            &mut pins,
            &mut regulators,
            &mut supply,
            |pins, mode| {
                if mode == Mode::Active {
                    pins.configure(irq, Pad::Input, Bias::Up, 1).map_err(map)?;
                    pins.configure(rst, Pad::Output(true), Bias::None, 1)
                        .map_err(map)?;
                }
                if mode == Mode::Released {
                    pins.configure(rst, Pad::Input, Bias::None, 1)
                        .map_err(map)?;
                }
                Ok(())
            },
            async || Ok(()),
        )
        .map_err(map)?;
    let mut usi = UsiModel::new(ModelConfig {
        protocol: SPI_CONFIG.protocol,
    });
    usi.spi = TargetBus::default().with(CLIENT.cs, Panel::new(Protocol::V2));
    let engine = Sim::new(usi, DMA_BASE);
    let mut spi = Adapter::new(Faulty::new(engine.mmio(), plan), SPI_CONFIG).map_err(map)?;
    let mut panel = Touch::new(CLIENT, 20);
    let mut workspace = [0; 2048];
    assert!(handoff.access(c, &mut spi).is_err());
    handoff
        .worker(c, link, s, &mut platform, |_| panic!())
        .prepare()
        .await
        .map_err(map)?;
    handoff
        .access(c, &mut spi)
        .map_err(map)?
        .start(s)
        .await
        .map_err(map)?;
    {
        let mut sensor =
            Driver::new(&mut panel, &mut workspace, &[], Settings::STANDARD).map_err(map)?;
        let mut worker = handoff.worker(c, link, s, &mut platform, |_| panic!());
        let active = worker.activate(&mut sensor, &mut spi).await.map_err(map)?;
        assert!(!active.asserted);
        worker.suspend(&mut sensor, &mut spi).await.map_err(map)?;
    }
    assert!(handoff.access(c, &mut spi).is_err());
    let wake = Gesture {
        id: 7,
        status: 0,
        x: 212,
        y: 400,
        major: 17,
        minor: 4,
        angle: -5,
    };
    link.firmware.gesture(wake);
    let mut tracking = Watcher::new(
        Area {
            min_x: 200,
            max_x: 230,
            min_y: 390,
            max_y: 420,
        },
        Timing::LINUX,
    )
    .map_err(map)?;
    let mut event = None;
    let active = {
        let mut sensor =
            Driver::new(&mut panel, &mut workspace, &[], Settings::STANDARD).map_err(map)?;
        let mut worker = handoff.worker(c, link, s, &mut platform, |g| {
            event = tracking.gesture(g);
        });
        worker.activate(&mut sensor, &mut spi).await.map_err(map)?
    };
    assert!(active.grant.woke);
    assert_eq!(event.unwrap().contact, wake);
    assert_eq!(tracking.arm(active, s.now()), None);
    engine.with_device(|b, _| {
        let panel: &mut Panel = b.spi.target(CLIENT.cs).unwrap();
        panel.queue(0x11, &syna_tcm_model::touch(3, 212, 401));
    });
    bank.with_device(|b, _| b.input(irq, false));
    assert!(attention.sample(|p| level.level(p)).map_err(map)?);
    handoff
        .worker(c, link, s, &mut platform, |_| panic!())
        .service()
        .await
        .map_err(map)?;
    let bus = handoff.access(c, &mut spi).map_err(map)?;
    let syna_tcm::Event::Touch(mut touch, None) =
        panel.report(bus, s, &mut workspace).await.map_err(map)?
    else {
        panic!()
    };
    assert_eq!(
        tracking.frame(&mut touch.frame, s.now(), |_| panic!()),
        None
    );
    assert_eq!(tracking.tracked(), Some(3));
    assert_eq!(touch.frame.active(), 0);
    assert_eq!(tracking.reset().unwrap().contact.y, 401);
    bank.with_device(|b, _| b.input(irq, true));
    level.take_irq(irq).map_err(map)?;
    bus.stop(s);
    handoff
        .worker(c, link, s, &mut platform, |_| panic!())
        .stop()
        .await
        .map_err(map)?;
    c.unregister(user).map_err(map)?;
    c.stop(s).map_err(map)?;
    let pins = bank.records();
    assert_eq!(
        audit::fences(&pins, exynos_pinctrl::regs::PINCTRL).next(),
        None
    );
    assert_eq!(
        audit::sync(&pins, exynos_pinctrl::regs::PINCTRL).next(),
        None
    );
    let spi = engine.records();
    assert_eq!(audit::fences(&spi, exynos_usi::regs::SPI).next(), None);
    assert_eq!(audit::sync(&spi, exynos_usi::regs::SPI).next(), None);
    Ok(())
}
fn run(plan: &Removal) -> (Sim<Model>, Result<(), hw::Kind>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let irq = mailbox();
    let table = Layout::new(&[duplex(SERVICE, Kind::Queue, 72, 4)]);
    let mut fw = Firmware::new(Owner::Hub);
    let r = s
        .run_within(ms(500), async {
            let limit = Bound::new(ms(5), ms(1));
            let config = Config {
                timeouts: Timeouts {
                    power: limit,
                    manager: limit,
                    boot: limit,
                },
            };
            let mut aoc = Controller::new(m, s.alloc(4096, 4096), config).map_err(map)?;
            let bytes = image(IPC as u32);
            let mut manager = Manager::loaded(&s, DMA_BASE, IPC, &table);
            aoc.stage(&s, &Image::parse(&bytes).map_err(map)?)
                .await
                .map_err(map)?;
            aoc.start(&s, &mut manager, &[]).await.map_err(map)?;
            let mb =
                gs_mailbox::Mailbox::new(Faulty::new(irq.mmio(), plan), gs_mailbox::Config::AOC)
                    .map_err(map)?;
            let mut c = Negotiator::new(Policy::LINUX).map_err(map)?;
            {
                let port = aoc.open(0, &mb, 1, &s).map_err(map)?;
                let mut link = Echo {
                    s: &s,
                    port,
                    service: &table.services[0],
                    firmware: &mut fw,
                };
                exercise(&s, plan, &mut c, &mut link).await?;
            }
            assert_eq!(fw.owner, Owner::Hub);
            aoc.stop(&s, &mut manager).await.map_err(map)?;
            Ok(())
        })
        .expect("hung");
    (s, r)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, REQUEST).count(), 0);
    assert_eq!(audit::sync(&trace, REQUEST).count(), 0);
    assert!(plan.accesses() > 200);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, hw::Kind::Gone, "k={k}"),
        }
    }
}

fn boot_twice(plan: &Removal) -> Result<(), hw::Kind> {
    use google_tbn::{Demand, Error, Fault, State};
    let s = Sim::new(Model::default(), DMA_BASE);
    let irq = mailbox();
    let mb = gs_mailbox::Mailbox::new(Faulty::new(irq.mmio(), plan), gs_mailbox::Config::AOC)
        .map_err(map)?;
    let table = Layout::new(&[duplex(SERVICE, Kind::Queue, 72, 4)]);
    let mut aoc = Controller::new(
        Faulty::new(s.mmio(), plan),
        s.alloc(4096, 4096),
        Config::LINUX,
    )
    .map_err(map)?;
    let bytes = image(IPC as u32);
    let image = Image::parse(&bytes).map_err(map)?;
    let mut c = Negotiator::new(Policy {
        capacity: 2,
        ..Policy::LINUX
    })
    .map_err(map)?;
    let touch = c.register().map_err(map)?;
    let pen = c.register().map_err(map)?;
    s.run_within(ms(500), async {
        for boot in 1..=2 {
            aoc.stage(&s, &image).await.map_err(map)?;
            let mut manager = Manager::loaded(&s, DMA_BASE, IPC, &table);
            aoc.start(&s, &mut manager, &[]).await.map_err(map)?;
            let mut fw = Firmware::new(Owner::Hub);
            let port = aoc.open(0, &mb, 1, &s).map_err(map)?;
            let mut link = Echo {
                s: &s,
                port,
                service: &table.services[0],
                firmware: &mut fw,
            };
            assert_eq!(link.generation(), Some(boot));
            if boot == 1 {
                c.change(&mut link, &s, Demand::Acquire(touch), |_| panic!())
                    .await
                    .map_err(map)?;
                c.access_on(&link, &s, touch, &mut ()).map_err(map)?;
                assert_eq!(fw.owner, Owner::Host);
                aoc.watchdog(&s);
            } else {
                // The replacement queue never contained an in-band reset.
                assert_eq!(
                    c.change(&mut link, &s, Demand::Acquire(pen), |_| panic!())
                        .await,
                    Err(Error::Device(Fault::Reset))
                );
                assert_eq!(c.state(), State::Lost);
                assert_eq!(c.requested(), touch.mask());
                assert_eq!(link.firmware.requests.len(), 0);
                assert!(c.access(touch, &mut ()).is_err());
                c.change(&mut link, &s, Demand::Replay, |_| panic!())
                    .await
                    .map_err(map)?;
                c.access_on(&link, &s, touch, &mut ()).map_err(map)?;
                assert_eq!(link.firmware.owner, Owner::Host);
                c.change(&mut link, &s, Demand::Release(touch), |_| panic!())
                    .await
                    .map_err(map)?;
                assert_eq!(fw.owner, Owner::Hub);
                c.unregister(pen).map_err(map)?;
                c.unregister(touch).map_err(map)?;
                c.stop(&s).map_err(map)?;
            }
            aoc.stop(&s, &mut manager).await.map_err(map)?;
        }
        Ok(())
    })
    .expect("hung during reboot")
}

#[test]
fn same_service_after_watchdog_requires_replay() {
    let plan = Removal::after(u64::MAX);
    boot_twice(&plan).unwrap();
    println!("{} reboot accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match boot_twice(&removal) {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, hw::Kind::Gone, "k={k}"),
        }
    }
}
