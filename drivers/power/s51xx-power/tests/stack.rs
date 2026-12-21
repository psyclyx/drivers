//! Provider integration. Train Gen1 x1 for the ROM, deliver the
//! firmware ticket, cold-resume at Gen3 x2 and exercise runtime D3.
#[path = "stack/mapped.rs"]
mod mapped;
use cpif::{Command, Interrupt, Mode};
use exynos_cpif::boot::Image;
use exynos_cpif::{Event, Source as Mailbox};
use exynos_cpif_model::fixture::{self, MSI};
use exynos_pcie::{
    Aperture, Config as RcConfig, Controller as Root, LinkPower, Msi, MsiRange, Port, Profile,
    Region, State as RootState, Suspend,
};
use exynos_pcie_model::{PortModel, resources, windows};
use hw::{Kind, PciKey, Window, testing::ZeroConfig, time::us};
use pci::{
    Topology,
    assign::HostWindows,
    wire::{
        Range,
        bar::BarKind,
        pcie::{LinkSpeed, PortType},
        pm::PowerState,
    },
};
use pci_model::Spec;
use s51xx_pcie::{Controller as Endpoint, DState, Doorbell, Restore};
use s51xx_pcie_model::{Model as FunctionModel, ModelConfig as EndpointConfig};
use s51xx_power::{
    Boot, Config, Controller, Flags, Function, Link, Operation as Op, Request, Signal, Speed, State,
};
use s51xx_power_model::{Model, ModelConfig};
use sim::{Sim, SimMmio};

const OUT: Region = Region {
    base: 0x6_3000_0000,
    target: 0xe000_0000,
    size: 0x80_0000,
};
fn bus_config() -> pci::Config {
    pci::Config::new(
        0,
        1,
        HostWindows {
            io: None,
            mem: Some(Range::new(OUT.target, OUT.target + OUT.size - 1)),
            pref: None,
            pref_is_64: false,
        },
    )
}
fn speed(target: Speed) -> LinkSpeed {
    match target {
        Speed::Minimum => LinkSpeed::Gt2_5,
        Speed::Maximum => LinkSpeed::Gt8,
    }
}

struct Bound {
    hw: Sim<FunctionModel>,
    endpoint: Endpoint<SimMmio<FunctionModel>>,
    function: pci::Function,
    lease: MsiRange,
    queues: [MsiRange; 4],
}
struct Stack {
    rc: Sim<PortModel>,
    root: Root<'static, Window<SimMmio<PortModel>>>,
    peer: Model<Sim<PortModel>>,
    bound: Option<Bound>,
    log: Vec<u16>,
}
impl Stack {
    fn new() -> Self {
        let rc = Sim::new(
            PortModel::new(exynos_pcie_model::ModelConfig {
                port: Port::Dual,
                ..Default::default()
            }),
            sim::DMA_BASE,
        );
        let peer = Model::new(rc.clone(), ModelConfig::default());
        let cfg = RcConfig {
            profile: Profile::Modem,
            inbound: &[Region {
                base: fixture::BASE.0,
                target: fixture::BASE.0,
                size: 0x10_0000,
            }],
            inbound_count: 1,
            msi: Some(Msi {
                address: MSI,
                banks: 5,
                separate: true,
                address64: true,
            }),
            ..RcConfig::new(
                Port::Dual,
                Aperture {
                    base: 0x6_2100_0000,
                    size: 65536,
                },
                &[OUT],
                us(25),
            )
        };
        let key = EndpointConfig::default().key;
        let spec = Spec::endpoint(key.id, key.class)
            .bar(0, BarKind::Mem64 { prefetch: false }, 65536)
            .pcie(PortType::Endpoint, 0, 0x14_0c23, None)
            .msi(2, true)
            .pm(3)
            .l1ss(0x11_0a1f)
            .vendor_reg(0x70c, 0x101, 0x3800_0000);
        rc.with_device(|m, _| m.attach(spec));
        let root = Root::new(windows(rc.mmio()), cfg).unwrap();
        Self {
            rc,
            root,
            peer,
            bound: None,
            log: Vec::new(),
        }
    }
    async fn train(&mut self, link: Link) {
        let width = if link == Link::Rom { 1 } else { 2 };
        self.root
            .training_target(speed(link.speed()), width)
            .unwrap();
        let mut ops = resources(&self.rc);
        if self.root.state() == RootState::Suspended {
            self.root.resume(&self.rc, &mut ops).await.unwrap();
        } else {
            self.root.start(&self.rc, &mut ops).await.unwrap();
        }
        let status = self.root.status().unwrap();
        assert_eq!(
            (status.speed, status.width),
            (Some(speed(link.speed())), width)
        );
    }
    async fn attach(&mut self) {
        let lease = self.root.allocate_msi(0, 4).unwrap();
        // linux: modem_ctrl_s5100.c allocates one separated MSI
        // wire to each exclusive downlink queue.
        let queues = [1, 2, 3, 4].map(|bank| self.root.allocate_msi(bank, 1).unwrap());
        let bus = pci::Controller::new(self.root.bus().unwrap(), bus_config()).unwrap();
        let mut topo = Topology::<4>::new();
        assert_eq!(bus.bring_up(&self.rc, &mut topo).await.unwrap().failed, 0);
        let function = *topo.find(EndpointConfig::default().key.id).unwrap();
        let bar = function.bar_mem(0).unwrap();
        let dev = bus.device(&function);
        dev.enable(true, false).unwrap();
        dev.msi_enable(lease.message(0).unwrap(), 4).unwrap();
        dev.set_master(true).unwrap();
        let cfg = EndpointConfig {
            key: PciKey::read_from(dev.config()),
            doorbell: Doorbell::assigned(bar.start, bar.size()).unwrap(),
            ..EndpointConfig::default()
        };
        let hw = Sim::new(FunctionModel::new(cfg), sim::DMA_BASE);
        hw.with_device(|m, _| m.mirror(dev.config()));
        let mut endpoint = Endpoint::new(hw.mmio(), cfg.driver()).unwrap();
        endpoint.start(&self.rc, dev.config()).await.unwrap();
        self.bound = Some(Bound {
            hw,
            endpoint,
            function,
            lease,
            queues,
        });
    }
    async fn pm(&mut self, transition: Function) {
        let b = self.bound.as_mut().unwrap();
        let bus = pci::Controller::new(self.root.bus().unwrap(), bus_config()).unwrap();
        let dev = bus.device(&b.function);
        let mut power = async |state| {
            dev.pme_enable(false).unwrap();
            let target = if state == DState::D0 {
                PowerState::D0
            } else {
                PowerState::D3hot
            };
            dev.set_power_state(&self.rc, target).await.unwrap();
            Ok(())
        };
        if transition == Function::Suspend {
            b.endpoint
                .suspend(&self.rc, dev.config(), &mut power)
                .await
                .unwrap();
        } else {
            let which = if transition == Function::RestoreBoot {
                Restore::Boot
            } else {
                Restore::Runtime
            };
            b.endpoint
                .resume(&self.rc, dev.config(), which, &mut power)
                .await
                .unwrap();
        }
        b.hw.with_device(|m, _| m.mirror(dev.config()));
    }
    fn notify(&mut self, number: u16) {
        let b = self.bound.as_mut().unwrap();
        let bus = pci::Controller::new(self.root.bus().unwrap(), bus_config()).unwrap();
        let dev = bus.device(&b.function);
        b.endpoint.ring(&self.rc, dev.config(), number).unwrap();
        self.log.push(number);
        b.hw.with_device(|m, _| assert_eq!(m.delivered().last(), Some(&number)));
    }
    async fn provide(&mut self, r: Request) -> Result<(), Kind> {
        self.peer.request(r)?;
        match r {
            Request::Root(Some(link)) => self.train(link).await,
            Request::Root(None) => self
                .root
                .suspend(&self.rc, &mut resources(&self.rc), Suspend::PowerOff)
                .await
                .unwrap(),
            Request::Function(Function::Attach) => self.attach().await,
            Request::Function(Function::Detach) => {
                let mut b = self.bound.take().unwrap();
                b.endpoint.stop(&self.rc, &ZeroConfig).unwrap();
                b.hw.with_device(|m, _| {
                    assert_eq!(m.delivered(), self.log);
                    assert_eq!(m.violations(), 0);
                });
                self.root
                    .stop(&self.rc, &mut resources(&self.rc))
                    .await
                    .unwrap();
            }
            Request::Function(
                f @ (Function::Suspend | Function::RestoreRuntime | Function::RestoreBoot),
            ) => {
                self.pm(f).await;
            }
            Request::Vectors(on) => {
                let endpoint = self.bound.as_ref().unwrap();
                for range in core::iter::once(&endpoint.lease).chain(&endpoint.queues) {
                    self.root
                        .mask_msi(range, if on { 0 } else { (1 << range.count()) - 1 })
                        .unwrap();
                }
            }
            Request::L1(on) => self
                .root
                .set_link_power(if on { LinkPower::L12 } else { LinkPower::Off })
                .unwrap(),
            Request::LinkAck => self.notify(9),
            Request::Speed(v) => self.root.change_link(&self.rc, speed(v), 2).await.unwrap(),
            Request::Access(_) => {}
            other => panic!("unexpected request {other:?}"),
        }
        Ok(())
    }
    fn negotiate(&mut self, peer: &fixture::World, data: &mut fixture::Engine) {
        peer.with_device(|m, cx| m.send(cx, Interrupt::Command(Command::InitStart)))
            .unwrap();
        for expected in [Event::Init, Event::Phone(data.config().caps)] {
            assert!(peer.irq_asserted());
            let b = self.bound.as_ref().unwrap();
            let msg = b.hw.with_device(|m, _| m.message(0)).unwrap();
            self.rc.with_device(|m, _| assert!(m.message(msg)));
            let event = self.root.irq_handle().take_bank(0).unwrap();
            assert_eq!(event.vectors().collect::<Vec<_>>(), [b.lease.first()]);
            let sample = b.endpoint.irq_handle().unwrap().take_irq(msg).unwrap();
            assert_eq!(b.endpoint.on_irq(sample), Ok(s51xx_pcie::Source::Message));
            let snapshot = data.take_irq(peer, Mailbox::Message).unwrap();
            peer.with_device(|m, _| m.ack(Mailbox::Message));
            assert_eq!(data.on_irq(peer, snapshot), Ok(expected));
            if expected == Event::Init {
                data.ack_init(peer).unwrap();
            } else {
                data.activate(peer).unwrap();
                data.announce(peer).unwrap();
            }
            let ticket = data.publish(peer).unwrap().unwrap();
            self.notify(7);
            assert_eq!(
                peer.with_device(|m, cx| m.bell(cx, ticket.signal()))
                    .unwrap(),
                ticket.message()
            );
            data.notified(peer, ticket).unwrap();
        }
        peer.run(data.wait_online(peer)).unwrap();
    }
    fn command(&mut self, c: &mut Controller<Signal>, op: Op) {
        self.rc
            .clone()
            .run(c.apply(
                &self.rc.clone(),
                &mut self.peer.clone(),
                &mut async |r| self.provide(r).await,
                op,
            ))
            .unwrap();
    }
}
#[test]
fn boot_relink_and_runtime_sleep() {
    let mut platform = Stack::new();
    let clock = platform.rc.clone();
    let mut pins = platform.peer.clone();
    let mut c = Controller::new(Config {
        flags: Flags::ADAPTIVE,
        ..Config::new(pins.config().pins())
    })
    .unwrap();
    c.configure(&mut pins).unwrap();
    let (memory, mut cp) = fixture::standard();
    cp.prepare(&memory, Mode::Boot, 0).unwrap();
    platform.command(&mut c, Op::Start);
    platform.command(&mut c, Op::Rom);
    cp.begin_image(Image::Single, 9).unwrap();
    cp.append_image(b"test data").unwrap();
    cp.offer(&memory).unwrap();
    let ticket = cp.publish(&memory).unwrap().unwrap();
    assert!(ticket.image());
    platform.notify(7);
    memory
        .with_device(|m, cx| m.boot(cx, Image::Single))
        .unwrap();
    cp.notified(&memory, ticket).unwrap();
    memory.run(cp.finish_image(&memory)).unwrap();
    assert_eq!(cp.state(), exynos_cpif::State::Relink);
    platform.command(&mut c, Op::Boot(Boot::Normal));
    cp.start(&memory).unwrap();
    platform.negotiate(&memory, &mut cp);
    pins.signal(Signal::PeerActive, true);
    c.online(&clock, &pins).unwrap();
    pins.signal(Signal::PeerWake, false);
    assert!(
        clock
            .run(c.idle(
                &clock,
                &mut pins,
                &mut async |r| platform.provide(r).await,
                || cp.pending()
            ))
            .unwrap()
    );
    assert_eq!(platform.root.state(), RootState::Suspended);
    assert!(c.request_wake(&mut pins).unwrap());
    platform.command(&mut c, Op::Wake);
    assert_eq!(platform.root.link_power(), LinkPower::L12);
    let mut monitor = s51xx_power::Monitor::new(clock.now(), 10, 100).unwrap();
    monitor.add(1_000_000);
    clock.advance(hw::time::ms(10));
    let fast = monitor
        .sample(clock.now(), s51xx_power::Policy::LINUX)
        .unwrap();
    assert_eq!(fast.target, Some(Speed::Maximum));
    platform.command(&mut c, Op::L1(false));
    assert_eq!(platform.root.link_power(), LinkPower::Off);
    platform.command(&mut c, Op::Speed(fast.target.unwrap()));
    assert_eq!(platform.root.link_power(), LinkPower::Off);
    platform.command(&mut c, Op::L1(true));
    assert_eq!(platform.root.link_power(), LinkPower::L12);
    assert_eq!(platform.root.status().unwrap().speed, Some(LinkSpeed::Gt8));
    platform.command(&mut c, Op::Stop);
    cp.stop(&memory);
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(platform.log, [7, 9, 7, 7, 9]);
    assert_eq!(pins.violations(), 0);
    clock.with_device(|m, _| {
        assert_eq!(m.votes(), 0);
        assert_eq!(m.violations(), 0);
    });
}
