//! Shared GSA, power, DMA, IOMMU and firmware world.
#![allow(
    dead_code,
    reason = "Each test binary uses a subset of the shared fixture"
)]
use gcip_mailbox::{Config as Mailbox, Port};
use gcip_runtime::{Access, Grant};
use gcip_runtime_model::Platform;
use google_gsa::{Config as GsaConfig, Controller as Gsa, manager::Channel};
use google_gsa_model::manager::Endpoint;
use google_gxp::{Boot, Client, Config, Context, Controller, Services, Silicon, Timeouts, Work};
use google_gxp_model::{
    Model, ModelConfig,
    fixture::{self, Files},
    space,
};
use gsa::Image;
use hw::{Bound, BusAddr, Mmio, Segment, Window, time::us};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub(crate) type World = Sim<Model>;
pub(crate) type Core<M = SimMmio<Model>> = Controller<Window<M>, SimDma<Model>, 4, 2>;
pub(crate) type Security = Gsa<Window<SimMmio<Model>>, SimDma<Model>>;
pub(crate) type Session<'a> = Channel<Endpoint<'a, Model>>;
pub(crate) struct PlatformPorts<'a> {
    pub(crate) power: Platform,
    pub(crate) loader: Security,
    pub(crate) manager: Session<'a>,
}
impl<'a> PlatformPorts<'a> {
    pub(crate) fn services(&mut self) -> Services<'_, Platform, Security, Session<'a>> {
        Services {
            resources: &mut self.power,
            loader: &mut self.loader,
            manager: &mut self.manager,
        }
    }
    pub(crate) fn end(&mut self, s: &World) {
        s.run(self.loader.release(s)).unwrap();
        self.loader.stop(s).unwrap();
        assert!(self.power.idle());
        s.with_device(|m, _| {
            assert_eq!(m.gsa.services.state(Image::Dsp), 0);
            assert_eq!(m.ports(), [4, 5]);
            assert_eq!(m.violation(), None);
            for r in &m.routes {
                assert_eq!(r.rejected(), None);
            }
        });
    }
}
pub(crate) fn world_with(cfg: ModelConfig) -> World {
    Sim::new(Model::new(cfg), DMA_BASE)
}
pub(crate) fn world() -> World {
    world_with(ModelConfig::default())
}
pub(crate) const FAST: Bound = Bound::new(us(120), us(5));
pub(crate) fn fast() -> Timeouts {
    Timeouts {
        power: FAST,
        shutdown: FAST,
        reset: FAST,
        pulse: us(10),
        recovery: us(5),
    }
}
pub(crate) fn cfg() -> Config {
    let mailbox = |port| Mailbox {
        timeouts: gcip_mailbox::Timeouts {
            space: FAST,
            response: FAST,
        },
        extra: if port == Port::Uci { 256 } else { 0 },
        ..Mailbox::new(port, 8)
    };
    Config {
        control: mailbox(Port::DspKci),
        user: mailbox(Port::Uci),
        fences: Some(mailbox(Port::Iif)),
        timeouts: fast(),
        ..Config::callisto(Silicon::SlowNoc, 0b1110, 256)
    }
}
pub(crate) fn channel(s: &World) -> Session<'_> {
    Channel::new(
        Endpoint::bind(s, |d| &mut d.gsa, Image::Dsp),
        Image::Dsp,
        FAST,
    )
    .unwrap()
}
pub(crate) fn ports(s: &World) -> PlatformPorts<'_> {
    let mut loader = Gsa::new(
        Window::new(s.mmio(), space::GSA),
        s.alloc(4096, 4096),
        GsaConfig { reply: FAST },
    )
    .unwrap();
    loader.start(s).unwrap();
    s.run(loader.acquire(s)).unwrap();
    PlatformPorts {
        loader,
        power: Platform::default(),
        manager: channel(s),
    }
}
pub(crate) fn make<M: Mmio + Clone>(s: &World, m: M, cfg: &Config) -> Core<M> {
    Controller::new(
        fixture::registers(m, cfg.fences.is_some()),
        fixture::buffers::<4>(s, cfg, true),
        *cfg,
    )
    .unwrap()
}
pub(crate) fn setup(s: &World) -> (Core, PlatformPorts<'_>) {
    (make(s, s.mmio(), &cfg()), ports(s))
}
pub(crate) fn bring_up(s: &World) -> (Core, PlatformPorts<'_>) {
    let (mut c, mut p) = setup(s);
    let files = Files::new(3);
    let images = files.parse().unwrap();
    s.run(c.start(s, &mut p.services(), &Boot::new(&images)))
        .unwrap();
    (c, p)
}
pub(crate) fn payload(id: u8) -> Grant {
    Grant::new(
        0x80000,
        0x3_0000_0000 + (u64::from(id) << 16),
        8192,
        Access::ReadWrite,
    )
    .unwrap()
}
pub(crate) fn open(s: &World, c: &mut Core, p: &mut PlatformPorts<'_>, id: u8) -> Client {
    s.run(c.open(
        s,
        &mut p.power,
        Context {
            id,
            cores: 2,
            scratch: &[],
            payload: &[payload(id)],
        },
    ))
    .unwrap()
}
pub(crate) fn work() -> Work<'static> {
    Work::core(
        Segment::new(BusAddr(0x80040), 64),
        2,
        gcip::uci::Power { dsp: 2, memory: 3 },
    )
    .unwrap()
}
pub(crate) fn close(s: &World, c: &mut Core, p: &mut PlatformPorts<'_>, client: Client) {
    s.run(c.close(s, &mut p.power, client)).unwrap();
}
pub(crate) fn stop(s: &World, c: &mut Core, p: &mut PlatformPorts<'_>) {
    s.run(c.stop(s, &mut p.services())).unwrap();
    p.end(s);
}
