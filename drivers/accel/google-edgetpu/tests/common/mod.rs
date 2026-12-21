//! Shared secure Rio world.
#![allow(dead_code, reason = "the test binaries use different fixture subsets")]
use gcip::vii;
use gcip_mailbox::{Config as Mailbox, Port};
use gcip_runtime::{Access, Grant};
use gcip_runtime_model::Platform;
use google_edgetpu::{
    Boot, Client, Config, Context, Controller, Services, Silicon, Timeouts, Work,
};
use google_edgetpu_model::{
    Model, ModelConfig,
    fixture::{self, File, Options},
    space,
};
use google_gsa::{Config as GsaConfig, Controller as Gsa, manager::Channel};
use google_gsa_model::manager::Endpoint;
use gsa::Image;
use hw::{Bound, BusAddr, Mmio, Segment, Window, time::us};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub(crate) type World = Sim<Model>;
pub(crate) type Core<M = SimMmio<Model>> = Controller<Window<M>, SimDma<Model>, 12, 2, 8>;
pub(crate) type Security = Gsa<Window<SimMmio<Model>>, SimDma<Model>>;
pub(crate) type Session<'a> = Channel<Endpoint<'a, Model>>;
pub(crate) struct Ports<'a> {
    pub(crate) power: Platform,
    pub(crate) loader: Security,
    pub(crate) manager: Session<'a>,
}
impl<'a> Ports<'a> {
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
            assert_eq!(m.gsa.services.state(Image::Tpu), 0);
            assert_eq!(m.ports(), [5, 6]);
            assert_eq!(m.violation(), None);
            for r in &m.routes {
                assert_eq!(r.rejected(), None);
            }
        });
    }
}
pub(crate) const FAST: Bound = Bound::new(us(120), us(5));
pub(crate) fn fast() -> Timeouts {
    Timeouts {
        power: FAST,
        shutdown: FAST,
        active: us(200),
        dormant: us(800),
    }
}
pub(crate) fn cfg() -> Config {
    let mailbox = |port| Mailbox {
        timeouts: gcip_mailbox::Timeouts {
            space: FAST,
            response: FAST,
        },
        ..Mailbox::new(port, 16)
    };
    let mut config = Config {
        control: mailbox(Port::TpuKci),
        user: mailbox(Port::Vii),
        timeouts: fast(),
        privileged: 4,
        ..Config::rio(Silicon::Rio, 0b1110)
    };
    config.routes.streams = 0b1111;
    config
}
pub(crate) fn world_with(cfg: ModelConfig) -> World {
    Sim::new(Model::new(cfg), DMA_BASE)
}
pub(crate) fn world() -> World {
    world_with(ModelConfig::default())
}
pub(crate) fn channel(s: &World) -> Session<'_> {
    Channel::new(
        Endpoint::bind(s, |m| &mut m.gsa, Image::Tpu),
        Image::Tpu,
        FAST,
    )
    .unwrap()
}
pub(crate) fn ports(s: &World) -> Ports<'_> {
    let mut loader = Gsa::new(
        Window::new(s.mmio(), space::GSA),
        s.alloc(4096, 4096),
        GsaConfig { reply: FAST },
    )
    .unwrap();
    loader.start(s).unwrap();
    s.run(loader.acquire(s)).unwrap();
    Ports {
        power: Platform::default(),
        loader,
        manager: channel(s),
    }
}
pub(crate) fn make<M: Mmio + Clone>(
    s: &World,
    m: M,
    config: &Config,
    options: Options,
) -> (Core<M>, File) {
    let (buffers, file) = fixture::buffers::<12>(s, config, options);
    (
        Controller::new(fixture::registers(m, options.peers), buffers, *config).unwrap(),
        file,
    )
}
pub(crate) fn setup(s: &World) -> (Core, File, Ports<'_>) {
    let (owner, file) = make(s, s.mmio(), &cfg(), Options::default());
    (owner, file, ports(s))
}
pub(crate) fn bring_up(s: &World) -> (Core, Ports<'_>) {
    let (mut owner, file, mut p) = setup(s);
    let image = file.parse().unwrap();
    s.run(owner.start(s, &mut p.services(), &Boot::new(&image)))
        .unwrap();
    (owner, p)
}
pub(crate) fn payload(id: u8) -> Grant {
    Grant::new(
        0x6_0000_0000,
        0x3_0000_0000 + (u64::from(id) << 16),
        8192,
        Access::ReadWrite,
    )
    .unwrap()
}
pub(crate) fn context(pasid: u8, vcid: u8, payload: &[Grant]) -> Context<'_> {
    Context {
        pasid,
        vcid,
        privilege: 0,
        payload,
    }
}
pub(crate) fn open(s: &World, c: &mut Core, p: &mut Ports<'_>, id: u8) -> Client {
    s.run(c.open(s, &mut p.power, context(id, id + 3, &[payload(id)])))
        .unwrap()
}
pub(crate) fn close(s: &World, c: &mut Core, p: &mut Ports<'_>, client: Client) {
    s.run(c.close(s, &mut p.power, client)).unwrap();
}
pub(crate) fn stop(s: &World, c: &mut Core, p: &mut Ports<'_>) {
    s.run(c.stop(s, &mut p.services())).unwrap();
    p.end(s);
}
pub(crate) fn work() -> Work {
    Work {
        command: vii::Command {
            code: 0x107,
            priority: 3,
            buffers: Some(Segment::new(BusAddr(0x6_0000_0040), 64)),
            flags: 0,
            qos: 1,
            clusters: 5,
            atomic: false,
        },
        writable: false,
    }
}
