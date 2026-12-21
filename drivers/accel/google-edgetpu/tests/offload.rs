//! One secure loader, two independently routed processors, shared physical
//! peer pages, transactional KCI offload, and fences in both directions.
mod common;
use common::{FAST, cfg, context, payload, work};
use core::num::NonZeroU8;
use gcip::kci::Opcode;
use gcip_mailbox_model::Faults;
use gcip_runtime::{Access, Domain, Grant};
use gcip_runtime_model::Platform;
use google_edgetpu as tpu;
use google_edgetpu_model::{self as rio, fixture as r};
use google_gsa::{Config, Controller, manager::Channel};
use google_gsa_model::manager::{Endpoint, Services};
use google_gxp as dsp;
use google_gxp_model::{self as callisto, fixture as d};
use gsa::Image;
use hw::{BusAddr, Instant, Segment, Window, time::us};
use iif::{Definition, Grants, Ip, Manager, Mask, TABLE_BYTES, Tables};
use sim::{Ctx, DMA_BASE, Device, Sim, SimDma, SimMmio, Width};

const DSP: usize = 0x0040_0000;
struct Fabric {
    rio: rio::Model,
    callisto: callisto::Model,
}
impl Fabric {
    // Both device models observe transitions of the very same GSA.
    fn dsp<T>(&mut self, f: impl FnOnce(&mut callisto::Model) -> T) -> T {
        core::mem::swap(&mut self.rio.gsa, &mut self.callisto.gsa);
        let result = f(&mut self.callisto);
        core::mem::swap(&mut self.rio.gsa, &mut self.callisto.gsa);
        result
    }
}
impl Device for Fabric {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if off < DSP {
            self.rio.mmio_read(cx, off, w)
        } else {
            self.dsp(|m| m.mmio_read(cx, off - DSP, w))
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if off < DSP {
            self.rio.mmio_write(cx, off, w, v);
        } else {
            self.dsp(|m| m.mmio_write(cx, off - DSP, w, v));
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let tensor = self.rio.tick(cx);
        let d = self.dsp(|m| m.tick(cx));
        tensor.into_iter().chain(d).min()
    }
    fn irq_asserted(&self) -> bool {
        self.rio.irq_asserted() || self.callisto.irq_asserted()
    }
}
type World = Sim<Fabric>;
type Dma = SimDma<Fabric>;
type View = Window<SimMmio<Fabric>>;
type Rio = tpu::Controller<View, Dma, 12, 2, 8>;
type Callisto = dsp::Controller<Window<View>, Dma, 4, 2>;
type Fences = Manager<Dma, Dma, 16>;

fn channel(sim: &World, kind: Image) -> Channel<Endpoint<'_, Fabric>> {
    Channel::new(Endpoint::bind(sim, |m| &mut m.rio.gsa, kind), kind, FAST).unwrap()
}
fn fabric() -> World {
    let mut rio = rio::Model::new(rio::ModelConfig::default());
    rio.gsa.services = Services::new(NonZeroU8::new(4).unwrap());
    Sim::new(
        Fabric {
            rio,
            callisto: callisto::Model::new(callisto::ModelConfig::default()),
        },
        DMA_BASE,
    )
}
fn map_pages(sim: &World, d: &mut Callisto, p: &mut Platform, target: tpu::Offload) -> dsp::Client {
    let queue = target.queue(0).unwrap();
    let pages = queue.grants(0x90000).unwrap();
    let descriptor = Grant::new(0x80000, 0x3_0001_0000, 8192, Access::ReadWrite).unwrap();
    let ctx = dsp::Context {
        id: 1,
        cores: 1,
        scratch: &[],
        payload: &[descriptor, pages[0], pages[1]],
    };
    let client = sim.run(d.open(sim, p, ctx)).unwrap();
    for (i, pa) in queue.physical().iter().enumerate() {
        let seg = Segment::new(BusAddr(pages[i].device()), pa.bytes());
        assert_eq!(p.translate(Domain::Client(1), seg, false), Some(pa.start()));
        assert_eq!(
            p.translate(Domain::Client(1), seg, true),
            (i == 0).then_some(pa.start())
        );
    }
    // Retry a rejected link without publishing new pages.
    sim.with_device(|m, _| {
        m.callisto.control.inject(Faults {
            reject: Some((Opcode::Link, 8)),
            ..Faults::default()
        });
    });
    assert_eq!(
        sim.run(d.link(sim, p, client, target.id())),
        Err(dsp::Fault::Status(8).into())
    );
    assert_eq!(d.link_state(client), Ok(dsp::Link::Idle));
    sim.run(d.link(sim, p, client, target.id())).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.callisto.control.linked(1), Some(target.id()));
        assert_eq!(m.rio.control.opened(), 1 << 16);
        assert!(m.rio.peers[0].enabled());
        assert_eq!(m.rio.gsa.services.state(Image::Dsp), 3);
        assert_eq!(m.rio.gsa.services.state(Image::Tpu), 2);
    });
    client
}
fn round_trip(
    sim: &World,
    tensor: &mut Rio,
    a: tpu::Client,
    d: &mut Callisto,
    b: dsp::Client,
    mgr: &mut Fences,
) {
    let produced = mgr.create(sim, Definition::single(Ip::Host, 1)).unwrap();
    let consumed = mgr.create(sim, Definition::single(Ip::Dsp, 1)).unwrap();
    let first = tensor
        .submit_fenced(sim, mgr, a, work(), &[], &[produced])
        .unwrap();
    let request = dsp::Work::core(
        Segment::new(BusAddr(0x80040), 64),
        1,
        gcip::uci::Power { dsp: 2, memory: 3 },
    )
    .unwrap();
    let deps = dsp::Dependencies {
        inputs: &[produced],
        outputs: &[consumed],
        ..dsp::Dependencies::default()
    };
    let second = d.submit_fenced(sim, mgr, b, request, deps).unwrap();
    sim.advance(us(35));
    assert!(mgr.required().contains(Mask::DSP));
    assert_eq!(d.poll(sim), Ok(None));
    assert_eq!(
        tensor.submit_fenced(sim, mgr, a, work(), &[consumed], &[]),
        Err(tpu::Invalid::Waiting.into())
    );
    let reply = sim.run(tensor.wait(sim)).unwrap();
    assert_eq!(tensor.finish(sim, mgr, first), Ok(reply));
    assert_eq!(d.unblock(sim, mgr), Ok(true));
    let done = sim.run(d.wait(sim)).unwrap();
    assert_eq!(d.finish(sim, mgr, second), Ok(done));
    let third = tensor
        .submit_fenced(sim, mgr, a, work(), &[consumed], &[])
        .unwrap();
    let reply = sim.run(tensor.wait(sim)).unwrap();
    assert_eq!(tensor.finish(sim, mgr, third), Ok(reply));
    for f in [produced, consumed] {
        assert!(mgr.refresh(sim, f).unwrap().ready(0));
        mgr.retire(f).unwrap();
    }
    assert!(mgr.required().is_empty());
}

#[test]
fn two_processors_one_authority_and_a_bidirectional_dependency_chain() {
    let sim = fabric();
    let tc = cfg();
    let options = r::Options::default();
    let (tb, file) = r::attach::<12, _>(&sim, |m| &mut m.rio, &tc, options);
    let mut tensor = Rio::new(r::registers(sim.mmio(), options.peers), tb, tc).unwrap();
    let config = dsp::Config::callisto(dsp::Silicon::SlowNoc, 0b110, 256);
    let db = d::attach::<4, _>(&sim, |m| &mut m.callisto, &config, true);
    let mut d =
        Callisto::new(d::registers(Window::new(sim.mmio(), DSP), true), db, config).unwrap();
    let mut loader = Controller::new(
        Window::new(sim.mmio(), rio::space::GSA),
        sim.alloc(4096, 4096),
        Config { reply: FAST },
    )
    .unwrap();
    loader.start(&sim).unwrap();
    sim.run(loader.acquire(&sim)).unwrap();
    let mut dm = channel(&sim, Image::Dsp);
    let mut tm = channel(&sim, Image::Tpu);
    let mut tp = Platform::default();
    let mut dp = Platform::default();
    let tables = Tables::new(sim.alloc(TABLE_BYTES, 4096), sim.alloc(TABLE_BYTES, 4096)).unwrap();
    let mut mgr = Fences::new(tables, Grants::EXCLUSIVE).unwrap();
    let image = file.parse().unwrap();
    let boot = tpu::Boot::new(&image);
    sim.run(tensor.start(
        &sim,
        &mut tpu::Services {
            resources: &mut tp,
            loader: &mut loader,
            manager: &mut tm,
        },
        &boot,
    ))
    .unwrap();
    let files = d::Files::new(3);
    let images = files.parse().unwrap();
    let mut boot = dsp::Boot::new(&images);
    let mappings = mgr.tables().mappings();
    boot.fences = Some(mappings);
    sim.with_device(|m, _| m.callisto.tables(callisto::Tables::new(mappings)));
    sim.run(d.start(
        &sim,
        &mut dsp::Services {
            resources: &mut dp,
            loader: &mut loader,
            manager: &mut dm,
        },
        &boot,
    ))
    .unwrap();
    let a = sim
        .run(tensor.open(&sim, &mut tp, context(2, 6, &[payload(2)])))
        .unwrap();
    let target = sim.run(tensor.connect(&sim, &mut tp, a, 1)).unwrap();
    let b = map_pages(&sim, &mut d, &mut dp, target);
    round_trip(&sim, &mut tensor, a, &mut d, b, &mut mgr);
    sim.run(d.unlink(&sim, &mut dp, b)).unwrap();
    sim.run(d.close(&sim, &mut dp, b)).unwrap();
    assert!(!dp.attached(Domain::Client(1)));
    sim.run(tensor.disconnect(&sim, &mut tp, a)).unwrap();
    sim.run(tensor.close(&sim, &mut tp, a)).unwrap();
    sim.run(d.stop(
        &sim,
        &mut dsp::Services {
            resources: &mut dp,
            loader: &mut loader,
            manager: &mut dm,
        },
    ))
    .unwrap();
    sim.run(tensor.stop(
        &sim,
        &mut tpu::Services {
            resources: &mut tp,
            loader: &mut loader,
            manager: &mut tm,
        },
    ))
    .unwrap();
    sim.run(loader.release(&sim)).unwrap();
    loader.stop(&sim).unwrap();
    assert!(dp.idle() && tp.idle());
    sim.with_device(|m, _| {
        assert_eq!(m.rio.gsa.services.state(Image::Dsp), 0);
        assert_eq!(m.rio.gsa.services.state(Image::Tpu), 0);
        assert_eq!(m.rio.violation(), None);
        assert_eq!(m.callisto.violation(), None);
    });
}
