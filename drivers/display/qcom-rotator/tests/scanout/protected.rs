//! The rotator and display share protected pixels while their separate
//! v500 stream routes change. No intermediate access by the host.
use super::{
    Config, Controller, DISPLAY, Display, Frame, Interface, Layer, Mode, Model, ModelConfig, Pipe,
    Pipeline, Plane, Power, VBIF_BASE, check_pixels, rotation,
};
use hw::{
    BusAddr, DmaBuffer, Hal, Segment, Window,
    dma::{
        Remap,
        memory::{Memory, Protected, Unmapped},
    },
};
use qcom_sde::{Controller as Sde, Domain as Surface};
use qcom_secure_buffer::{Config as Policy, Controller as Assign, Vm};
use qcom_secure_buffer_model::Model as Firmware;
use scm::{
    display::{Bank, Purpose},
    memory::{CP_CAMERA_PREVIEW, CP_PIXEL, Region},
};
use scm_model::display::Monitor;
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use smmu_v2::{
    Config as MmuConfig, Controller as Smmu, Domain, Policy as RoutePolicy, Route, Stream,
};
use smmu_v2_model::{BYTES, FIRST, Model as Tcu};

type D = SimDma<Pipeline>;
type World = Sim<Pipeline>;
type Host = Smmu<SimMmio<Tcu>>;
type Tables = Domain<SimDma<Tcu>, 4>;

fn fabric() -> (Sim<Tcu>, Host) {
    let tcu = Sim::new(Tcu::default(), BusAddr(0x1_0000_0000));
    let mut c = Smmu::new(tcu.mmio(), MmuConfig::v500(BYTES));
    tcu.run(c.start(&tcu)).unwrap();
    (tcu, c)
}
struct Context {
    pages: Tables,
    stream: Stream,
    bank: u8,
}
impl Context {
    fn new(tcu: &Sim<Tcu>, host: &Host, bank: u8) -> Self {
        let mut pages = Domain::new(tcu.alloc(4096, 4096), host.domain(bank).unwrap()).unwrap();
        for _ in 0..3 {
            assert!(pages.give(tcu.alloc(4096, 4096)).is_ok());
        }
        Self {
            pages,
            stream: Stream::exact(FIRST + u16::from(bank)),
            bank,
        }
    }
    fn sid(&self) -> u32 {
        u32::from(self.stream.id)
    }
    fn attached(&self, host: &Host) -> bool {
        host.lookup(self.stream.id)
            .unwrap()
            .is_some_and(|(_, m)| m.route == Route::Translate(self.bank) && m.stream == self.stream)
    }
    fn port<'a>(&'a self, host: &'a mut Host) -> Port<'a> {
        Port { host, ctx: self }
    }
}
struct Port<'a> {
    host: &'a mut Host,
    ctx: &'a Context,
}
impl Bank for Port<'_> {
    type Error = smmu_v2::Error;
    async fn attach<H: Hal + ?Sized>(&mut self, h: &H, enabled: bool) -> smmu_v2::Result<()> {
        if enabled {
            self.host
                .attach(h, self.ctx.stream, &self.ctx.pages, RoutePolicy::DEFAULT)
                .await
        } else if self.host.lookup(self.ctx.stream.id)?.is_some() {
            self.host.detach(h, self.ctx.stream).await
        } else {
            Ok(())
        }
    }
}

fn run_granted(vm: Vm, body: impl FnOnce(&World, [D; 2]) -> [D; 2]) {
    let s = Sim::new(
        Pipeline {
            rot: Model::new(ModelConfig {
                mdss: 0x6006_0000,
                ..ModelConfig::default()
            }),
            out: Display::default(),
        },
        DMA_BASE,
    );
    let mut pages = core::array::from_fn(|_| s.alloc(4096, 4096));
    for n in 0..6 {
        pages[0].write_u32_le(n * 4, 0xffab_cd00 | n as u32);
    }
    pages[0].sync_for_device(0, 4096);
    let areas = pages.each_ref().map(|d| Region {
        base: d.bus_addr().0,
        size: 4096,
    });
    let config = Policy::LINUX;
    let host = [config.grant(Vm::Host)];
    let grant = [config.grant(vm)];
    let mut fw = Firmware::new(&s, &areas, &host);
    let mut controller = Assign::new(s.alloc(4096, 4096), &areas, &host, config).unwrap();
    s.run(controller.assign(&mut fw, &s, &grant)).unwrap();
    for (i, r) in areas.iter().enumerate() {
        assert!(!controller.page_accessible(r.base));
        assert_eq!(fw.firmware.grants(i), grant);
    }
    let [input, out] = body(&s, pages);
    s.run(controller.stop(&mut fw, &s)).unwrap();
    assert!(controller.page_accessible(input.bus_addr().0));
    assert!(controller.page_accessible(out.bus_addr().0));
    out.sync_for_cpu(0, 4096);
    assert_eq!(out.read_u32_le(0), 0xff03_cdab);
}

fn protected(s: &World, pages: [D; 2], iovas: [BusAddr; 2]) -> [Protected<D>; 2] {
    let mut it = iovas.into_iter();
    pages.map(|mut d| {
        let addr = it.next().unwrap();
        let view = Remap::new(&mut d, addr).ok().unwrap();
        s.with_device(|p, _| {
            p.rot.map_protected(&view).unwrap();
            p.out.map(&view, true).unwrap();
        });
        Protected::new(d, Segment::new(addr, 4096))
    })
}
fn display(
    s: &World,
    ctx: &Context,
) -> Sde<Window<SimMmio<Pipeline>>, Window<SimMmio<Pipeline>>, D> {
    let mut c = Sde::with_streams(
        Window::new(s.mmio(), DISPLAY),
        Window::new(s.mmio(), DISPLAY + qcom_sde_model::BUS),
        qcom_sde::Config::new(dsi_model::LINK, 0),
        s.alloc(4096, 4096),
        &[ctx.sid()],
    )
    .unwrap();
    s.run(c.reset(s)).unwrap();
    c.configure(s).unwrap();
    c
}
fn commit<M: hw::Mmio, V: hw::Mmio>(
    s: &World,
    c: &mut Sde<M, V, D>,
    world: Surface,
    frames: &[Protected<D>; 2],
) {
    let area = Segment::new(frames[1].iova(), 24);
    let image = rotation().destination.format.scanout(2, 3, area).unwrap();
    let layer = Layer::full(image);
    let frame = Frame {
        planes: &[Plane::new(Pipe::Vig, &layer, 0)],
        ..Frame::BLACK
    };
    s.run(c.commit_protected(s, &frame, world, frames, None))
        .unwrap();
    check_pixels(s);
    s.with_device(|p, _| assert!(p.rot.frames()[0].protected));
}
fn policy() -> Config {
    Config::new(Mode::RegisterDma, Interface::new(2, 4))
}

#[test]
fn simultaneous_camera_contexts_drain_independently() {
    run_granted(Vm::CameraPreview, |s, pages| {
        let (tcu, mut host) = fabric();
        let a = Context::new(&tcu, &host, 0);
        let b = Context::new(&tcu, &host, 1);
        for ctx in [&a, &b] {
            tcu.run(ctx.port(&mut host).attach(&tcu, true)).unwrap();
        }
        let bases = pages.each_ref().map(DmaBuffer::bus_addr);
        let frames = protected(s, pages, bases);
        let mut rot = Controller::camera(
            s.mmio(),
            Window::new(s.mmio(), VBIF_BASE),
            policy(),
            frames,
            None::<Unmapped>,
            s.alloc(4096, 4096),
            a.sid(),
        )
        .unwrap();
        let mut screen = display(s, &b);
        let mut power = Power::default();
        let mut rotation_vm = Monitor::endpoint(s);
        let mut display_vm = Monitor::endpoint(s);
        s.run(rot.start(s, &mut power)).unwrap();
        s.run(rot.enter_camera(s, &mut rotation_vm, &mut a.port(&mut host)))
            .unwrap();
        assert!(!a.attached(&host) && b.attached(&host));
        assert_eq!(rotation_vm.firmware.vmid, CP_CAMERA_PREVIEW);
        s.run(rot.run(s, &mut power, &rotation())).unwrap();
        s.run(screen.enter_direct(s, &mut display_vm, &mut b.port(&mut host), Purpose::Camera))
            .unwrap();
        assert!(!a.attached(&host) && !b.attached(&host));
        assert_eq!(display_vm.firmware.vmid, CP_CAMERA_PREVIEW);
        s.run(rot.stop_camera(s, &mut power, &mut rotation_vm, &mut a.port(&mut host)))
            .unwrap();
        assert!(a.attached(&host) && !b.attached(&host));
        assert_eq!(rotation_vm.firmware.vmid, CP_PIXEL);
        let (frames, _, _) = rot.into_camera_buffers();
        commit(s, &mut screen, Surface::Camera, &frames);
        s.run(screen.stop_direct(s, &mut display_vm, &mut b.port(&mut host)))
            .unwrap();
        assert!(a.attached(&host) && b.attached(&host));
        assert_eq!(display_vm.firmware.vmid, CP_PIXEL);
        tcu.run(host.stop(&tcu)).unwrap();
        frames.map(Protected::into_inner)
    });
}

#[test]
fn protected_pixel_iovas_follow_distinct_v500_page_tables() {
    use iommu::{Invalidate, Prot, lease::Mapping};
    use sim::DmaFault;
    use smmu_v2_model::dma_pages;
    run_granted(Vm::Pixel, |s, pages| {
        let (tcu, mut host) = fabric();
        let mut a = Context::new(&tcu, &host, 0);
        let mut b = Context::new(&tcu, &host, 1);
        let iova = [BusAddr(0x1_0000), BusAddr(0x2_0000)];
        let [input, output] = pages.each_ref().map(DmaBuffer::bus_addr);
        let rotation_map = [
            Mapping {
                iova: iova[0].0,
                pa: input.0,
                len: 4096,
                prot: Prot::READ,
            },
            Mapping {
                iova: iova[1].0,
                pa: output.0,
                len: 4096,
                prot: Prot::RW,
            },
        ];
        let display_map = [Mapping {
            prot: Prot::READ,
            ..rotation_map[1]
        }];
        for (ctx, maps) in [(&mut a, &rotation_map[..]), (&mut b, &display_map[..])] {
            for m in maps {
                ctx.pages.map(&tcu, m.iova, m.pa, m.len, m.prot).unwrap();
            }
            tcu.run(ctx.port(&mut host).attach(&tcu, true)).unwrap();
        }
        let frames = protected(s, pages, iova);
        let mut rot = Controller::protected(
            s.mmio(),
            Window::new(s.mmio(), VBIF_BASE),
            policy(),
            frames,
            None::<Unmapped>,
        )
        .unwrap();
        let mut screen = display(s, &b);
        let mut power = Power::default();
        let route = dma_pages(&tcu, &mut host, a.stream.id, &rotation_map).unwrap();
        s.with_bus(|bus| route.install(bus));
        s.with_bus(|bus| {
            assert_eq!(
                bus.try_write(iova[0], &[0]),
                Err(DmaFault::Rejected(iova[0]))
            );
            assert_eq!(
                bus.try_read(input, &mut [0]),
                Err(DmaFault::Rejected(input))
            );
        });
        s.run(rot.start(s, &mut power)).unwrap();
        s.run(rot.run(s, &mut power, &rotation())).unwrap();
        s.run(rot.stop(s, &mut power)).unwrap();
        s.with_bus(sim::Bus::clear_dma_route);
        let (frames, _) = rot.into_buffers();
        let route = dma_pages(&tcu, &mut host, b.stream.id, &display_map).unwrap();
        s.with_bus(|bus| route.install(bus));
        s.with_bus(|bus| {
            assert_eq!(
                bus.try_read(iova[0], &mut [0]),
                Err(DmaFault::Rejected(iova[0]))
            );
            assert_eq!(
                bus.try_write(iova[1], &[0]),
                Err(DmaFault::Rejected(iova[1]))
            );
        });
        commit(s, &mut screen, Surface::Pixel, &frames);
        s.run(screen.stop(s)).unwrap();
        s.with_bus(sim::Bus::clear_dma_route);
        for (ctx, addresses) in [(&mut a, &iova[..]), (&mut b, &iova[1..])] {
            for base in addresses {
                let flush = ctx.pages.unmap(base.0, 4096).unwrap();
                tcu.run(host.invalidate(&tcu, &flush)).unwrap();
                ctx.pages.flushed(flush);
            }
        }
        tcu.run(host.stop(&tcu)).unwrap();
        frames.map(Protected::into_inner)
    });
}
