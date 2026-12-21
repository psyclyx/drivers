//! Composite one shared sprite onto two backgrounds, then retire both jobs.
use blit::{Address, Engine, Rect, Storage};
use exynos_g2d::{Config, Controller, Family, Format, Image, Job, Layer, Pixel, regs};
use exynos_g2d_model::{Model, ModelConfig, Power};
use hw::time::us;
use sim::{DMA_BASE, Sim};

fn main() {
    protected();
    let sim = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let images = core::array::from_fn(|_| {
        let d = sim.alloc(64, 64);
        sim.with_device(|m, _| m.map(&d)).unwrap();
        d
    });
    let lists = sim.alloc(2 * regs::BYTES, 64);
    sim.with_device(|m, _| m.lists(&lists)).unwrap();
    let mut engine =
        Controller::<_, _, 3, 2>::new(sim.mmio(), Config::new(Family::Zuma), images, lists)
            .unwrap();
    let mut power = Power::default();
    let version = sim.run(engine.start(&sim, &mut power)).unwrap();
    let image = |w, h, id| Image::new(Format::linear(Pixel::Argb8888), w, h, Storage::one(id));
    let sprite = Layer::image(image(2, 1, 0), Rect::new(1, 1, 2, 1));
    let mut mirror = sprite;
    mirror.transform.reflect_x = true;
    let canvas = Rect::from_size(4, 3);
    let bg = [0xff00_00ff, 0xff12_3400];
    let normal = [Layer::solid(bg[0], canvas), sprite];
    let mirrored = [Layer::solid(bg[1], canvas), mirror];
    let jobs = [
        Job::new(image(4, 3, 1), &normal, 60),
        Job::new(image(4, 3, 2), &mirrored, 60),
    ];
    let vote = sim.run(engine.reserve(&sim, &mut power, &jobs)).unwrap();
    let colors = [0xff71_2890u32, 0xffcb_ab12];
    let bytes: Vec<_> = colors.into_iter().flat_map(u32::to_le_bytes).collect();
    engine.buffers().write(Address::base(0), &bytes).unwrap();
    let tickets = jobs.map(|job| engine.submit(&sim, &job).unwrap());
    sim.advance(us(120));
    let event = engine.irq_handle().take_irq().unwrap().unwrap();
    let done = engine.on_irq(&sim, event).unwrap();
    assert!(tickets.into_iter().all(|t| done.contains(t)));
    for (i, &background) in bg.iter().enumerate() {
        let mut bytes = [0; 48];
        engine
            .buffers()
            .read(Address::base(1 + i as u8), &mut bytes)
            .unwrap();
        let mut expected = [background; 12];
        expected[5] = colors[i];
        expected[6] = colors[1 - i];
        let pixels = core::array::from_fn(|n| {
            u32::from_le_bytes(bytes[n * 4..n * 4 + 4].try_into().unwrap())
        });
        assert_eq!(pixels, expected);
    }
    let counts = sim.with_device(|m, _| {
        assert_eq!(m.errors(), &[] as &[&str]);
        m.frames().iter().map(|j| j.pairs.len()).collect::<Vec<_>>()
    });
    sim.run(engine.stop(&sim, &mut power)).unwrap();
    println!(
        "G2D {version:#x}, {} Hz, {counts:?} pairs, completion mask {:#x}",
        vote.hz,
        done.mask()
    );
}

fn protected() {
    use exynos_g2d_model::MONITOR;
    use hw::{DmaBuffer, Segment, Window, dma::memory::Protected};
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let images = core::array::from_fn(|_| {
        let d = s.alloc(64, 64);
        s.with_device(|m, _| m.map_protected(&d)).unwrap();
        let window = Segment::new(d.bus_addr(), 64);
        Protected::new(d, window)
    });
    let command = s.alloc(regs::BYTES, 64);
    s.with_device(|m, _| m.lists(&command)).unwrap();
    let monitor = smccc_model::Conduit::new(&s, Window::new(s.mmio(), MONITOR));
    let mut c = Controller::<_, _, 2, 1, _, _>::protected(
        s.mmio(),
        Config::new(Family::Zuma),
        images,
        command,
        monitor,
    )
    .unwrap();
    let mut power = Power::default();
    s.run(c.start(&s, &mut power)).unwrap();
    let target = |index| Image::new(Format::linear(Pixel::Argb8888), 4, 4, Storage::one(index));
    let rect = Rect::from_size(4, 4);
    let layers = [Layer::image(target(0), rect)];
    s.run(c.run(&s, &mut power, &Job::new(target(1), &layers, 60)))
        .unwrap();
    s.run(c.stop(&s, &mut power)).unwrap();
    s.with_device(|m, _| {
        assert!(!m.monitor().engine());
        assert_eq!(m.frames()[0].protection, 0x100_0002);
        println!(
            "Protected G2D mask {:#x}, {} monitor calls",
            m.frames()[0].protection,
            m.monitor().calls().len()
        );
    });
}
