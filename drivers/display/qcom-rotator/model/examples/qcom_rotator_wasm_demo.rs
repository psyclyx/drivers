//! Rotate and mirror two frames on one simulated register DMA engine.
use blit::{Address, Engine, Storage};
use hw::{Window, time::us};
use qcom_rotator::{Config, Controller, Format, Image, Interface, Job, Mode, Pixel, Queue};
use qcom_rotator_model::{Model, ModelConfig, Power, VBIF_BASE};
use sim::{DMA_BASE, Sim};
fn main() {
    let sim = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let buffers: [_; 3] = core::array::from_fn(|_| {
        let d = sim.alloc(64, 64);
        sim.with_device(|m, _| m.map(&d)).unwrap();
        d
    });
    let mut power = Power::default();
    let cfg = Config::new(Mode::RegisterDma, Interface::new(2, 6));
    let mut core = Controller::new(
        sim.mmio(),
        Window::new(sim.mmio(), VBIF_BASE),
        cfg,
        buffers,
        None,
    )
    .unwrap();
    let caps = sim.run(core.start(&sim, &mut power)).unwrap();
    let make = |w, h, id| Image::new(Format::linear(Pixel::Argb8888), w, h, Storage::one(id));
    let src = make(3, 2, 0);
    let mut rotate = Job::new(src, make(2, 3, 1), 60);
    rotate.transform.rotate = true;
    let mut reflect = Job::new(src, make(3, 2, 2), 60);
    reflect.transform.reflect_x = true;
    let vote = sim
        .run(core.reserve(&sim, &mut power, &[rotate, reflect]))
        .unwrap();
    let input: Vec<_> = (1u8..=6).flat_map(|n| [n, 0, 0, 255]).collect();
    core.buffers().write(Address::base(0), &input).unwrap();
    let low = core.submit(&sim, Queue::Low, &reflect).unwrap();
    let high = core.submit(&sim, Queue::High, &rotate).unwrap();
    sim.advance(us(100));
    let event = core.irq_handle().take_irq().unwrap().unwrap();
    let batch = core.on_irq(&sim, event).unwrap();
    assert_eq!(batch.tickets().collect::<Vec<_>>(), [high, low]);
    for (port, expected) in [(1, [4, 1, 5, 2, 6, 3]), (2, [3, 2, 1, 6, 5, 4])] {
        let mut bytes = [0; 24];
        core.buffers()
            .read(Address::base(port), &mut bytes)
            .unwrap();
        let samples = core::array::from_fn(|i| bytes[i * 4]);
        assert_eq!(samples, expected);
    }
    sim.run(core.stop(&sim, &mut power)).unwrap();
    let secure = core::array::from_fn::<_, 2, _>(|_| {
        use hw::{DmaBuffer, Segment, dma::memory::Protected};
        let d = sim.alloc(64, 64);
        sim.with_device(|m, _| m.map_protected(&d)).unwrap();
        let segment = Segment::new(d.bus_addr(), 64);
        Protected::new(d, segment)
    });
    let mut route = scm_model::display::Monitor::endpoint(&sim);
    let mut bank = scm_model::display::Bank::default();
    let mut camera = Controller::camera(
        sim.mmio(),
        Window::new(sim.mmio(), VBIF_BASE),
        cfg,
        secure,
        None::<hw::dma::memory::Unmapped>,
        sim.alloc(4, 4),
        7,
    )
    .unwrap();
    sim.run(camera.start(&sim, &mut power)).unwrap();
    sim.run(camera.enter_camera(&sim, &mut route, &mut bank))
        .unwrap();
    sim.run(camera.run(&sim, &mut power, &rotate)).unwrap();
    sim.run(camera.stop_camera(&sim, &mut power, &mut route, &mut bank))
        .unwrap();
    assert_eq!(bank.changes, [false, true]);
    assert_eq!(route.calls.len(), 2);
    assert!(sim.with_device(|m, _| m.frames().last().unwrap().protected));
    assert!(sim.with_device(|m, _| m.errors().is_empty()));
    println!(
        "R3 {:#x}, {} Hz, two queues retired with IRQ {:#x}, secure preview complete",
        caps.top(),
        vote.vote.hz,
        event.raw()
    );
}
