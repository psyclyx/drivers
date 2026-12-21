//! Submit and sample a solid layer.
use hw::{DmaBuffer, Segment, Window, dma::memory::Protected};
use qcom_sde::{
    Color, Config, Fill, Frame,
    color::{InverseGamma, Profile},
};
use qcom_sde::{Controller, Domain, Pipe, Plane, security::UI_STAGE};
use qcom_sde_model::{BUS, Display};
use scanout::Rect;
use sim::{DMA_BASE, Sim};
fn main() {
    let sim = Sim::new(Display::default(), DMA_BASE);
    let mut c = Controller::with_streams(
        sim.mmio(),
        Window::new(sim.mmio(), BUS),
        Config::new(dsi_model::LINK, 1),
        sim.alloc(4096, 4096),
        &[3],
    )
    .unwrap();
    sim.run(c.reset(&sim)).unwrap();
    c.configure(&sim).unwrap();
    let fills = [Fill {
        stage: 1,
        color: Color {
            red: 1023,
            green: 512,
            ..Color::BLACK
        },
        rect: Rect::new(35, 70, 200, 100),
        exterior: false,
    }];
    let lookup = core::array::from_fn(|i| u16::try_from(i * 16).unwrap());
    let curves = [lookup; 3];
    sim.run(c.commit_color(
        &sim,
        &Frame {
            fills: &fills,
            ..Frame::BLACK
        },
        &Profile {
            histogram: true,
            inverse_gamma: Some(InverseGamma {
                channels: &curves,
                strength: 3,
            }),
            ..Profile::default()
        },
    ))
    .unwrap();
    sim.with_device(|d, cx| {
        assert_eq!(d.inverse_gamma()[2], lookup);
        assert_eq!(d.sample(cx, 35, 70), Some(0xff_8000));
        assert_eq!(d.sample(cx, 235, 70), Some(0));
    });
    assert!(c.read_histogram(&mut [0; 256]).unwrap());
    let mut mon = scm_model::display::Monitor::endpoint(&sim);
    let mut bank = scm_model::display::Bank::default();
    let mut d = sim.alloc(64, 64);
    d.write_u32_le(0, 0xffaa_4433);
    d.sync_for_device(0, 64);
    sim.with_device(|m, _| m.map(&d, true)).unwrap();
    let area = Segment::new(d.bus_addr(), 64);
    let storage = [Protected::new(d, area)];
    let layer = scanout::Layer::full(scanout::Image::rgb(
        fb::Geometry::new(4, 4, 16, fb::Format::Argb8888).unwrap(),
        area,
    ));
    let frame = Frame {
        planes: &[Plane::new(Pipe::Dma, &layer, UI_STAGE)],
        ..Frame::BLACK
    };
    sim.run(c.enter_direct(&sim, &mut mon, &mut bank, scm::display::Purpose::Ui))
        .unwrap();
    sim.run(c.commit_protected(&sim, &frame, Domain::Ui, &storage, None))
        .unwrap();
    sim.with_device(|m, cx| assert_eq!(m.sample(cx, 0, 0), Some(0xaa_4433)));
    sim.run(c.stop_direct(&sim, &mut mon, &mut bank)).unwrap();
    assert_eq!(bank.changes, [false, true]);
    sim.with_device(|m, _| assert_eq!(m.violations(), []));
    println!("SDE 6.6 mixer and secure UI ok");
}
