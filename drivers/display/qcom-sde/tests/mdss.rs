//! One level parent for concurrently completing MDSS children.
use hw::{Window, time::us};
use probe::{Faulty, Removal, audit, query};
use proptest::prelude::*;
use qcom_rotator::{
    Config as RotConfig, Controller as Rotator, Format, Image, Interface, Job, Mode, Pixel, Queue,
};
use qcom_rotator_model::{Model, ModelConfig, Power, VBIF_BASE};
use qcom_sde::{
    Config, Error, Frame,
    mdss::{Irq, IrqHandle, Sources},
    regs,
};
use qcom_sde_model::{Display, bind};
use sim::{DMA_BASE, Sim};

#[test]
fn three_live_children() {
    let display = Sim::new(Display::default(), DMA_BASE);
    let serial = Sim::new(qcom_dsi_model::Host::default(), DMA_BASE);
    let mut ctl = bind(display.mmio(), Config::new(dsi_model::LINK, 0)).unwrap();
    let mdss = ctl.revision().unwrap();
    let engine = Sim::new(
        Model::new(ModelConfig {
            mdss,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let host_cfg = qcom_dsi::Config::new(dsi_model::LINK, 12, 8);
    let mut dsi = qcom_dsi::Controller::new(serial.mmio(), host_cfg).unwrap();
    let buffers = core::array::from_fn::<_, 2, _>(|_| engine.alloc(256, 64));
    engine.with_device(|d, _| {
        for b in &buffers {
            d.map(b).unwrap();
        }
    });
    let mut rot = Rotator::new(
        engine.mmio(),
        Window::new(engine.mmio(), VBIF_BASE),
        RotConfig::new(Mode::RegisterDma, Interface::new(2, 4)),
        buffers,
        None,
    )
    .unwrap();
    let mut power = Power::default();
    let image = |id| {
        Image::new(
            Format::linear(Pixel::Argb8888),
            4,
            4,
            blit::Storage::one(id),
        )
    };
    let job = Job::new(image(0), image(1), 30);
    engine.run(rot.start(&engine, &mut power)).unwrap();
    engine
        .run(rot.reserve(&engine, &mut power, &[job]))
        .unwrap();
    serial.run(dsi.stop(&serial)).unwrap();
    dsi.start(&serial).unwrap();
    dsi.interrupts(true).unwrap();
    dsi.stream(&serial, true).unwrap();
    display.run(ctl.reset(&display)).unwrap();
    ctl.configure(&display).unwrap();
    let children = Sources::MDP.with(Sources::DSI0).with(Sources::ROTATOR);
    let parent = IrqHandle::new(display.mmio(), children);
    let sample = || {
        display.with_device(|out, _| {
            out.external(Sources::ROTATOR, engine.irq_asserted());
            out.external(Sources::DSI0, serial.irq_asserted());
        });
        parent.take_irq().unwrap()
    };

    let issued = rot.submit(&engine, Queue::High, &job).unwrap();
    engine.advance(us(100));
    serial.with_device(|d, _| d.vblank());
    ctl.submit(&display, &Frame::BLACK).unwrap();
    let event = sample();
    assert_eq!(event.pending, children);
    assert!(event.unassigned.is_empty());
    assert_eq!(sample(), event);
    let mut routes = event.pending.into_iter();
    assert_eq!(routes.next(), Some(Sources::MDP));
    let frame = ctl.irq_handle().take_irq().unwrap();
    assert!(ctl.on_irq(&display, frame).unwrap());
    assert_eq!(sample().pending, children.without(Sources::MDP));
    assert_eq!(routes.next(), Some(Sources::DSI0));
    assert!(dsi.take_irq().unwrap().unwrap().video);
    assert_eq!(sample().pending, Sources::ROTATOR);
    assert_eq!(routes.next(), Some(Sources::ROTATOR));
    let done = rot.irq_handle().take_irq().unwrap().unwrap();
    assert!(rot.on_irq(&engine, done).unwrap().contains(issued));
    assert_eq!(routes.next(), None);
    assert!(sample().pending.is_empty());
    assert!(!display.irq_asserted());
    display.run(ctl.stop(&display)).unwrap();
    serial.run(dsi.stop(&serial)).unwrap();
    engine.run(rot.stop(&engine, &mut power)).unwrap();
}

#[test]
fn summary_read_is_nondestructive_and_removal_safe() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let unknown = Sources::line(31).unwrap();
    s.with_device(|d, _| d.external(unknown.with(Sources::DSI1), true));
    for after in [0, 1] {
        let removal = Removal::after(after);
        let m = Faulty::new(s.mmio(), &removal);
        let h = IrqHandle::new(m, Sources::DSI1);
        s.clear_trace();
        let status = h.take_irq();
        if after == 0 {
            assert_eq!(status, Err(Error::Gone));
            assert_eq!(removal.lost_reads(), 1);
        } else {
            assert_eq!(
                status,
                Ok(Irq {
                    pending: Sources::DSI1,
                    unassigned: unknown
                })
            );
            let trace = s.records();
            assert_eq!(query::reads(&trace, regs::HW_INTR_STATUS.offset).count(), 1);
            assert_eq!(audit::fences(&trace, regs::SDE).count(), 0);
            assert_eq!(audit::sync(&trace, regs::SDE).count(), 0);
        }
        assert_eq!(removal.accesses(), 1);
        assert!(s.irq_asserted());
    }
}

proptest! {
    #[test]
    fn delivery_order(raw in any::<u32>(), mask in any::<u32>(), bit in any::<u32>()){
        prop_assert_eq!(Sources::line(bit),1u32.checked_shl(bit).map(Sources));
        let status=Irq::decode(Sources(raw),Sources(mask));
        let mut iter=status.pending.into_iter();
        for i in core::iter::once(0).chain((1..32).rev()){
            if raw & mask & (1<<i) !=0 { prop_assert_eq!(iter.next(),Some(Sources(1<<i))); }
        }
        prop_assert_eq!(iter.next(),None);
        prop_assert_eq!(status.unassigned.0,raw & !mask);
    }
}
