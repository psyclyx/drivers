//! Register DMA execution, failure injection and recovery.
mod common;
use blit::{Address, Engine, Storage};
use common::{Core, alloc, cfg, image, job, open, world, world_with};
use hw::{Kind, Window, time::us};
use qcom_rotator::{
    Controller, Error, Fault, Field, Format, Image, Invalid, Job, Mode, Modifier, Pixel, Queue,
    Remap, State, Vote, Wait, regs as r,
};
use qcom_rotator_model::{Fault as Inject, Model, ModelConfig, Power, Transfer, VBIF_BASE};
use scanout::{Rect, Transform};
use sim::{Sim, SimMmio};

type World = Sim<Model>;
type CoreModel<const N: usize = 4> = Core<SimMmio<Model>, N>;
fn ready(s: &World) -> (CoreModel, Power) {
    let mut c = open(s, s.mmio(), &cfg(), 4096).unwrap();
    let mut p = Power::default();
    s.run(common::bring_up(s, &mut c, &mut p)).unwrap();
    (c, p)
}
fn inject(s: &World, fault: Inject) {
    s.with_device(|m, _| m.inject(fault));
}
fn clean(s: &World) {
    s.with_device(|m, _| assert_eq!(m.errors(), &[] as &[&str]));
}
fn shutdown<const N: usize>(s: &World, mut c: CoreModel<N>, mut p: Power) {
    s.run(c.stop(s, &mut p)).unwrap();
    assert_eq!(c.pending(), 0);
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(p.vote, Vote::OFF);
    clean(s);
}
#[test]
fn register_dma_real_pixels() {
    let s = world();
    let (mut c, p) = ready(&s);
    let irq = c.irq_handle();
    assert_eq!(irq.take_irq(), Ok(None));
    c.buffers()
        .write(Address::base(0), &[1, 2, 3, 255])
        .unwrap();
    let t = c.submit(&s, Queue::High, &job(1)).unwrap();
    assert!(c.active(t));
    assert_eq!(c.buffers().busy(), 3);
    s.advance(us(50));
    clean(&s);
    assert!(s.irq_asserted());
    let event = irq.take_irq().unwrap().unwrap();
    assert_eq!(event.raw(), 2);
    assert!(event.sources().contains(r::Interrupts::HIGH1));
    assert!(c.on_irq(&s, event).unwrap().contains(t));
    assert!(!s.irq_asserted());
    assert_eq!(c.buffers().busy(), 0);
    let mut first = [0; 4];
    c.buffers().read(Address::base(1), &mut first).unwrap();
    assert_eq!(first, [3, 2, 1, 255]);
    let next = c.submit(&s, Queue::High, &job(1)).unwrap();
    assert_eq!(c.on_irq(&s, event).unwrap().mask(), 0);
    assert!(c.active(next));
    assert!(s.run(c.wait(&s)).unwrap().contains(next));
    s.with_device(|m, _| {
        assert_eq!(m.frames().len(), 2);
        assert_eq!(m.frames()[0].transfer, Transfer::Linear);
        assert_eq!(m.mdss(r::WB_DST_WRITE_CONFIG), 0x600);
        assert_eq!(m.mdss(r::SSPP_CDP_CNTL), 9);
        assert_eq!(m.mdss(r::WB_CREQ_LUT_0.at(1, 4)), 0x3487);
        assert_eq!(m.mdss(r::WB_UBWC_STATIC_CTRL), 0x121);
    });
    shutdown(&s, c, p);
}

#[path = "device/frames.rs"]
mod frames;
#[path = "device/lifecycle.rs"]
mod lifecycle;
#[path = "device/queues.rs"]
mod queues;

#[path = "device/security.rs"]
mod security;
