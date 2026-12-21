//! Priority, completion coalescing and sequence wrap.
use super::{
    CoreModel, Inject, Power, Queue, Transfer, cfg, clean, image, inject, job, open, ready,
    shutdown, world, world_with,
};
use blit::{Address, Engine};
use hw::time::us;
use qcom_rotator::{Error, Fault, Inline, Invalid, Job, Pixel, State, regs as r};
use qcom_rotator_model::ModelConfig;

#[test]
fn both_banks_can_fill_and_coalesce() {
    let s = world();
    let mut c: CoreModel<17> = open(&s, s.mmio(), &cfg(), 256).unwrap();
    let mut p = Power::default();
    s.run(super::common::bring_up(&s, &mut c, &mut p)).unwrap();
    let mut high = Vec::new();
    let mut low = Vec::new();
    for i in 0..8 {
        low.push(c.submit(&s, Queue::Low, &job(2 * i + 1)).unwrap());
        high.push(c.submit(&s, Queue::High, &job(2 * i + 2)).unwrap());
    }
    assert_eq!(c.pending(), 0xffff);
    assert_eq!(c.depth(Queue::High), 8);
    for q in [Queue::High, Queue::Low] {
        assert_eq!(c.submit(&s, q, &job(1)), Err(Invalid::Busy.into()));
    }
    assert_eq!(s.run(c.reserve(&s, &mut p, &[])), Err(Invalid::Busy.into()));
    assert_eq!(c.buffers().busy(), 0x1_ffff);
    s.advance(us(321));
    assert!(s.irq_asserted());
    let irq = c.irq_handle().take_irq().unwrap().unwrap();
    assert_eq!(irq.raw(), 3);
    let head = c.on_irq(&s, irq).unwrap();
    assert_eq!(head.tickets().collect::<Vec<_>>(), high);
    assert_eq!(c.pending(), 0xff00);
    assert_eq!(
        c.buffers().read(Address::base(0), &mut [0]),
        Err(blit::Error::Busy)
    );
    assert!(c.buffers().read(Address::base(2), &mut [0]).is_ok());
    let newer = c.submit(&s, Queue::High, &job(2)).unwrap();
    assert_eq!(newer.index(), high[0].index());
    assert!(!c.active(high[0]));
    s.advance(us(400));
    let event = c.irq_handle().take_irq().unwrap().unwrap();
    assert_eq!(event.raw() & 0x303, 0x302);
    let tail = c.on_irq(&s, event).unwrap();
    let mut expected = vec![newer];
    expected.extend(low);
    assert_eq!(tail.tickets().collect::<Vec<_>>(), expected);
    assert_eq!(c.pending(), 0);
    assert_eq!(c.buffers().busy(), 0);
    s.with_device(|m, _| {
        assert_eq!(m.frames().len(), 17);
        assert_eq!(m.frames()[0].queue, Some(Queue::High));
        assert_eq!(m.frames()[8].queue, Some(Queue::Low));
        assert_eq!(m.frames()[9].queue, Some(Queue::High));
        for &(q, d) in m.descriptors() {
            assert_eq!((d & 0x3fff) / 1024, q as u32);
            assert!((d >> 14 & 0x3ff) <= 128);
        }
    });
    shutdown(&s, c, p);
}

#[test]
fn full_counter_wrap_and_generation() {
    let s = world();
    let (mut c, p) = ready(&s);
    let request = Job::new(
        image(Pixel::Argb8888, 1, 1, 0),
        image(Pixel::Argb8888, 1, 1, 1),
        1,
    );
    let mut last = 0;
    for i in 1..=4099 {
        let t = c.submit(&s, Queue::Low, &request).unwrap();
        assert_eq!(t.index(), 8 + (i & 7));
        assert!(t.generation() > last);
        last = t.generation();
        s.advance(us(41));
        assert!(c.poll(&s).unwrap().contains(t));
        s.clear_trace();
    }
    assert_eq!(s.with_device(|m, _| m.mdss(r::ROT_CNTR.at(1, 4))), 3);
    shutdown(&s, c, p);
}

#[test]
fn software_completion_uses_a_second_packet() {
    let s = world_with(ModelConfig {
        mdss: 0x4000_0001,
        ..ModelConfig::default()
    });
    let (mut c, p) = ready(&s);
    let high = c.submit(&s, Queue::High, &job(1)).unwrap();
    let low = c.submit(&s, Queue::Low, &job(2)).unwrap();
    s.advance(us(45));
    assert!(!s.irq_asserted());
    assert_eq!(c.poll(&s).unwrap().mask(), 0);
    s.advance(us(135));
    clean(&s);
    let retired = c.poll(&s).unwrap();
    assert!(retired.contains(high) && retired.contains(low));
    s.with_device(|m, cx| {
        assert_eq!(m.frames().len(), 4);
        assert_eq!(m.mdss(r::SSPP_TPG_PATTERN_GEN_INIT_VAL), 0x1001);
        for i in 0..2 {
            let fill = &m.frames()[i * 2 + 1];
            assert_eq!(fill.transfer, Transfer::Stamp(1));
            assert_eq!(cx.read_u32_le(fill.write.segments[0].addr), 1);
            let picture = m.descriptors()[2 * i].1;
            let stamp = m.descriptors()[2 * i + 1].1;
            assert_eq!(picture >> 30, 0);
            assert_eq!(stamp >> 30, 2);
            assert_eq!(stamp & 0x3fff, (picture & 0x3fff) + (picture >> 14 & 0x3ff));
            assert!((picture >> 14 & 0x3ff) + (stamp >> 14 & 0x3ff) <= 128);
        }
    });
    shutdown(&s, c, p);
}

#[test]
fn inline_waits_for_display_and_requires_the_slice() {
    for mdss in [0x4001_0000, 0x6000_0001] {
        let s = world_with(ModelConfig {
            mdss,
            ..ModelConfig::default()
        });
        let mut c: CoreModel = open(&s, s.mmio(), &cfg(), 32 * 1024).unwrap();
        let mut p = Power::default();
        s.run(c.start(&s, &mut p)).unwrap();
        let mut request = Job::new(
            image(Pixel::Nv12, 16, 16, 0),
            image(Pixel::Nv12, 16, 16, 1),
            60,
        );
        request.destination.format.modifier = qcom_rotator::Modifier::Tiled;
        request.inline = Some(Inline::display(7));
        assert_eq!(
            s.run(c.reserve(&s, &mut p, &[request])),
            Err(Invalid::Cache.into())
        );
        request.inline = Some(Inline {
            writeback: true,
            ..Inline::display(4)
        });
        s.run(c.reserve(&s, &mut p, &[request])).unwrap();
        for i in 1..=3 {
            let t = c.submit(&s, Queue::High, &request).unwrap();
            assert_eq!(
                c.submit(&s, Queue::High, &request),
                Err(Invalid::Busy.into())
            );
            s.advance(us(300));
            assert!(c.active(t));
            assert!(!s.irq_asserted());
            assert!(s.with_device(qcom_rotator_model::Model::flush));
            assert!(s.run(c.wait(&s)).unwrap().contains(t));
            s.with_device(|m, _| {
                assert_eq!(m.mdss(r::WB_SYS_CACHE_MODE), 0x8405);
                assert_eq!(m.mdss(r::ROTTOP_OP_MODE), 0x1411);
                assert!(m.descriptors().last().unwrap().1 & (1 << 27) != 0);
                assert_eq!(m.frames().len(), i);
                assert_eq!(m.frames()[i - 1].transfer, Transfer::Opaque);
            });
        }
        s.run(c.run(&s, &mut p, &job(1))).unwrap();
        assert_eq!(s.with_device(|m, _| m.mdss(r::WB_SYS_CACHE_MODE)), 0);
        shutdown(&s, c, p);
    }
}
#[test]
fn invalid_jumps_and_lost_interrupt_edges() {
    let s = world();
    let (mut c, mut p) = ready(&s);
    inject(&s, Inject::Mute(true));
    let t = c.submit(&s, Queue::Low, &job(1)).unwrap();
    s.advance(us(80));
    assert!(!s.irq_asserted());
    assert!(c.poll(&s).unwrap().contains(t));
    let t = c.submit(&s, Queue::Low, &job(1)).unwrap();
    inject(&s, Inject::Counter(Queue::Low, 3));
    assert_eq!(c.poll(&s), Err(Error::Device(Fault::Sequence(3))));
    assert_eq!(c.state(), State::Failed);
    assert!(c.active(t));
    s.run(c.recover(&s, &mut p)).unwrap();
    assert!(!c.active(t));
    shutdown(&s, c, p);
}
