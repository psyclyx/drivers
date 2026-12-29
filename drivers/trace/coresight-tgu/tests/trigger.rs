//! TGU trigger, layout, ownership and rearm behavior.
use coresight_tgu::{
    Controller, Error, Fault, Invalid, Limits, Program, State, Status, Unsupported,
    regs::{
        CONDITION_DECODE_STEP, CONDITION_SELECT_STEP, DEFAULT_DECODE, GROUP0, GROUP3, MAP, STRIDE,
        TGU_CONTROL,
    },
};
use coresight_tgu_model::{Fault as Inject, Model, ModelConfig};
use hw::AmbaId;
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

const LIMITS: Limits = Limits {
    steps: 3,
    conditions: 4,
    registers: 8,
    comparisons: 8,
    lines: 4,
};
const SNAP: Status = Status {
    trigger: u32::MAX,
    timer: 55,
    counter: 89,
};

#[test]
fn endpoints() {
    let mut p = Program::new(LIMITS).unwrap();
    assert_eq!(p.group(3, 0, 0, 1), Err(Invalid::Group.into()));
    assert_eq!(p.group(0, 4, 0, 1), Err(Invalid::Group.into()));
    assert_eq!(p.group(0, 0, 8, 1), Err(Invalid::Group.into()));
    assert_eq!(p.condition(0, 4, 1, 0), Err(Invalid::Condition.into()));
    assert_eq!(p.condition(3, 0, 1, 0), Err(Invalid::Condition.into()));
    assert_eq!(p.compare(8, 1, 1), Err(Invalid::Compare.into()));
    p.group(2, 3, 7, 0x5a).unwrap();
    p.condition(2, 3, 0x34, 0x23).unwrap();
    p.compare(7, 55, 89).unwrap();
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), &p);
    c.start(&h).unwrap();
    assert_eq!(c.configure(&p), Err(Invalid::State.into()));
    assert_eq!(c.irq_handle(4).err(), Some(Invalid::Line(4).into()));
    let irq = c.irq_handle(3).unwrap();
    h.with_device(|d, _| {
        assert_eq!(d.word(GROUP3.at(2, STRIDE).at(7, 4)), 0x5a);
        assert_eq!(d.word(CONDITION_DECODE_STEP.at(2, STRIDE).at(3, 4)), 0x34);
        assert_eq!(d.word(CONDITION_DECODE_STEP), DEFAULT_DECODE);
        assert_eq!(d.word(CONDITION_SELECT_STEP.at(2, STRIDE).at(3, 4)), 0x23);
        assert_eq!(d.trigger(SNAP, 0b1010_1000), 8);
        assert_eq!(d.equal(7), Some((true, true)));
        assert_eq!(d.equal(8), None);
    });
    assert_eq!(c.status(), Ok(SNAP));
    let edge = irq.take_irq().unwrap();
    assert_eq!(c.on_irq(edge), Ok((3, SNAP)));
    c.stop(&h).unwrap();
    h.with_device(|d, _| {
        assert_eq!(d.trigger(SNAP, 8), 0);
        assert!(d.block.locked());
        assert_eq!(d.block.tags(), 0);
    });
}
/// `tgu@11301000` of SM8850 has 17 words in each group (`tgu-regs = <0x11>`),
/// with three steps of four conditions and no comparators.
#[test]
fn wide_groups() {
    let limits = Limits {
        registers: 17,
        comparisons: 0,
        ..LIMITS
    };
    let mut p = Program::new(limits).unwrap();
    assert_eq!(p.group(0, 0, 17, 1), Err(Invalid::Group.into()));
    p.group(2, 3, 16, 0x5a).unwrap();
    p.group(1, 0, 16, 0xa5).unwrap();
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), &p);
    c.start(&h).unwrap();
    h.with_device(|d, _| {
        assert_eq!(d.word(hw::Reg::new(0x194 + 2 * 0x1d8 + 16 * 4)), 0x5a);
        assert_eq!(d.word(hw::Reg::new(0x74 + 0x1d8 + 16 * 4)), 0xa5);
        assert_eq!(
            d.word(CONDITION_DECODE_STEP.at(2, STRIDE).at(3, 4)),
            DEFAULT_DECODE
        );
    });
    c.stop(&h).unwrap();
    let most = Limits {
        registers: 24,
        ..LIMITS
    };
    assert!(most.valid());
    let over = Limits {
        registers: 25,
        ..LIMITS
    };
    assert_eq!(Program::new(over).err(), Some(Invalid::Shape.into()));
}
#[test]
fn unprogrammed_fields() {
    let mut p = Program::new(LIMITS).unwrap();
    p.group(1, 2, 3, u32::MAX).unwrap();
    p.condition(0, 0, 1, 55).unwrap();
    let next = Program::new(LIMITS).unwrap();
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), &p);
    c.start(&h).unwrap();
    c.stop(&h).unwrap();
    c.configure(&next).unwrap();
    c.start(&h).unwrap();
    h.with_device(|d, _| {
        next.visit(|r, v| {
            assert_eq!(d.word(r), v);
            Ok::<_, ()>(())
        })
    })
    .unwrap();
    c.stop(&h).unwrap();
}
#[test]
fn generation() {
    let mut p = Program::new(LIMITS).unwrap();
    p.group(0, 0, 0, u32::MAX).unwrap();
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), &p);
    c.start(&h).unwrap();
    let irq = c.irq_handle(0).unwrap();
    h.with_device(|d, _| d.trigger(SNAP, 1));
    let stale = irq.take_irq().unwrap();
    c.suspend(&h).unwrap();
    h.with_device(|d, _| d.inject(Inject::PowerLoss));
    c.resume(&h).unwrap();
    assert_eq!(c.on_irq(stale), Err(Invalid::Stale.into()));
    assert_eq!(
        c.on_irq(irq.take_irq().unwrap()),
        Err(Invalid::Stale.into())
    );
    h.with_device(|d, _| {
        assert_eq!(d.word(GROUP0), u32::MAX);
        d.inject(Inject::Halt);
    });
    assert_eq!(c.status(), Err(Fault::Inactive.into()));
    c.stop(&h).unwrap();
}
#[test]
fn interrupted() {
    let mut p = Program::new(LIMITS).unwrap();
    p.group(0, 0, 0, 4).unwrap();
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), &p);
    h.with_device(|d, _| d.inject(Inject::Ignore(GROUP0.offset)));
    assert_eq!(c.start(&h), Err(Fault::Write(GROUP0.offset).into()));
    assert_eq!(c.state(), State::Failed);
    h.with_device(|d, _| {
        assert_eq!(d.word(TGU_CONTROL), 0);
        assert!(d.block.locked());
    });
    c.stop(&h).unwrap();
    c.start(&h).unwrap();
    h.with_device(|d, _| d.inject(Inject::Ignore(TGU_CONTROL.offset)));
    assert!(c.stop(&h).is_err());
    h.with_device(|d, _| assert_eq!(d.block.tags(), 2));
    c.stop(&h).unwrap();
    h.with_device(|d, _| assert_eq!(d.block.tags(), 0));
}
#[test]
fn busy_and_identity() {
    let p = Program::new(LIMITS).unwrap();
    let h = Sim::new(
        Model::new(ModelConfig {
            enabled: true,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut c = Controller::with_identity(h.mmio(), &p, Some(AmbaId(0x000b_b966)));
    assert_eq!(c.start(&h), Err(Unsupported::Identity.into()));
    let mut c = Controller::with_identity(h.mmio(), &p, Some(AmbaId(0x000b_b999)));
    assert_eq!(c.start(&h), Err(Fault::Busy.into()));
    c.stop(&h).unwrap();
    h.with_device(|d, _| {
        assert_eq!(d.word(TGU_CONTROL), 1);
        assert_eq!(d.block.tags(), 0);
    });
}
#[test]
fn contested() {
    let p = Program::new(LIMITS).unwrap();
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), &p);
    c.start(&h).unwrap();
    let irq = c.irq_handle(2).unwrap();
    h.with_device(|d, _| d.inject(Inject::Management(coresight_model::Fault::Tags(3))));
    assert_eq!(
        irq.take_irq(),
        Err(Fault::Component(coresight::Fault::Lost(3).into()).into())
    );
    assert!(c.stop(&h).is_err());
    h.with_device(|d, _| {
        assert_eq!(d.block.tags(), 3);
        assert_eq!(d.word(TGU_CONTROL), 1);
        d.vanish();
    });
    assert_eq!(irq.take_irq(), Err(Error::Gone));
}
#[test]
fn cross_trigger() {
    use coresight_cti::{Controller as Cti, Direction, Wiring};
    use coresight_cti_model::{Model as Link, ModelConfig as LinkConfig};
    let mut p = Program::new(LIMITS).unwrap();
    p.compare(1, 55, 89).unwrap();
    let h = Sim::new(Model::default(), DMA_BASE);
    let s = Sim::new(
        Link::new(LinkConfig {
            latched: 2,
            ..LinkConfig::default()
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(h.mmio(), &p);
    let mut link = Cti::new(
        s.mmio(),
        Wiring {
            inputs: 8,
            outputs: 2,
            filtered: 0,
            channels: 15,
        },
    );
    link.start(&s).unwrap();
    link.connect(&s, Direction::Output, 1, 2).unwrap();
    link.connect(&s, Direction::Input, 3, 2).unwrap();
    c.start(&h).unwrap();
    let edges = h.with_device(|d, _| d.trigger(SNAP, 8));
    s.with_device(|d, _| {
        d.triggers(u32::from(edges));
        d.triggers(0);
        assert_eq!(d.pending(), 2);
    });
    link.acknowledge(&s, 1).unwrap();
    assert_eq!(s.with_device(|d, _| d.pending()), 0);
    c.stop(&h).unwrap();
    link.stop(&s).unwrap();
}
proptest! {
    #[test]
    fn no_alias(steps in 1u8..=8,conditions in 1u8..=4,registers in 1u8..=24,comparisons in 0u8..=8){
        let p=Program::new(Limits{steps,conditions,registers,comparisons,lines:0}).unwrap();
        let mut offsets=std::collections::BTreeSet::new();
        p.visit(|r,_|{
            prop_assert!(r.offset<0xf00);
            prop_assert!(offsets.insert(r.offset));
            prop_assert!(hw::regmap::lookup(&MAP,r.offset).is_some());
            Ok(())
        })?;
        prop_assert_eq!(offsets.len(),usize::from(steps)*(4*usize::from(registers)+2*usize::from(conditions))+2*usize::from(comparisons));
    }
}
