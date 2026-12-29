//! TPDM signals, counters and programmable data set limits.
use coresight::{
    TraceId,
    regs::{CLAIMCLR, CLAIMSET},
};
use coresight_tpda::{Combined, Config, Controller as Aggregator, Format};
use coresight_tpda_model::{Dataset, Model as Link};
use coresight_tpdm::{
    Bank, Basic, Caps, Continuous, Controller, Counters, Datasets, Discrete, Fault, General,
    Integration, Invalid, Lanes, Msrs, Options, Part, Program, Selector, State, Support, Tenure,
    Trigger, Unsupported,
    regs::{
        TPDM_CLK_CTRL, TPDM_CMB_CR, TPDM_CMB_MARKR, TPDM_CMB_MSR, TPDM_CMB_READCTL, TPDM_CMB_TIER,
        TPDM_CMB_XPR, TPDM_DSB_CA_SELECT, TPDM_DSB_CR, TPDM_DSB_EDCR, TPDM_DSB_MSR, TPDM_DSB_TIER,
        TPDM_GPR_CR, TPDM_TC_TRIG_HI,
    },
    wire,
};
use coresight_tpdm_model::{Fault as Event, Model, ModelConfig};
use hw::AmbaId;
use probe::query;
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

fn binding(options: Options) -> Integration {
    Integration {
        identity: Some(AmbaId(0x000b_b968)),
        options,
    }
}
fn sim() -> Sim<Model> {
    Sim::new(
        Model::new(ModelConfig::default().datasets(Datasets(0x7e))),
        DMA_BASE,
    )
}
proptest! {
    #[test]fn limits(devid in any::<u32>(),pid in any::<u8>()){
        let c=Caps::decode(pid,0x3b,devid);
        prop_assert_eq!(c.datasets.0,pid&127);
        prop_assert_eq!(c.revision,3);
        prop_assert_eq!(c.mask(Bank::Basic).count_ones(),(devid>>6&31)+1);
        prop_assert_eq!(c.mask(Bank::Tenure).count_ones(),(devid>>4&3)+1);
    }
    #[test]fn edge_fields(first in any::<u8>(),last in any::<u8>(),edge in 0u8..4,mask in any::<bool>(),selected in any::<bool>()){
        let mut d=Discrete::default();
        let r=d.lines(first,last,edge,mask,selected);
        prop_assert_eq!(r.is_ok(),first<=last&&edge<3);
        for i in 0..256{
            let on=r.is_ok()&&(first..=last).contains(&(i as u8));
            prop_assert_eq!(d.edge[i/16]>>(i%16*2)&3,if on{u32::from(edge)}else{0});
            prop_assert_eq!(d.edge_mask[i/32]>>(i%32)&1!=0,on&&mask);
            prop_assert_eq!(d.select[i/32]>>(i%32)&1!=0,on&&selected);
        }
    }
    #[test]fn lane_fields(lane in 0u8..12,sel in any::<u8>(),cycle in 0u8..6,old in any::<u32>()){
        let cmb=Continuous{cycle,lanes:Some(Lanes{select:sel,trigger:lane}),..Continuous::default()};
        let r=cmb.control(old);
        prop_assert_eq!(r.is_ok(),lane<8&&cycle<4);
        if let Ok(v)=r{
            prop_assert_eq!(v>>10&255,u32::from(sel));
            prop_assert_eq!(v>>18&7,u32::from(lane));
            prop_assert_eq!(v>>8&3,u32::from(cycle));
            prop_assert_eq!(v&!0x001f_ff07,old&!0x001f_ff07);
        }
    }
}

#[test]
fn rollover_and_shadow() {
    let s = sim();
    let mut c = Controller::new(s.mmio(), binding(Options::NONE));
    let b = Basic {
        counters: Counters {
            enabled: 0,
            interrupts: 1 << 31,
            apb: true,
        },
        ..Basic::default()
    };
    let p = Program {
        basic: Some(&b),
        ..Program::default()
    };
    let caps = c.start(&s, &p).unwrap();
    assert_eq!(caps.basic, 32);
    let selector = Selector::Basic(31);
    c.set_counter(&s, selector, u64::MAX).unwrap();
    assert_eq!(c.counter(&s, selector), Ok(u64::MAX));
    c.enable(&s, Bank::Basic, 1 << 31, true).unwrap();
    assert_eq!(c.set_counter(&s, selector, 0), Err(Invalid::Running.into()));
    c.capture(&s, Bank::Basic).unwrap();
    c.increment(&s, Bank::Basic, 1 << 31).unwrap();
    assert_eq!(c.counter(&s, selector), Ok(0));
    assert_eq!(c.shadow(&s, Bank::Basic, 31), Ok(u64::MAX));
    assert!(s.irq_asserted());
    assert_eq!(c.overflow(&s, false).unwrap().basic, 1 << 31);
    assert_eq!(c.overflow(&s, true).unwrap().basic, 1 << 31);
    assert!(!s.irq_asserted());
    s.with_device(|m, _| m.inject(Event::Rollover(Bank::Basic, 1)));
    assert_eq!(c.counter(&s, selector), Ok(1 << 32));
    s.with_device(|m, _| m.inject(Event::Rollover(Bank::Basic, 2)));
    assert_eq!(c.counter(&s, selector), Err(Fault::Unstable.into()));
    c.reset(&s, Bank::Basic).unwrap();
    assert_eq!(c.counter(&s, selector), Ok(0));
    c.stop(&s).unwrap();
}
#[test]
fn tenure() {
    let s = sim();
    let mut c = Controller::new(s.mmio(), binding(Options::NONE));
    let mut t = Tenure {
        counters: Counters {
            apb: true,
            ..Counters::default()
        },
        saturation: true,
        ..Tenure::default()
    };
    t.trigger[7] = Trigger {
        select: 2,
        value: 0x0000_000a_0000_0111,
    };
    let p = Program {
        tenure: Some(&t),
        ..Program::default()
    };
    c.start(&s, &p).unwrap();
    let sel = Selector::Tenure {
        unit: 3,
        metric: 0x7ff,
    };
    c.set_counter(&s, sel, u64::MAX).unwrap();
    c.enable(&s, Bank::Tenure, 8, true).unwrap();
    c.increment(&s, Bank::Tenure, 8).unwrap();
    assert_eq!(c.counter(&s, sel), Ok(u64::MAX));
    assert_eq!(c.set_counter(&s, sel, 15), Err(Invalid::Running.into()));
    s.with_device(|m, _| {
        assert_eq!(m.word(TPDM_TC_TRIG_HI.at(7, 4)), 10);
        let mut shadow = [0; 44];
        shadow[43] = u64::MAX;
        m.metrics(shadow, 0x100);
    });
    c.capture(&s, Bank::Tenure).unwrap();
    assert_eq!(c.shadow(&s, Bank::Tenure, 43), Ok(u64::MAX));
    assert_eq!(c.shadow(&s, Bank::Tenure, 44), Err(Invalid::Counter.into()));
    let status = c.overflow(&s, true).unwrap();
    assert_eq!((status.tenure, status.implementation), (8, 0x100));
    assert_eq!(
        c.overflow(&s, false).unwrap(),
        coresight_tpdm::Overflow::default()
    );
    c.stop(&s).unwrap();
}
#[test]
fn discrete_order() {
    for option in [Options::NONE, Options::DSB_LATE] {
        let s = sim();
        let mut c = Controller::new(s.mmio(), binding(option));
        let mut d = Discrete {
            byte: 7,
            cycle: 3,
            performance: true,
            trigger_type: true,
            ..Discrete::default()
        };
        d.lines(13, 240, 2, true, true).unwrap();
        d.msr[31] = u32::MAX;
        let p = Program {
            discrete: Some(&d),
            ..Program::default()
        };
        c.start(&s, &p).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.late, Some(option == Options::DSB_LATE));
            assert_eq!(m.word(TPDM_DSB_CR), 0x161f);
            assert_eq!(m.word(TPDM_DSB_TIER), 2);
            assert_eq!(m.word(TPDM_DSB_EDCR.at(1, 4)), 0xaaaa_aaaa);
            assert_eq!(m.word(TPDM_DSB_CA_SELECT.at(7, 4)), 0x0001_ffff);
            assert_eq!(m.word(TPDM_DSB_MSR.at(31, 4)), u32::MAX);
        });
        c.stop(&s).unwrap();
    }
}
#[test]
fn pipeline() {
    let a = Sim::new(Link::default(), DMA_BASE);
    let s = sim();
    let mut cfg = Config::new(TraceId::new(36).unwrap());
    cfg.connect(
        19,
        Format {
            cmb: Combined::Bits64,
            ..Format::DEFAULT
        },
    )
    .unwrap();
    let mut link = Aggregator::new(a.mmio(), cfg).unwrap();
    link.start(&a).unwrap();
    link.acquire(&a, 19).unwrap();
    let mut c = Controller::new(s.mmio(), binding(Options::NONE));
    let mut cmb = Continuous {
        lanes: Some(Lanes {
            trigger: 7,
            select: 0x81,
        }),
        cycle: 3,
        trigger: 0x0000_0007_0000_0003,
        ..Continuous::default()
    };
    cmb.msr[127] = 0xc0de;
    let p = Program {
        continuous: Some(&cmb),
        ..Program::default()
    };
    c.start(&s, &p).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(TPDM_CMB_MSR.at(127, 4)), 0xc0de);
        assert_eq!(m.word(TPDM_CMB_XPR.at(1, 4)), 7);
        let mut values = [0; 8];
        values[7] = 0xffff_ffff_0123_4567;
        m.signals(values);
    });
    let value = u64::from(c.sample(&s, 7, false).unwrap())
        | (u64::from(c.sample(&s, 7, true).unwrap()) << 32);
    let sample = a
        .with_device(|m, _| m.sample(19, Dataset::Cmb, value))
        .unwrap();
    assert_eq!(
        (sample.id, sample.bits, sample.value),
        (36, 64, 0xffff_ffff_0123_4567)
    );
    c.mark(&s, 42).unwrap();
    assert_eq!(s.with_device(|m, _| m.marker), Some(42));
    c.stop(&s).unwrap();
    link.release(&a, 19).unwrap();
    link.stop(&a).unwrap();
}

#[test]
fn constraints() {
    let caps = Caps::decode(0x7e, 0, (1 << 25) | (2 << 23));
    assert_eq!(caps.gang, Support::None);
    assert_eq!(caps.basic_trigger, Support::Partial);
    let io = binding(Options::CLOCK);
    let basic = Basic {
        gang: 1,
        ..Basic::default()
    };
    let test = |b: &Basic| {
        Program {
            basic: Some(b),
            ..Program::default()
        }
        .validate(caps, io)
    };
    assert_eq!(test(&basic), Err(Unsupported::Ganging.into()));
    let mut bad = Basic::default();
    bad.trigger[1] = 7;
    assert_eq!(test(&bad), Err(Invalid::Trigger.into()));
    bad.trigger[1] = 0;
    bad.msr[0] = 1;
    assert_eq!(test(&bad), Err(Unsupported::Msr.into()));
    bad.msr[0] = 0;
    bad.counters.enabled = 2;
    assert_eq!(test(&bad), Err(Invalid::Counter.into()));
    for index in [136, 160, 255] {
        let p = Program {
            general: &[General { index, value: 1 }],
            ..Program::default()
        };
        assert_eq!(p.validate(caps, io), Err(Invalid::Register(index).into()));
    }
    assert_eq!(
        wire::cmb_selector(false, 1, false),
        Err(Invalid::Lane.into())
    );
    assert_eq!(wire::cmb_selector(true, 7, true), Ok(15));
    assert_eq!(
        Selector::Tenure {
            unit: 0,
            metric: 2048
        }
        .encode(caps),
        Err(Invalid::Counter.into())
    );
}
#[test]
fn partial_launch() {
    let mut model = ModelConfig::default().datasets(Datasets::BC | Datasets::CMB | Datasets::GPR);
    model.clock = true;
    let s = Sim::new(Model::new(model), DMA_BASE);
    let mut c = Controller::new(s.mmio(), binding(Options::CLOCK | Options::CMB_SKIP));
    let mut cmb = Continuous {
        cycle: 2,
        ..Continuous::default()
    };
    cmb.msr[0] = 1;
    let b = Basic::default();
    let fail = Program {
        continuous: Some(&cmb),
        ..Program::default()
    };
    assert_eq!(c.start(&s, &fail), Err(Unsupported::Msr.into()));
    assert_eq!(s.with_device(|m, _| m.block.tags()), 0);
    c.stop(&s).unwrap();
    cmb.msr[0] = 0;
    let p = Program {
        basic: Some(&b),
        continuous: Some(&cmb),
        general: &[General {
            index: 159,
            value: 0x88,
        }],
        ..Program::default()
    };
    s.with_device(|m, _| m.inject(Event::Ignore(TPDM_CMB_CR.offset)));
    assert!(c.start(&s, &p).is_err());
    assert_eq!(c.state(), State::Failed);
    c.stop(&s).unwrap();
    assert_eq!(s.with_device(|m, _| m.word(TPDM_CLK_CTRL)), 0);
    c.start(&s, &p).unwrap();
    assert_eq!(s.with_device(|m, _| m.word(TPDM_GPR_CR.at(159, 4))), 0x88);
    assert_eq!(c.capture(&s, Bank::Basic), Err(Invalid::Retrieval.into()));
    assert_eq!(c.sample(&s, 2, false), Err(Invalid::Lane.into()));
    c.stop(&s).unwrap();
}
#[test]
fn busy() {
    let s = sim();
    s.with_device(|m, _| m.inject(Event::Busy(Bank::Tenure)));
    let mut c = Controller::new(s.mmio(), binding(Options::NONE));
    let t = Tenure::default();
    let p = Program {
        tenure: Some(&t),
        ..Program::default()
    };
    assert_eq!(c.start(&s, &p), Err(Fault::Busy.into()));
    c.stop(&s).unwrap();
    assert_eq!(c.start(&s, &p), Err(Fault::Busy.into()));
    c.stop(&s).unwrap();
}

/// A monitor of SM8850: `arm,primecell-periphid = <0xf0e00>`, with the data
/// sets in PIDR0. Claim tags read as set, since no driver touches them.
fn second(sets: Datasets) -> Sim<Model> {
    let mut cfg = ModelConfig::default();
    cfg.management.pid = AmbaId(0x001f_0e00);
    cfg.management.tags = 0xf;
    Sim::new(Model::new(cfg.datasets(sets)), DMA_BASE)
}
const FIRMWARE: Integration = Integration {
    identity: Some(AmbaId(0x000f_0e00)),
    options: Options::NONE,
};
#[test]
fn second_part() {
    let s = second(Datasets::DSB | Datasets::CMB | Datasets::BC);
    let mut c = Controller::new(s.mmio(), FIRMWARE)
        .with_msrs(Msrs {
            discrete: 16,
            continuous: 7,
        })
        .unwrap();
    let caps = c.identify().unwrap();
    assert_eq!(caps.part, Part::Second);
    assert_eq!(caps.datasets, Datasets::DSB | Datasets::CMB);
    // Bits the driver does not own must survive.
    s.with_device(|m, _| {
        m.preset(TPDM_DSB_CR, 0x800);
        m.preset(TPDM_CMB_CR, 0x304);
    });
    let mut d = Discrete {
        cycle: 3,
        byte: 5,
        ..Discrete::default()
    };
    d.lines(0, 0, 1, true, false).unwrap();
    d.msr[15] = 0xd5b;
    let mut cmb = Continuous {
        trace_mode: true,
        all: true,
        ..Continuous::default()
    };
    cmb.msr[6] = 0xcb;
    let p = Program {
        discrete: Some(&d),
        continuous: Some(&cmb),
        ..Program::default()
    };
    c.start(&s, &p).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(TPDM_DSB_CR), 0x800 | (3 << 9) | (5 << 2) | 1);
        assert_eq!(m.word(TPDM_DSB_EDCR), 1);
        assert_eq!(m.word(TPDM_DSB_MSR.at(15, 4)), 0xd5b);
        assert_eq!(m.word(TPDM_CMB_CR), 0x307);
        assert_eq!(m.word(TPDM_CMB_TIER), 6);
        assert_eq!(m.word(TPDM_CMB_MSR.at(6, 4)), 0xcb);
    });
    assert_eq!(c.mark(&s, 1), Err(Unsupported::Register.into()));
    assert_eq!(c.sample(&s, 0, false), Err(Unsupported::Register.into()));
    c.stop(&s).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(TPDM_DSB_CR) & 1, 0);
        assert_eq!(m.word(TPDM_CMB_CR) & 1, 0);
        assert_eq!(m.block.tags(), 0xf);
    });
    let trace = s.trace();
    let written = |o: usize| query::writes(&trace, o).count();
    for (r, count) in [(TPDM_DSB_MSR, 16), (TPDM_CMB_MSR, 7)] {
        for i in 0..32 {
            assert_eq!(written(r.at(i, 4).offset), usize::from(i < count), "{i}");
        }
    }
    for i in 0..8 {
        assert_eq!(written(TPDM_DSB_CA_SELECT.at(i, 4).offset), 0);
    }
    for r in [CLAIMSET, CLAIMCLR, TPDM_CMB_MARKR, TPDM_CMB_READCTL] {
        assert_eq!(written(r.offset), 0);
        assert_eq!(query::reads(&trace, r.offset).count(), 0);
    }
}
#[test]
fn second_part_limits() {
    let s = second(Datasets(0x7e));
    let over = Msrs {
        discrete: 33,
        continuous: 0,
    };
    assert_eq!(
        Controller::new(s.mmio(), FIRMWARE).with_msrs(over).err(),
        Some(Invalid::Mode.into())
    );
    let mut c = Controller::new(s.mmio(), FIRMWARE);
    let mut attempt = |discrete, continuous, basic| {
        let r = c.start(
            &s,
            &Program {
                discrete,
                continuous,
                basic,
                ..Program::default()
            },
        );
        c.stop(&s).unwrap();
        r.map(|_| ())
    };
    let plain = Discrete::default();
    let cmb = Continuous::default();
    let basic = Basic::default();
    // No register count in the firmware description means none exist.
    let mut msr = plain;
    msr.msr[0] = 1;
    assert_eq!(
        attempt(Some(&msr), None, None),
        Err(Unsupported::Msr.into())
    );
    let mut select = plain;
    select.select[7] = 1;
    let test = Discrete { cycle: 4, ..plain };
    for d in [&select, &test] {
        assert_eq!(
            attempt(Some(d), None, None),
            Err(Unsupported::Register.into())
        );
    }
    let cycle = Continuous { cycle: 1, ..cmb };
    assert_eq!(
        attempt(None, Some(&cycle), None),
        Err(Unsupported::Register.into())
    );
    assert_eq!(
        attempt(None, None, Some(&basic)),
        Err(Unsupported::Dataset.into())
    );
    assert_eq!(attempt(Some(&plain), Some(&cmb), None), Ok(()));
    let mut c = Controller::new(
        s.mmio(),
        Integration {
            options: Options::CLOCK,
            ..FIRMWARE
        },
    );
    let p = Program {
        discrete: Some(&plain),
        ..Program::default()
    };
    assert_eq!(c.start(&s, &p), Err(Invalid::Mode.into()));
}
