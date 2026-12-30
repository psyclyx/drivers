//! Titan 1080: handshakes, static arbitration, error capture, priority
//! tables and removal.
use hw::{Mmio, NopHal, Window, testing::ZeroMmio, testing::assert_send, time::ms};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_cpas::{
    Error, Fault, Invalid, Result, State, Unsupported, Wait,
    v1080::{Config, Controller, Engine, Noc, Port, SmartQos, Source, Translation, regs as r},
};
use qcom_cpas_model::v1080::{Cpas1080Model, Fault as Injection, ModelConfig, NOCS};
use sim::{DMA_BASE, Sim, SimMmio};

type World = Sim<Cpas1080Model>;
type Cpas<M> = Controller<M, Window<M>>;

fn world(cfg: ModelConfig) -> World {
    Sim::new(Cpas1080Model::new(cfg), DMA_BASE)
}
fn attach<M: Mmio + Clone>(m: &M) -> Cpas<M> {
    let noc = |n: usize| Window::new(m.clone(), NOCS[n]);
    Controller::new(m.clone(), noc(0), noc(1), Config::LINUX).unwrap()
}
fn started(s: &World) -> Cpas<SimMmio<Cpas1080Model>> {
    let mut c = attach(&s.mmio());
    s.run(c.start(s)).unwrap();
    c
}
fn word(s: &World, noc: Noc, offset: usize) -> u32 {
    s.with_device(|m, _| m.word(noc, offset))
}

#[test]
fn start_arms_both_nocs_and_stop_quiesces_three_channels() {
    let s = world(ModelConfig {
        features: [u32::MAX, 7],
        ..ModelConfig::default()
    });
    let mut c = attach(&s.mmio());
    assert_eq!(s.records().len(), 0);
    assert_eq!(c.poll(&s, Noc::Offline), Err(Invalid::State.into()));
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.capabilities().unwrap().words, [u32::MAX, 7]);
    for (noc, offset, value) in [
        (Noc::RealTime, 0x240, 0x07),
        (Noc::RealTime, 0x2da0, 0x0f),
        (Noc::RealTime, 0x2c30, 0x6665_5554),
        (Noc::RealTime, 0x2c34, 0x6666_6666),
        (Noc::RealTime, 0x2e38, 0x1c40),
        (Noc::RealTime, 0x3040, 0xffff_ff00),
        (Noc::RealTime, 0x3048, 0xf),
        (Noc::RealTime, 0x3230, 0),
        (Noc::RealTime, 0x3238, 3),
        (Noc::Offline, 0x240, 0x7f),
        (Noc::Offline, 0x6d20, 0xff),
        (Noc::Offline, 0x5638, 0x30),
        (Noc::Offline, 0x4a88, 2),
        (Noc::Offline, 0x4aa0, 0x1414_1414),
        (Noc::Offline, 0x4b24, 0x1010_1010),
        (Noc::Offline, 0x7c08, 4),
    ] {
        assert_eq!(word(&s, noc, offset), value, "{noc:?} {offset:#x}");
    }
    assert_eq!(s.run(c.start(&s)), Err(Invalid::State.into()));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(s.with_device(|m, _| m.channels()), [false; 3]);
    assert_eq!(c.state(), State::Stopped);
    s.with_device(|m, _| m.power());
    s.run(c.start(&s)).unwrap();
}

#[test]
fn a_second_forced_round_wakes_and_idles_the_channels() {
    let s = world(ModelConfig {
        awake: false,
        ..ModelConfig::default()
    });
    let mut c = started(&s);
    assert_eq!(s.with_device(|m, _| m.channels()), [true; 3]);
    s.with_device(|m, _| m.inject(Injection::Sticky(1)));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(s.with_device(|m, _| m.channels()), [false; 3]);

    s.with_device(|m, _| {
        m.power();
        m.inject(Injection::Stuck(2));
    });
    let e = s.run(c.start(&s)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::Active,
                ..
            }
        ),
        "{e}"
    );
    assert_eq!(c.state(), State::Failed);
}

#[test]
fn a_busy_noc_keeps_the_owner_quiescing() {
    let s = world(ModelConfig::default());
    let mut c = started(&s);
    s.with_device(|m, _| m.inject(Injection::Stuck(0)));
    let e = s.run(c.stop(&s)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::Idle,
                ..
            }
        ),
        "{e}"
    );
    assert_eq!(c.state(), State::Quiescing);
    assert_eq!(s.with_device(|m, _| m.channels()), [true, false, false]);
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}

#[test]
fn errors_are_captured_once_per_start() {
    let s = world(ModelConfig::default());
    let mut c = started(&s);
    let (rt, nrt) = (c.irq_handle(Noc::RealTime), c.irq_handle(Noc::Offline));
    // Inputs that nobody armed are no error.
    assert!(rt.take_irq().unwrap().is_empty());
    s.with_device(|m, _| {
        m.inject(Injection::Slave(
            Noc::RealTime,
            [0x201, 0, 3, 0, 0x1000, 1, u32::MAX, u32::MAX],
        ));
        m.inject(Injection::Codec(Noc::RealTime, Source::TfeEncode1, 5));
    });
    assert!(nrt.take_irq().unwrap().is_empty());
    assert!(s.irq_asserted());
    let irq = c.on_irq(&s, rt.take_irq()).unwrap();
    assert!(!s.irq_asserted());
    let slave = irq.slave.unwrap();
    assert_eq!((slave.address(), slave.code()), (0x1_0000_1000, 2));
    assert_eq!(irq.codec(Source::TfeEncode1), Some(5));
    assert_eq!(irq.codec(Source::TfeEncode0), None);
    assert_eq!(irq.codec(Source::Ipe0Decode), None);
    // The served inputs are off, the third still works.
    assert_eq!(word(&s, Noc::RealTime, 0x240), 2);
    s.with_device(|m, _| {
        m.inject(Injection::Codec(Noc::RealTime, Source::TfeEncode1, 5));
    });
    assert!(!s.irq_asserted());
    s.with_device(|m, _| m.inject(Injection::Codec(Noc::Offline, Source::Ipe1Decode, 0x81)));
    let irq = c.poll(&s, Noc::Offline).unwrap();
    assert_eq!(irq.codec(Source::Ipe1Decode), Some(0x81));
    assert_eq!((c.faults(Noc::RealTime), c.faults(Noc::Offline)), (1, 1));
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| m.power());
    s.run(c.start(&s)).unwrap();
    assert_eq!(word(&s, Noc::RealTime, 0x240), 7);
}

#[test]
fn other_revisions_and_dead_enables_are_refused() {
    let s = world(ModelConfig {
        camera: 0x000a_0707,
        ..ModelConfig::default()
    });
    let mut c = attach(&s.mmio());
    assert_eq!(
        s.run(c.start(&s)),
        Err(Unsupported::Version(0x000a_0707_1000_0000).into())
    );
    let s = world(ModelConfig::default());
    s.with_device(|m, _| m.inject(Injection::Discard(Noc::Offline)));
    let mut c = attach(&s.mmio());
    assert_eq!(s.run(c.start(&s)), Err(Fault::Config(0).into()));
    assert_eq!(word(&s, Noc::RealTime, 0x240), 0);
    // A start that never completed has nothing to undo but the channels.
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn priority_tables_and_the_icp_translator() {
    let s = world(ModelConfig::default());
    let c = started(&s);
    let q = SmartQos::ONEPLUS_15;
    let tables = q.tables([0xce_000, 0, 0]).unwrap().unwrap();
    // One busy port: clamp from position 6, the ramp below it, the
    // others at rest.
    assert_eq!(tables[0], 0x6666_6666_6655_5554);
    assert_eq!(tables[1], 0x6666_6644_4444_4444);
    for (port, lut) in Port::SMART.into_iter().zip(tables) {
        c.set_priority(port, lut).unwrap();
        assert_eq!(word(&s, Noc::RealTime, port.base() + 0x30), lut as u32);
    }
    assert_eq!(c.set_priority(Port::Jpeg, 0), Err(Invalid::Port.into()));
    assert_eq!(q.tables([0; 3]), Ok(None));
    assert_eq!(q.tables([1 << 60, 0, 0]), Err(Invalid::Overflow.into()));
    let bad = SmartQos { high: 0, ..q };
    assert_eq!(bad.tables([1; 3]), Err(Invalid::Table.into()));

    let t = Translation {
        offsets: [0x800_0000, 1, 2, 3],
        bases: [0x400_0000, 5, 6],
    };
    c.translate_icp1(Some(t)).unwrap();
    let words: Vec<_> = [
        0x8088, 0x8098, 0x80a0, 0x80a8, 0x80b0, 0x80b8, 0x80c0, 0x80c8,
    ]
    .map(|o| word(&s, Noc::Offline, o))
    .into();
    assert_eq!(words, [1, 0x800_0000, 0x400_0000, 1, 5, 2, 6, 3]);
    c.translate_icp1(None).unwrap();
    assert_eq!(word(&s, Noc::Offline, 0x8088), 0);
}

/// The kernel's arithmetic, position by position from the top.
fn reference(q: &SmartQos, rates: [u64; 3]) -> [u64; 3] {
    let load: Vec<u64> = rates
        .iter()
        .zip(q.sizes)
        .map(|(r, s)| r / u64::from(s))
        .collect();
    let total: u64 = load.iter().sum();
    let peak = *load.iter().max().unwrap();
    core::array::from_fn(|i| {
        let clamp = if load[i] * 100 > total * u64::from(q.high) {
            q.most
        } else {
            let mut ramp = u64::from(q.scale) * load[i] * u64::from(q.least - q.most);
            let span = total * u64::from(q.high - q.low) / 100;
            let rest = ramp % span;
            ramp /= span;
            ramp += u64::from(rest * 2 >= span);
            q.least - ramp as u8
        };
        let mut lut = 0u64;
        for pos in (0..16u8).rev() {
            let v = if pos >= clamp {
                q.clamp
            } else if pos == 0 {
                q.min
            } else {
                let step = u64::from(pos) * load[i] * u64::from(q.slope) / 100;
                let v = step / peak + u64::from(step % peak * 2 >= peak);
                (v as u8 + q.min).min(q.max)
            };
            lut = lut << 4 | u64::from(v);
        }
        lut
    })
}
proptest! {
    #[test]
    fn tables_match_the_reference(rates in prop::array::uniform3(0u64..20_000_000_000)) {
        let q = SmartQos::ONEPLUS_15;
        match q.tables(rates).unwrap() {
            None => prop_assert!(rates.iter().zip(q.sizes).all(|(r, s)| *r < u64::from(s))),
            Some(t) => prop_assert_eq!(t, reference(&q, rates)),
        }
    }
}

#[test]
fn engines_collapse_one_by_one() {
    let s = world(ModelConfig::default());
    let mut c = attach(&s.mmio());
    assert_eq!(c.collapse(Engine::Ipe, true), Err(Invalid::State.into()));
    s.run(c.start(&s)).unwrap();
    let regs = s.mmio();
    let power = || [regs.read(r::IPE_POWER), regs.read(r::OFE_POWER)];
    c.collapse(Engine::Ipe, true).unwrap();
    assert_eq!(power(), [1, 0]);
    c.collapse(Engine::Ofe, true).unwrap();
    c.collapse(Engine::Ipe, false).unwrap();
    assert_eq!(power(), [0, 1]);
    let before = s.records().len();
    c.collapse(Engine::Ofe, true).unwrap();
    assert_eq!(
        s.records().len(),
        before + 1,
        "a satisfied request only reads"
    );
}
async fn path<M: Mmio + Clone>(s: &World, m: M) -> Result<()> {
    let mut c = attach(&m);
    c.start(s).await?;
    s.with_device(|m, _| m.inject(Injection::Slave(Noc::RealTime, [u32::MAX; 8])));
    c.poll(s, Noc::RealTime)?;
    s.with_device(|m, _| m.inject(Injection::Codec(Noc::Offline, Source::OfeDecode, 1)));
    c.poll(s, Noc::Offline)?;
    c.collapse(Engine::Ofe, true)?;
    c.collapse(Engine::Ofe, false)?;
    c.stop(s).await
}
fn run(k: u64) -> u64 {
    let s = world(ModelConfig::default());
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(100), path(&s, &regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, r::NOC).count(), 0);
        assert_eq!(audit::sync(&t, r::NOC).count(), 0);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k}"),
        }
    }
    plan.accesses()
}
#[test]
fn audit_and_surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("qcom_cpas 1080 removal sweep over {count} accesses");
    for k in 0..=count {
        run(k);
    }
}
#[test]
fn futures_are_send_and_bounded() {
    let h = NopHal::new();
    let mut c = Controller::new(ZeroMmio, ZeroMmio, ZeroMmio, Config::LINUX).unwrap();
    let start = c.start(&h);
    assert_send(&start);
    let a = core::mem::size_of_val(&start);
    drop(start);
    let stop = c.stop(&h);
    assert_send(&stop);
    let b = core::mem::size_of_val(&stop);
    eprintln!("qcom_cpas 1080 future sizes {:?}", [a, b]);
    assert!(a < 4096 && b < 4096);
}
