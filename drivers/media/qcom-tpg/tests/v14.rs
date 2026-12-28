//! TPG 1.0.4: channel slots, counted runs, updates, faults and removal.
use csi2::{Lanes, Phy, Raw};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_tpg::{
    Error, Invalid, Pattern, Slot, State, Wait,
    v14::{Channel, Config, Controller, Interleave, regs},
};
use qcom_tpg_model::v14::V14Model;
use sim::{DMA_BASE, Sim};

const VERSION: u32 = 0x1000_0004;
const fn slot(raw: Raw, width: u16, height: u16) -> Slot {
    Slot {
        raw,
        width,
        height,
        pattern: Pattern::Bars,
    }
}
fn cfg() -> Config {
    let mut main = Channel::new(0, slot(Raw::Bits10, 4096, 3072));
    main.streams[1] = Some(slot(Raw::Bits8, 512, 1536));
    let short = Channel::new(1, slot(Raw::Bits10, 4096, 3072));
    let mut cfg = Config::new(Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap(), main);
    cfg.channels[1] = Some(short);
    cfg.interleave = Interleave::Shdr;
    cfg
}
fn world() -> Sim<V14Model> {
    Sim::new(V14Model::new(VERSION, ms(33)), DMA_BASE)
}

#[test]
fn channels_and_types_reach_their_slots() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    assert_eq!(s.records().len(), 0);
    c.start(&s).unwrap();
    assert_eq!(c.version(), Some(VERSION));
    s.with_device(|m, _| {
        assert_eq!(m.link(), (Phy::Cphy, 3));
        let v: Vec<_> = m
            .streams()
            .iter()
            .map(|x| {
                (
                    x.packet.vc(),
                    x.packet.dt().bits(),
                    x.width,
                    x.height,
                    x.bits,
                )
            })
            .collect();
        assert_eq!(
            v,
            [
                (0, 0x2b, 4096, 3072, 10),
                (0, 0x2a, 512, 1536, 8),
                (1, 0x2b, 4096, 3072, 10)
            ]
        );
        // One less than two channels, SHDR, three trios, minimum HBI 10.
        assert_eq!(m.word(regs::CTRL), 0x400a_00a8);
        assert_eq!(m.word(regs::VC_GAIN_CFG), 0x100);
        assert_eq!(m.word(regs::VC_SHDR_CFG), 0x006c_006c);
    });
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    s.with_device(|m, _| assert_eq!(m.streams().len(), 0));
}

#[test]
fn counted_run_reports_done_once() {
    let s = world();
    let mut cfg = cfg();
    cfg.channels[0].as_mut().unwrap().frames = 3;
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    let irq = c.irq_handle();
    c.start(&s).unwrap();
    s.run(s.sleep(ms(70)));
    assert!(!s.irq_asserted());
    s.run(s.sleep(ms(40)));
    assert!(s.irq_asserted());
    assert!(c.on_irq(irq.take_irq()).unwrap().done());
    assert!(!s.irq_asserted());
    assert!(c.done());
    assert_eq!(c.poll().unwrap().status, 0);
    s.with_device(|m, _| assert_eq!(m.frames(), 3));
}

#[test]
fn update_applies_at_the_frame_boundary() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    assert_eq!(c.update(cfg()), Err(Invalid::State.into()));
    c.start(&s).unwrap();
    let one = Config::new(
        Lanes::new(Phy::Dphy, &[0, 1]).unwrap(),
        Channel::new(5, slot(Raw::Bits12, 640, 480)),
    );
    c.update(one).unwrap();
    assert!(c.updating());
    assert_eq!(c.update(one), Err(Invalid::State.into()));
    s.run(c.wait_update(&s)).unwrap();
    assert!(!c.updating());
    s.with_device(|m, _| {
        let v = m.streams();
        assert_eq!(v.len(), 1);
        assert_eq!((v[0].packet.vc(), v[0].width, v[0].bits), (5, 640, 12));
    });
}

#[test]
fn stuck_update_times_out_and_stop_recovers() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    c.start(&s).unwrap();
    s.with_device(|m, _| m.stick(true));
    c.update(cfg()).unwrap();
    assert!(matches!(
        s.run_within(ms(300), c.wait_update(&s)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Update,
            ..
        }))
    ));
    s.with_device(|m, _| m.stick(false));
    c.stop(&s).unwrap();
    c.start(&s).unwrap();
    s.with_device(|m, _| assert_eq!(m.streams().len(), 3));
}

#[test]
fn bad_programs_are_refused() {
    let bad = |f: &dyn Fn(&mut Config)| {
        let mut c = cfg();
        f(&mut c);
        assert!(matches!(
            c.plan(),
            Err(Error::Invalid(_) | Error::Unsupported(_))
        ));
    };
    bad(&|c| c.channels[1].as_mut().unwrap().vc = 0);
    bad(&|c| c.channels[0] = None);
    bad(&|c| c.channels = [None; 4]);
    bad(&|c| c.channels[0].as_mut().unwrap().vc = 64);
    bad(&|c| c.channels[0].as_mut().unwrap().streams = [None; 4]);
    bad(&|c| c.channels[0].as_mut().unwrap().streams[1] = Some(slot(Raw::Bits10, 8, 8)));
    bad(&|c| c.channels[0].as_mut().unwrap().streams[0] = Some(slot(Raw::Bits6, 8, 8)));
    bad(&|c| c.channels[0].as_mut().unwrap().streams[0] = Some(slot(Raw::Bits10, 8, 0)));
    bad(&|c| c.channels[0].as_mut().unwrap().rotate = 64);
    bad(&|c| c.min_hbi = 1 << 14);
    bad(&|c| c.seed = 0);
}

async fn path<M: Mmio>(s: &Sim<V14Model>, m: M) -> qcom_tpg::Result<()> {
    let mut c = Controller::new(m, cfg())?;
    c.start(s)?;
    c.update(cfg())?;
    c.wait_update(s).await?;
    c.poll()?;
    c.stop(s)
}
fn run(k: u64) -> u64 {
    let s = world();
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(300), path(&s, regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, regs::TPG_V14).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, regs::TPG_V14).collect::<Vec<_>>(), []);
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
    eprintln!("qcom_tpg 1.0.4 removal sweep over {count} accesses");
    for k in 0..=count {
        run(k);
    }
}

#[test]
fn update_future_is_send() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    let h = NopHal::new();
    let mut c = Controller::new(ZeroMmio, cfg()).unwrap();
    let f = c.wait_update(&h);
    assert_send(&f);
    eprintln!("qcom_tpg 1.0.4 future sizes {}", size_of_val(&f));
}

proptest! {
    #[test]
    fn stream_words_decode(width in 1u16..2048, height in 1u16..=u16::MAX, n in 0usize..5) {
        let raw = [Raw::Bits8, Raw::Bits10, Raw::Bits12, Raw::Bits14, Raw::Bits16][n];
        let s = slot(raw, width, height);
        match qcom_tpg::v14::wire::stream_words(&s) {
            Ok([g, dt, p]) => {
                prop_assert_eq!((g >> 16, g & 0xffff), (u32::from(width), u32::from(height)));
                prop_assert_eq!(dt, u32::from(raw.dt().bits()));
                prop_assert_eq!(u32::from(raw.bits()), 6 + 2 * (p >> 28));
                prop_assert_eq!(p & 15, 8);
            }
            Err(_) => prop_assert!(raw.word_count(u32::from(width)).is_none()),
        }
    }
}
