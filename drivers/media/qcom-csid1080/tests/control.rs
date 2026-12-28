//! Streams, updates, interrupts, resets, faults and removal.
use csi2::{DataType, Lanes, PacketId, Phy, Raw};
use hw::{Mmio, time::ms, time::us};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_csid1080::{
    Config, Controller, Crop, Error, Events, Fault, Invalid, Irq, Mark, Output, Path, Paths,
    Second, Source, State, Stream, Unsupported, Variant, Wait, regs as r,
};
use qcom_csid1080_model::{Csid1080Model, Forwarded, Frame};
use sim::{DMA_BASE, Sim};

const VERSION: u32 = 0x000a_0800;
fn id(vc: u8, raw: Raw) -> PacketId {
    PacketId::new(vc, raw.dt()).unwrap()
}
fn stream(vc: u8, raw: Raw) -> Stream {
    Stream::new(id(vc, raw), raw)
}
fn trio() -> Lanes {
    Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap()
}
/// A long and a short exposure plus phase detection.
fn cfg() -> Config {
    let mut long = stream(1, Raw::Bits10);
    long.output = Output::PlainHigh;
    long.crop = Some(Crop {
        left: 8,
        top: 4,
        width: 4080,
        height: 3064,
    });
    long.epoch = Some(1532);
    let mut c = Config::new(Variant::Full, Source::Phy(5), trio())
        .stream(Path::Rdi0, long)
        .stream(Path::Rdi1, stream(2, Raw::Bits10))
        .stream(Path::Ppp, stream(3, Raw::Bits8));
    c.buffers = 0x3_0000;
    c.crc_limit = 2;
    c
}
fn world(v: Variant) -> Sim<Csid1080Model> {
    Sim::new(Csid1080Model::new(v, VERSION, us(20)), DMA_BASE)
}
fn frame(vc: u8, raw: Raw) -> Frame {
    Frame {
        packet: id(vc, raw),
        width: 4096,
        height: 3072,
        ticks: [0x1_0000_0101, 0x1_0000_0203],
    }
}

#[test]
fn staggered_exposures_reach_their_paths() {
    let s = world(Variant::Full);
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    assert_eq!(s.records().len(), 0);
    s.run(c.configure(&s)).unwrap();
    assert_eq!((c.state(), c.version()), (State::Ready, Some(VERSION)));
    s.with_device(|m, _| assert_eq!(m.frame(frame(1, Raw::Bits10)), []));
    c.resume(&s).unwrap();
    let out = s.with_device(|m, _| {
        // PHY 5 is source 6, C-PHY, three trios in order.
        assert_eq!(m.word(r::RX_CFG0), 0x0160_2102);
        assert_eq!(m.word(r::RX_CFG1), 0x41);
        // RDI 0 leads, PPP follows, coupling enabled, channel 1.
        assert_eq!(m.word(r::SHDR_CFG), 0x1_0011);
        assert_eq!(m.word(r::RX_MODE_ID), 1);
        m.frame(frame(1, Raw::Bits10))
    });
    assert_eq!(
        out,
        [Forwarded {
            path: Path::Rdi0,
            width: 4080,
            height: 3064,
            bits: 10,
            packed: false,
            high: true,
        }]
    );
    assert!(s.irq_asserted());
    let irq = c.irq_handle();
    let e = c.on_irq(&s, irq.take_irq()).unwrap();
    let rdi0 = Path::Rdi0.flag();
    assert_eq!((e.sof, e.epoch, e.eof, e.updated), (rdi0, rdi0, rdi0, rdi0));
    assert!(!s.irq_asserted());
    assert!(irq.take_irq().unwrap().is_empty());
    let out = s.with_device(|m, _| m.frame(frame(3, Raw::Bits8)));
    assert_eq!(
        (out[0].path, out[0].bits, out[0].width),
        (Path::Ppp, 8, 4096)
    );
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    s.with_device(|m, _| assert_eq!(m.frame(frame(1, Raw::Bits10)), []));
}

#[test]
fn lite_variant_has_its_own_rows() {
    let s = world(Variant::Lite);
    let cfg = Config::new(
        Variant::Lite,
        Source::Generator(2),
        Lanes::new(Phy::Dphy, &[0, 1]).unwrap(),
    )
    .stream(Path::Rdi3, stream(9, Raw::Bits12))
    .stream(Path::Ipp0, stream(0, Raw::Bits12));
    assert_eq!(
        Controller::new(s.mmio(), cfg.stream(Path::Rdi4, stream(0, Raw::Bits8))).err(),
        Some(Invalid::Path(8).into())
    );
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    s.run(c.configure(&s)).unwrap();
    c.select_bank(true);
    c.resume(&s).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(r::RX_CFG0), 0x3800_0101);
        // Channel 9 needs the wide channel mode.
        assert_eq!(m.word(r::RX_CFG1), 0x45);
        assert_eq!(m.word(r::SHDR_CFG), 0);
        assert_eq!(m.word(r::RUP_CMD), 0x801);
        assert_eq!(m.word(r::RUP_AUP_CMD), 0x1000_0001);
        let out = m.frame(frame(9, Raw::Bits12));
        assert_eq!((out[0].path, out[0].packed), (Path::Rdi3, true));
    });
    assert_eq!(c.poll(&s).unwrap().eof, Path::Rdi3.flag());
}

#[test]
fn update_waits_for_the_boundary_and_keeps_addresses() {
    let s = world(Variant::Full);
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    assert_eq!(
        c.update(Path::Rdi0.flag(), true),
        Err(Invalid::State.into())
    );
    s.run(c.configure(&s)).unwrap();
    c.resume(&s).unwrap();
    for vc in 1..3 {
        s.with_device(|m, _| m.frame(frame(vc, Raw::Bits10)));
        assert!(!c.poll(&s).unwrap().updated.is_empty());
    }
    s.with_device(|m, _| m.frame(frame(1, Raw::Bits10)));
    assert!(c.poll(&s).unwrap().updated.is_empty());
    let words = c.update_words(Path::Rdi1.flag(), false).unwrap();
    assert_eq!(
        (words.registers, words.addresses, words.apply),
        (0x200, None, 1)
    );
    assert_eq!(words.pairs().iter().flatten().count(), 2);
    c.update(Path::Rdi1.flag(), false).unwrap();
    s.with_device(|m, _| m.frame(frame(2, Raw::Bits10)));
    assert_eq!(c.poll(&s).unwrap().updated, Path::Rdi1.flag());
    assert_eq!(
        c.update(Path::Rdi4.flag(), true),
        Err(Invalid::Paths(0x100).into())
    );
    assert_eq!(c.update(Paths::NONE, true), Err(Invalid::Paths(0).into()));
}

#[test]
fn buffers_votes_and_path_errors_are_reported() {
    let s = world(Variant::Full);
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    s.run(c.configure(&s)).unwrap();
    c.resume(&s).unwrap();
    s.with_device(|m, _| {
        m.buffers_done(0x1_0000);
        m.vote_error(0x8);
        m.path_status(Path::Rdi1, 1 << 14);
        m.path_status(Path::Ppp, 1 << 25);
    });
    let e = c.poll(&s).unwrap();
    assert_eq!((e.buffers, e.vote), (0x1_0000, 8));
    assert_eq!((e.failed, e.warned), (Path::Rdi1.flag(), Path::Ppp.flag()));
    assert_eq!(c.poll(&s).unwrap(), Events::default());
}

#[test]
fn checksum_errors_are_tolerated_up_to_the_limit() {
    let s = world(Variant::Full);
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    s.run(c.configure(&s)).unwrap();
    c.resume(&s).unwrap();
    for _ in 0..2 {
        s.with_device(|m, _| m.receiver(r::RX_CRC_ERROR));
        assert_eq!(c.poll(&s).unwrap().receiver, r::RX_CRC_ERROR);
    }
    s.with_device(|m, _| m.receiver(r::RX_CRC_ERROR));
    assert_eq!(c.poll(&s), Err(Fault::Receiver(r::RX_CRC_ERROR).into()));
    assert_eq!(c.state(), State::Failed);
    assert!(!s.irq_asserted());
    assert_eq!(c.counters().unwrap()[2], 3);
    s.run(c.configure(&s)).unwrap();
    c.resume(&s).unwrap();
    // A lane overflow is fatal at once.
    s.with_device(|m, _| m.receiver(1 << 20));
    assert_eq!(c.poll(&s), Err(Fault::Receiver(1 << 20).into()));
}

#[test]
fn stuck_reset_times_out_and_recovers() {
    let s = world(Variant::Full);
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    s.with_device(|m, _| m.stick(true));
    assert!(matches!(
        s.run_within(ms(300), c.configure(&s)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Software,
            ..
        }))
    ));
    assert_eq!(c.resume(&s), Err(Invalid::State.into()));
    s.with_device(|m, _| m.stick(false));
    s.run(c.stop(&s)).unwrap();
    s.run(c.configure(&s)).unwrap();
    c.resume(&s).unwrap();
}

#[test]
fn stale_completion_does_not_end_a_new_reset() {
    let s = world(Variant::Full);
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    // Drop the wait of a first setup; its reset finishes unobserved.
    assert!(s.run_within(us(1), c.configure(&s)).is_none());
    s.run(s.sleep(ms(1)));
    s.with_device(|m, _| m.stick(true));
    assert!(matches!(s.run(c.configure(&s)), Err(Error::Timeout { .. })));
}

#[test]
fn timestamps_drop_the_channel_bits() {
    let s = world(Variant::Full);
    let mut cfg = cfg();
    cfg.streams[Path::Rdi1 as usize].as_mut().unwrap().second = Some(Second {
        vc: 0,
        ty: Some((DataType::new(0x12).unwrap(), Raw::Bits8)),
    });
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    s.run(c.configure(&s)).unwrap();
    c.resume(&s).unwrap();
    s.with_device(|m, _| {
        for vc in 1..3 {
            m.frame(frame(vc, Raw::Bits10));
        }
    });
    let at = |p, mark| s.run(c.timestamp(&s, p, mark)).unwrap();
    assert_eq!(at(Path::Rdi0, Mark::Sof), 0x1_0000_0101);
    assert_eq!(at(Path::Rdi0, Mark::Eof), 0x1_0000_0203);
    assert_eq!(at(Path::Rdi0, Mark::PreviousSof), 0);
    assert_eq!(at(Path::Rdi1, Mark::Sof), 0x1_0000_0100);
    assert_eq!(
        s.run(c.timestamp(&s, Path::Ipp0, Mark::Sof)),
        Err(Invalid::Path(0).into())
    );
}

#[test]
fn bad_setups_are_refused() {
    let bad = |f: &dyn Fn(&mut Config), want: Error| {
        let mut c = cfg();
        f(&mut c);
        assert_eq!(c.plan().err(), Some(want));
    };
    bad(&|c| c.streams = [None; 9], Invalid::Paths(0).into());
    bad(&|c| c.source = Source::Phy(15), Invalid::Source(15).into());
    bad(
        &|c| c.source = Source::Generator(3),
        Invalid::Source(3).into(),
    );
    bad(
        &|c| c.streams[4].as_mut().unwrap().crop.as_mut().unwrap().width = 0,
        Invalid::Crop.into(),
    );
    bad(
        &|c| c.streams[3].as_mut().unwrap().epoch = Some(1),
        Unsupported::Pixel(3).into(),
    );
    bad(
        &|c| c.streams[4].as_mut().unwrap().more[0] = Some((Raw::Bits8.dt(), Raw::Bits8)),
        Invalid::Types.into(),
    );
    bad(
        &|c| c.streams[5] = Some(stream(32 - 1, Raw::Bits24)),
        Unsupported::Format(24).into(),
    );
    let s = world(Variant::Full);
    let mut c = cfg();
    c.expected = Some(1);
    let mut c = Controller::new(s.mmio(), c).unwrap();
    assert_eq!(
        s.run(c.configure(&s)),
        Err(Unsupported::Version(VERSION).into())
    );
}

async fn path<M: Mmio>(s: &Sim<Csid1080Model>, m: M) -> qcom_csid1080::Result<()> {
    let mut c = Controller::new(m, cfg())?;
    c.configure(s).await?;
    c.resume(s)?;
    s.with_device(|m, _| {
        m.frame(frame(1, Raw::Bits10));
        m.receiver(r::RX_UNMAPPED);
        m.buffers_done(0x1_0000);
        m.vote_error(8);
    });
    c.poll(s)?;
    c.timestamp(s, Path::Rdi0, Mark::Sof).await?;
    c.counters()?;
    c.update(Path::Rdi0.flag(), true)?;
    c.stop(s).await
}
fn run(k: u64) -> u64 {
    let s = world(Variant::Full);
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(300), path(&s, regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, r::CSID1080).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, r::CSID1080).collect::<Vec<_>>(), []);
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
    eprintln!("qcom_csid1080 removal sweep over {count} accesses");
    for k in 0..=count {
        run(k);
    }
}

#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let size = size_of_val(&f);
        drop(f);
        size
    }
    let h = NopHal::new();
    let mut c = Controller::new(ZeroMmio, cfg()).unwrap();
    let sizes = [
        measured(c.configure(&h)),
        measured(c.timestamp(&h, Path::Rdi0, Mark::Sof)),
        measured(c.stop(&h)),
    ];
    eprintln!("qcom_csid1080 future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 1024));
}

proptest! {
    /// Any crop inside the frame comes out with its size, on any raw path.
    #[test]
    fn crops_forward_their_window(
        n in 0usize..5, left in 0u16..2000, top in 0u16..2000,
        width in 1u16..2000, height in 1u16..1000,
    ) {
        let p = Path::ALL[4 + n];
        let mut x = stream(0, Raw::Bits12);
        x.crop = Some(Crop { left, top, width, height });
        let s = world(Variant::Full);
        let cfg = Config::new(Variant::Full, Source::Phy(0), trio()).stream(p, x);
        let mut c = Controller::new(s.mmio(), cfg).unwrap();
        s.run(c.configure(&s)).unwrap();
        c.resume(&s).unwrap();
        let out = s.with_device(|m, _| m.frame(frame(0, Raw::Bits12)));
        prop_assert_eq!(out.len(), 1);
        prop_assert_eq!(
            (out[0].path, out[0].width, out[0].height),
            (p, u32::from(width), u32::from(height))
        );
    }

    /// Event decoding never reports a path the variant lacks.
    #[test]
    fn decoding_stays_in_the_variant(top: u32, paths: [u32; 9]) {
        let irq = Irq { top, paths, ..Irq::default() };
        let e = Events::decode(&irq, Variant::Lite);
        for set in [e.sof, e.epoch, e.eof, e.updated, e.missed, e.failed, e.warned] {
            prop_assert_eq!(set.0 & 0b1_0000_1110, 0);
        }
    }
}
