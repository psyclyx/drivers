//! Frames to memory, coalescing, command lists, violations and removal.
use csi2::Raw;
use hw::Mmio;
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_tfe1080::{
    Config, Controller, Error, Fault, Frame, Image, Invalid, Port, Ports, Samples, State,
    Unsupported, Variant, Violation, regs as r,
};
use qcom_tfe1080_model::{Outcome, Tfe1080Model};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

const VERSION: u32 = 0x000a_0800;
type World = Sim<Tfe1080Model>;
type Tfe = Controller<SimMmio<Tfe1080Model>, SimDma<Tfe1080Model>>;

const fn lines(width: u16, height: u16, samples: Samples) -> Image {
    Image::Lines {
        width,
        height,
        samples,
        stride: None,
    }
}
/// Two exposures and an exposure grid.
fn cfg() -> Config {
    Config::new(Variant::Full, 3)
        .output(Port::Rdi0, lines(64, 3, Samples::Packed(Raw::Bits10)))
        .output(Port::Rdi1, lines(30, 2, Samples::Plain16(Raw::Bits12)))
        .output(Port::ExposureGrid, Image::Blob { bytes: 1000 })
}
fn world(v: Variant) -> World {
    Sim::new(Tfe1080Model::new(v, VERSION), DMA_BASE)
}
fn started(s: &World, cfg: &Config) -> Tfe {
    let buf = s.alloc(cfg.layout().unwrap().bytes, 256);
    let mut c = Controller::new(s.mmio(), buf, *cfg).unwrap();
    c.start(s).unwrap();
    c
}
/// The image `n` arrives at an output after the decoder's update.
fn capture(s: &World, port: Port, n: u8, len: usize, rows: usize) -> Outcome {
    let line = vec![n; len];
    let rows = vec![&line[..]; rows];
    s.with_device(|m, cx| m.write(cx, port, &rows))
}
fn done(o: Outcome) -> u32 {
    match o {
        Outcome::Done(bits) => bits,
        o => panic!("{o:?}"),
    }
}
fn all() -> Ports {
    Port::Rdi0.flag().with(Port::Rdi1).with(Port::ExposureGrid)
}
fn first(tfe: &Tfe, s: &World, frame: Frame, port: Port, at: usize) -> u8 {
    let mut byte = [0];
    tfe.read(s, frame, port, at, &mut byte).unwrap();
    byte[0]
}

#[test]
fn three_outputs_reach_their_planes() {
    let s = world(Variant::Full);
    let mut c = started(&s, &cfg());
    assert_eq!(c.version(), Some(VERSION));
    assert_eq!(c.layout().done, 0x3_0070);
    let f = c.submit(&s, all()).unwrap();
    s.with_device(|m, _| {
        m.take_over();
        // 64 samples by 3 lines, CSI-2 packer, line mode.
        let wm = |n, reg| m.word(Variant::Full.wm(n, reg));
        assert_eq!((wm(23, r::WM_SIZE), wm(23, r::WM_STRIDE)), (0x3_0040, 80));
        assert_eq!((wm(23, r::WM_PACKER), wm(23, r::WM_CFG)), (12, 1));
        // 30 samples round up to 32 in right-aligned containers.
        assert_eq!((wm(24, r::WM_SIZE), wm(24, r::WM_PACKER)), (0x2_0020, 0x26));
        assert_eq!((wm(10, r::WM_CFG), wm(10, r::WM_CONTEXT)), (0x1_0001, 1));
    });
    let long = done(capture(&s, Port::Rdi0, 0xa1, 80, 3));
    assert_eq!(long, 1 << 16);
    assert!(!c.on_done(long).unwrap().has(f));
    let left = c.pending(f).unwrap();
    assert_eq!(left, Port::Rdi1.flag().with(Port::ExposureGrid));
    assert_eq!(
        c.read(&s, f, Port::Rdi1, 0, &mut [0]),
        Err(Invalid::Busy.into())
    );
    assert_eq!(c.release(f), Err(Invalid::Busy.into()));
    let short = done(capture(&s, Port::Rdi1, 0xb2, 64, 2));
    let grid = done(capture(&s, Port::ExposureGrid, 0xc3, 900, 1));
    assert!(c.on_done(short | grid).unwrap().has(f));
    assert_eq!(first(&c, &s, f, Port::Rdi0, 2 * 80 + 79), 0xa1);
    assert_eq!(first(&c, &s, f, Port::Rdi1, 127), 0xb2);
    assert_eq!(first(&c, &s, f, Port::ExposureGrid, 899), 0xc3);
    assert!(c.plane(f, Port::Rdi1).unwrap().addr.0.is_multiple_of(256));
    c.release(f).unwrap();
    assert_eq!(c.release(f), Err(Invalid::Frame.into()));
    c.stop(&s).unwrap();
    assert_eq!(capture(&s, Port::Rdi0, 1, 80, 3), Outcome::Dropped);
}

#[test]
fn queue_holds_two_and_coalesced_done_retires_both() {
    let s = world(Variant::Full);
    let mut c = started(&s, &cfg());
    let port = Port::Rdi0.flag();
    let a = c.submit(&s, port).unwrap();
    s.with_device(|m, _| m.take_over());
    let b = c.submit(&s, port).unwrap();
    assert_eq!(c.submit(&s, port), Err(Invalid::Full.into()));
    // Another output still has room for the third slot.
    let other = c.submit(&s, Port::Rdi1.flag()).unwrap();
    assert_eq!(c.submit(&s, Port::Rdi1.flag()), Err(Invalid::Full.into()));
    done(capture(&s, Port::Rdi0, 1, 80, 3));
    s.with_device(|m, _| m.take_over());
    let bits = done(capture(&s, Port::Rdi0, 2, 80, 3));
    let finished = c.on_done(bits).unwrap();
    assert!(finished.has(a) && finished.has(b) && !finished.has(other));
    assert_eq!(first(&c, &s, a, Port::Rdi0, 0), 1);
    assert_eq!(first(&c, &s, b, Port::Rdi0, 0), 2);
    // The same word again changes nothing.
    assert!(!c.on_done(bits).unwrap().has(b));
    c.release(a).unwrap();
    let again = c.submit(&s, port).unwrap();
    assert_eq!((again.tag(), again.sequence()), (a.tag(), 4));
    assert_eq!(c.pending(a), Err(Invalid::Frame.into()));
}

#[test]
fn lite_writes_payload_words() {
    let s = world(Variant::Lite);
    let cfg = Config::new(Variant::Lite, 2)
        .output(Port::Rdi3, lines(100, 4, Samples::Payload { bits: 10 }))
        .output(Port::ExposureGrid, Image::Blob { bytes: 256 });
    let mut c = started(&s, &cfg);
    assert_eq!(c.layout().done, 0x8_0007);
    let f = c.submit(&s, Port::Rdi3.flag()).unwrap();
    s.with_device(|m, _| {
        m.take_over();
        // 1000 bits are eight words of 128.
        assert_eq!(m.word(Variant::Lite.wm(3, r::WM_SIZE)), 0x4_0008);
    });
    let bits = done(capture(&s, Port::Rdi3, 7, 125, 4));
    assert!(c.on_done(bits).unwrap().has(f));
    assert_eq!(first(&c, &s, f, Port::Rdi3, 3 * 128), 7);
}

#[test]
fn command_list_carries_the_same_words() {
    let direct = world(Variant::Full);
    let mut a = started(&direct, &cfg());
    a.submit(&direct, all()).unwrap();
    let s = world(Variant::Full);
    let mut c = started(&s, &cfg());
    let mut words = [0; 200];
    let base = 0x0005_1000;
    let sent = c
        .submit_cdm(&s, all(), base, &mut words, |list| {
            // Base, then one random list: its header and 1 + 3 * 7 pairs.
            assert_eq!(list.len(), 1 + 1 + 44);
            for pair in list[2..].as_chunks::<2>().0 {
                s.mmio().write(hw::Reg::new(pair[0] as usize), pair[1]);
            }
            Ok::<_, ()>(list.len())
        })
        .unwrap()
        .unwrap();
    for n in [10, 23, 24] {
        for reg in r::TFE1080_WM {
            let reg = Variant::Full.wm(n, hw::Reg::new(reg.offset));
            let want = direct.with_device(|m, _| m.word(reg));
            assert_eq!(s.with_device(|m, _| m.word(reg)), want, "{reg:?}");
        }
    }
    // A refused dispatch and a short buffer both free the slot.
    let refused = c.submit_cdm(&s, all(), base, &mut words, |_| Err::<(), _>(5));
    assert_eq!(refused, Ok(Err(5)));
    let short = c.submit_cdm(&s, all(), base, &mut [0; 8], |_| Ok::<_, ()>(()));
    assert_eq!(short, Err(Invalid::Commands.into()));
    assert_eq!(c.submit(&s, all()).unwrap().sequence(), 4);
    assert_eq!(c.pending(sent.0).unwrap(), all());
}

#[test]
fn violations_name_their_outputs() {
    let s = world(Variant::Full);
    let mut c = started(&s, &cfg());
    let irq = c.irq_handle();
    assert!(irq.take_irq().unwrap().is_empty());
    c.submit(&s, all()).unwrap();
    s.with_device(|m, _| m.take_over());
    assert_eq!(capture(&s, Port::Rdi0, 1, 80, 2), Outcome::Mismatch);
    assert!(s.irq_asserted());
    let v = c.on_irq(&s, irq.take_irq()).unwrap();
    assert!(v.hits(Port::Rdi0) && !v.hits(Port::Rdi1) && !v.constraint);
    assert!(!s.irq_asserted());
    s.with_device(|m, _| m.overrun(1 << 24 | 1 << 2));
    let v = c.poll(&s).unwrap();
    assert_eq!((v.overrun, v.size), (Port::Rdi1.flag(), Ports::NONE));
    s.with_device(|m, _| m.refuse(24, 1 << 27));
    assert!(c.poll(&s).unwrap().constraint);
    assert_eq!(c.constraints(Port::Rdi1), Ok(1 << 27));
    s.with_device(|m, _| m.violate(1 << 26));
    assert_eq!(c.poll(&s).unwrap().pipeline, 1 << 26);
    assert!(c.poll(&s).unwrap().is_empty());
    assert_eq!(c.poll(&s).unwrap(), Violation::default());
}

#[test]
fn unknown_address_is_a_fault() {
    let s = world(Variant::Full);
    let mut c = started(&s, &cfg());
    c.submit(&s, Port::Rdi0.flag()).unwrap();
    let reg = Variant::Full.wm(23, r::WM_DONE_ADDR);
    // Nothing finished yet.
    assert_eq!(c.on_done(1 << 16).unwrap().0, 0);
    s.mmio().write(reg, 0x1234);
    let fault = Fault::Address {
        wm: 23,
        addr: 0x1234,
    };
    assert_eq!(c.on_done(1 << 16), Err(fault.into()));
}

#[test]
fn bad_setups_are_refused() {
    let raw = |samples| lines(64, 2, samples);
    let bad = |cfg: Config, want: Error| assert_eq!(cfg.layout().err(), Some(want));
    let full = Config::new(Variant::Full, 2);
    bad(full, Invalid::Ports(0).into());
    bad(Config { slots: 9, ..cfg() }, Invalid::Slots(9).into());
    bad(
        Config {
            context: 3,
            ..cfg()
        },
        Invalid::Context(3).into(),
    );
    // Raw path 3 only writes whole words, raw path 4 is missing in the lite.
    let packed = raw(Samples::Packed(Raw::Bits10));
    bad(
        full.output(Port::Rdi3, packed),
        Unsupported::Samples(3).into(),
    );
    let lite = Config::new(Variant::Lite, 2);
    let words = raw(Samples::Payload { bits: 8 });
    bad(lite.output(Port::Rdi4, words), Invalid::Port(4).into());
    bad(
        full.output(Port::Rdi0, raw(Samples::Packed(Raw::Bits8))),
        Unsupported::Samples(0).into(),
    );
    bad(
        full.output(Port::Rdi0, Image::Blob { bytes: 9 }),
        Unsupported::Samples(0).into(),
    );
    bad(
        full.output(Port::Rdi0, lines(0, 1, Samples::Payload { bits: 8 })),
        Invalid::Size.into(),
    );
    let s = world(Variant::Full);
    let short = s.alloc(256, 256);
    assert_eq!(
        Controller::new(s.mmio(), short, cfg()).err(),
        Some(Invalid::Buffer.into())
    );
    let buf = s.alloc(cfg().layout().unwrap().bytes, 256);
    let picky = Config {
        expected: Some(1),
        ..cfg()
    };
    let mut c = Controller::new(s.mmio(), buf, picky).unwrap();
    assert_eq!(c.start(&s), Err(Unsupported::Version(VERSION).into()));
    assert_eq!(c.submit(&s, all()), Err(Invalid::State.into()));
}

fn path<M: Mmio>(s: &World, m: M) -> qcom_tfe1080::Result<()> {
    let buf = s.alloc(cfg().layout()?.bytes, 256);
    let mut c = Controller::new(m, buf, cfg())?;
    c.start(s)?;
    let f = c.submit(s, all())?;
    s.with_device(|m, _| m.take_over());
    let mut bits = 0;
    for (p, len, rows) in [
        (Port::Rdi0, 80, 3),
        (Port::Rdi1, 64, 2),
        (Port::ExposureGrid, 900, 1),
    ] {
        if let Outcome::Done(b) = capture(s, p, 5, len, rows) {
            bits |= b;
        }
    }
    c.on_done(bits)?;
    c.poll(s)?;
    s.with_device(|m, _| m.overrun(1 << 23));
    c.poll(s)?;
    if c.pending(f)?.is_empty() {
        c.read(s, f, Port::Rdi0, 0, &mut [0; 16])?;
        c.release(f)?;
    }
    c.stop(s)?;
    assert_eq!(c.state(), State::Stopped);
    Ok(())
}
fn run(k: u64) -> u64 {
    let s = world(Variant::Full);
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = path(&s, regs);
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, r::TFE1080_BUS).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, r::TFE1080_BUS).collect::<Vec<_>>(), []);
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
    eprintln!("qcom_tfe1080 removal sweep over {count} accesses");
    for k in 0..=count {
        run(k);
    }
}

#[test]
fn controller_is_send() {
    use hw::{
        BusAddr,
        dma::HostDma,
        testing::{ZeroMmio, assert_send},
    };
    let bytes = vec![0; cfg().layout().unwrap().bytes];
    let buf = HostDma::new(bytes, BusAddr(0x1000));
    assert_send(&Controller::new(ZeroMmio, buf, cfg()).unwrap());
}

proptest! {
    /// Planes of all slots stay inside the buffer and never overlap.
    #[test]
    fn planes_do_not_overlap(
        width in 1u16..5000, height in 1u16..200, bits in 1u8..=32,
        blob in 1u32..100_000, slots in 2u8..=8,
    ) {
        let cfg = Config::new(Variant::Full, slots)
            .output(Port::Rdi3, lines(width, height, Samples::Payload { bits }))
            .output(Port::Rdi0, lines(width, height, Samples::Packed(Raw::Bits12)))
            .output(Port::FocusStatistics, Image::Blob { bytes: blob });
        let l = cfg.layout().unwrap();
        let mut spans: Vec<_> = l.planes().map(|p| (p.offset, p.words.bytes as usize)).collect();
        spans.sort_unstable();
        for w in spans.windows(2) {
            prop_assert!(w[0].0 + w[0].1 <= w[1].0);
        }
        let last = spans.last().unwrap();
        prop_assert!(last.0 + last.1 <= l.slot);
        prop_assert!(spans.iter().all(|s| s.0.is_multiple_of(256)));
        prop_assert_eq!(l.bytes, l.slot * usize::from(slots));
    }
}
