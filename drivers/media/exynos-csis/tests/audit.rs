//! Real register path, audit and removal after every access.
use csi2::{DataType, Lanes, Link, PacketId, Phy, Raw};
use exynos_csis::{Config, Options, Parallel, Revision, Stream};
use exynos_csis::{Controller, Error, Result, regs::CSIS};
use exynos_csis_model::{CsisModel, Frame, ModelConfig};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use sim::DMA_BASE;
use sim::Sim;
fn cfg() -> Config {
    let l = Link::new(Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap(), 2_000_000_000).unwrap();
    let image = frame();
    let mut stream = Stream::new(image.id, image.width, image.height);
    stream.line = Some(8);
    stream.parallel = Parallel::Bits128;
    stream.count = u32::MAX - 1;
    let meta = PacketId::new(31, DataType::EMBEDDED8).unwrap();
    let mut cfg = Config::new(Revision::V80, l)
        .output(9, stream)
        .unwrap()
        .output(0, Stream::new(meta, 64, 1))
        .unwrap();
    cfg.options = cfg.options | Options::QCHANNEL | Options::LRTE | Options::DESCRAMBLE;
    cfg
}
fn frame() -> Frame {
    Frame {
        id: PacketId::new(31, Raw::Bits10.dt()).unwrap(),
        width: 32,
        height: 16,
    }
}
fn world() -> Sim<CsisModel> {
    Sim::new(CsisModel::new(ModelConfig::default()), DMA_BASE)
}

async fn path<M: Mmio>(s: &Sim<CsisModel>, m: M) -> Result<()> {
    let mut c = Controller::new(m, cfg())?;
    c.start(s).await?;
    c.active(s, 9)?;
    s.with_device(|d, _| assert_eq!(d.frame(frame()), Some(9)));
    c.wait_frame(s, 9).await?;
    c.frame_count(s, 9)?;
    c.wait_idle(s).await?;
    c.stop(s).await
}
fn run(k: u64) -> u64 {
    let s = world();

    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(100), path(&s, regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, CSIS).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, CSIS).collect::<Vec<_>>(), []);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k}"),
        }
    }
    plan.accesses()
}

#[test]
fn clean_path() {
    assert!(run(u64::MAX) > 93);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("exynos_csis removal sweep over {count} accesses");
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
        let size = core::mem::size_of_val(&f);
        drop(f);
        size
    }
    let h = NopHal::new();
    let mut c = Controller::new(ZeroMmio, cfg()).unwrap();
    let sizes = [
        measured(c.start(&h)),
        measured(c.prepare(&h)),
        measured(c.recover(&h)),
        measured(c.wait_frame(&h, 9)),
        measured(c.wait_idle(&h)),
        measured(c.stop(&h)),
        measured(c.wait_frames(&h, 0x202)),
    ];
    eprintln!("exynos_csis future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
