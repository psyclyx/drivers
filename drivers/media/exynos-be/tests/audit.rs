//! Observe DMA fences with the real controller and remove at every MMIO access.
mod common;
use blit::Address;
use common::*;
use exynos_be::{
    Block, Controller, Error, Image, Input, Job, Output, Packing, Result, Size, Stage, mcfp, rgbp,
    yuvp,
};
use exynos_be_model::Model;
use hw::{Mmio, time::ms};
use pablo_cmdq::regs::COMMON;
use probe::{Faulty, Removal, audit};
use sim::Sim;

const BLOCKS: [Block; 3] = [Block::Rgbp, Block::Mcfp, Block::Yuvp];

async fn path<M: Mmio>(s: &Sim<Model>, mmio: M, block: Block) -> Result<()> {
    let yuv = |i| Image::new(i, Packing::Bits8);
    let size = square();
    let source = Size::new(32, 32)?;
    let rgb = rgbp::Frame {
        target: size,
        detail: Some(Address::base(1)),
        ..rgbp::Frame::new(source, rgbp::Order::Rggb, Output::Both(yuv(0)))
    };
    let mcf = mcfp::Frame {
        mode: mcfp::Mode::Normal {
            previous: yuv(1),
            weights: Address::base(2),
            update: Some(Address::base(3)),
        },
        output: Output::Memory(yuv(4)),
        motion: Some(mcfp::Motion {
            at: Address::base(5),
            x: 0,
            y: 0,
        }),
        saturation: Some(Address::base(6)),
        drc: Some(mcfp::Distribution {
            current: Address::base(7),
            previous: Address::base(8),
        }),
        ..mcfp::Frame::new(size, Input::Memory(yuv(0)))
    };
    let yuvp = yuvp::Frame {
        segmentation: Some(yuvp::Segmentation {
            at: Address::base(2),
            width: 4,
            rows: 4,
            consumers: yuvp::Consumers::NOISE,
        }),
        drc: Some(yuvp::Distribution {
            at: Address::base(3),
            columns: 4,
            rows: 4,
            dual: true,
        }),
        histogram: Some(yuvp::Histogram {
            at: Address::base(4),
            rows: 1,
        }),
        ..yuvp::Frame::new(size, Input::Memory(yuv(0)), Output::Memory(yuv(1)))
    };
    let stage = match block {
        Block::Rgbp => Stage::Rgbp(&rgb),
        Block::Mcfp => Stage::Mcfp(&mcf),
        Block::Yuvp => Stage::Yuvp(&yuvp),
    };
    let job = Job::new(67, stage);
    for dma in [false, true] {
        let loader = if dma {
            Some(arena(s, job.loader_bytes()?))
        } else {
            None
        };
        let mut c = Controller::new(&mmio, cfg(block), allocate::<9>(s, 1024), loader)?;
        c.start(s).await?;
        c.submit(s, job)?;
        if block == Block::Rgbp {
            feed(s, source, 35);
        }
        c.wait(s).await?;
        c.recover(s).await?;
        c.stop(s).await?;
    }
    Ok(())
}

fn run(block: Block, after: u64) -> u64 {
    let s = world(block);
    let plan = Removal::after(after);
    let regs = Faulty::new(s.mmio(), &plan);
    let done = s
        .run_within(ms(100), path(&s, regs, block))
        .unwrap_or_else(|| panic!("{block:?} hung after {after}"));
    if after == u64::MAX {
        done.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, COMMON).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&trace, COMMON).collect::<Vec<_>>(), []);
    } else {
        match done {
            Ok(()) => assert_eq!(
                plan.lost_reads(),
                0,
                "{block:?} ignored removal after {after}"
            ),
            Err(e) => assert_eq!(e, Error::Gone, "{block:?} after {after}"),
        }
    }
    plan.accesses()
}

#[test]
fn clean_path() {
    for block in BLOCKS {
        assert!(run(block, u64::MAX) > 170);
    }
}
#[test]
fn surprise_removal() {
    for block in BLOCKS {
        let n = run(block, u64::MAX);
        eprintln!("{block:?} removal sweep over {n} accesses");
        for after in 0..=n {
            run(block, after);
        }
    }
}
#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        dma::HostDma,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let bytes = core::mem::size_of_val(&f);
        drop(f);
        bytes
    }
    let h = NopHal::new();
    let storage = core::array::from_fn::<_, 9, _>(|i| {
        HostDma::new([0; 64], hw::BusAddr(0x1000 + i as u64 * 64))
    });
    let mut c = Controller::new(ZeroMmio, cfg(Block::Mcfp), storage, None).unwrap();
    let sizes = [
        measured(c.start(&h)),
        measured(c.wait(&h)),
        measured(c.recover(&h)),
        measured(c.stop(&h)),
    ];
    eprintln!("exynos_be future sizes {sizes:?}");
    assert!(sizes.iter().all(|n| *n < 4096));
}
