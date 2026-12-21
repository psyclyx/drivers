//! Real register path, audit and removal after every access.
use exynos_g2d::{Controller, Error, Result, regs::G2D};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use sim::Sim;
mod common;
use blit::{Address, Engine};
use common::{cfg, job, layer, open, world};
use exynos_g2d_model::{Model, Power};

async fn path<M: Mmio>(s: &Sim<Model>, m: M) -> Result<()> {
    let mut c = open::<_, 3, 2>(s, &m, cfg(), 128)?;
    let mut p = Power::default();
    common::bring_up(s, &mut c, &mut p).await?;
    let layers = [layer()];
    c.buffers()
        .write(Address::base(0), &[19, 89, 128, 255])
        .unwrap();
    c.submit(s, &job(1, &layers))?;
    c.submit(s, &job(2, &layers))?;
    c.wait(s).await?;
    if c.pending() != 0 {
        c.wait(s).await?;
    }
    let mut data = [0u8; 4];
    c.buffers().read(Address::base(1), &mut data).unwrap();
    assert_eq!(data, [128, 89, 19, 255]);
    c.submit(s, &job(1, &layers))?;
    c.recover(s, &mut p).await?;
    c.stop(s, &mut p).await
}
async fn protected_path<M: Mmio>(
    s: &Sim<Model>,
    regs: M,
    monitor: impl smccc::Monitor,
) -> Result<()> {
    use video::{Arena, Protected};
    let images = core::array::from_fn(|_| {
        let d = s.alloc(128, 128);
        s.with_device(|m, _| m.map_protected(&d)).unwrap();
        let window = Arena::of(&d).unwrap();
        Protected::new(d, window)
    });
    let mut c = Controller::<_, _, 3, 2, _, _>::protected(
        regs,
        cfg(),
        images,
        common::command_memory(s, 2),
        monitor,
    )?;
    let mut power = Power::default();
    c.start(s, &mut power).await?;
    let layers = [layer()];
    c.reserve(s, &mut power, &[job(1, &layers)]).await?;
    c.submit(s, &job(1, &layers))?;
    c.submit(s, &job(2, &layers))?;
    while c.pending() != 0 {
        c.wait(s).await?;
    }
    c.submit(s, &job(1, &layers))?;
    c.recover(s, &mut power).await?;
    c.stop(s, &mut power).await
}
fn run(k: u64, protected: bool) -> u64 {
    let s = world();

    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = if protected {
        let window = hw::Window::new(Faulty::new(s.mmio(), &plan), exynos_g2d_model::MONITOR);
        let monitor = smccc_model::Conduit::new(&s, window);
        s.run_within(ms(100), protected_path(&s, regs, monitor))
    } else {
        s.run_within(ms(100), path(&s, regs))
    }
    .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, G2D).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, G2D).collect::<Vec<_>>(), []);
        s.with_device(|m, _| {
            assert_eq!(m.errors().len(), 0);
            assert_eq!(m.frames().len(), 2);
            assert_eq!(m.resets(), 3);
            assert!(!m.monitor().engine());
            assert_eq!(m.monitor().calls().len(), if protected { 4 } else { 0 });
        });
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
    for protected in [false, true] {
        assert!(run(u64::MAX, protected) > 130);
    }
}

#[test]
fn surprise_removal() {
    for protected in [false, true] {
        let count = run(u64::MAX, protected);
        eprintln!("exynos_g2d removal sweep over {count} accesses, protected {protected}");
        for k in 0..=count {
            run(k, protected);
        }
    }
}
#[test]
fn futures_are_send_and_bounded() {
    use exynos_g2d::{Performance, Point, Resources, Vote};
    use hw::{
        BusAddr, NopHal,
        dma::HostDma,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let size = core::mem::size_of_val(&f);
        drop(f);
        size
    }
    let h = NopHal::new();
    let map = |base| HostDma::new(vec![0u8; 16384], BusAddr(base));
    let mut c =
        Controller::<_, _, 2, 1>::new(ZeroMmio, cfg(), [map(16384), map(32768)], map(65536))
            .unwrap();
    let mut p = Power::default();
    let layers = [layer()];
    let streams = [job(1, &layers)];
    let buffers = [16384, 32768]
        .map(|addr| hw::dma::memory::Protected::new((), hw::Segment::new(BusAddr(addr), 16384)));
    let mut protected = Controller::<_, _, 2, 1, _, _>::protected(
        ZeroMmio,
        cfg(),
        buffers,
        map(65536),
        smccc_model::Model::default(),
    )
    .unwrap();
    let mut clocks = clock_model::Model::default();
    let mut traffic = interconnect_model::Directional::default();
    let mut binding = Performance {
        clocks: &mut clocks,
        fabric: &mut traffic,
        bus: &mut (),
        gate: 1u8,
        internal: 2,
        points: &[Point::from_khz(10_000, 30_000)],
    };
    let sizes = [
        measured(c.start(&h, &mut p)),
        measured(c.reserve(&h, &mut p, &streams)),
        measured(c.run(&h, &mut p, &streams[0])),
        measured(c.wait(&h)),
        measured(c.recover(&h, &mut p)),
        measured(c.stop(&h, &mut p)),
        measured(c.isolated(&h, &mut p)),
        measured(protected.run(&h, &mut p, &streams[0])),
        measured(protected.stop(&h, &mut p)),
        measured(protected.isolated(&h, &mut p)),
        measured(binding.set(&h, Vote::IDLE)),
        measured(c.run(&h, &mut binding, &streams[0])),
    ];
    eprintln!("exynos_g2d future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
