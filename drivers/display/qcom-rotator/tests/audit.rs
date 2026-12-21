//! Real register path, audit and removal after every access.
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_rotator::{Controller, Error, Result, regs::MDSS};
use sim::Sim;
mod common;
use common::{cfg, job, open, world, world_with};
use qcom_rotator::{Mode, Queue, regs as r};
use qcom_rotator_model::{Model, ModelConfig, Power};

async fn path<M: Mmio>(s: &Sim<Model>, m: M, mode: Mode) -> Result<()> {
    let mut policy = cfg();
    policy.mode = mode;
    let mut c = open::<_, 3>(s, &m, &policy, 256)?;
    let mut p = Power::default();
    common::bring_up(s, &mut c, &mut p).await?;
    c.submit(s, Queue::High, &job(1))?;
    c.wait(s).await?;
    if mode == Mode::RegisterDma {
        c.submit(s, Queue::Low, &job(2))?;
        c.wait(s).await?;
    }
    c.stop(s, &mut p).await
}
async fn preview<M: Mmio>(s: &Sim<Model>, m: M, mode: Mode) -> Result<()> {
    let mut policy = cfg();
    policy.mode = mode;
    let mut c = Controller::camera(
        &m,
        hw::Window::new(&m, qcom_rotator_model::VBIF_BASE),
        policy,
        core::array::from_fn::<_, 2, _>(|_| common::private(s, s.alloc(256, 256))),
        Some(common::alloc(s, 64)),
        s.alloc(4, 4),
        3,
    )?;
    let mut p = Power::default();
    let mut bank = scm_model::display::Bank::default();
    let mut mon = scm_model::display::Monitor::endpoint(s);
    c.start(s, &mut p).await?;
    c.enter_camera(s, &mut mon, &mut bank).await?;
    c.run(s, &mut p, &job(1)).await?;
    c.stop_camera(s, &mut p, &mut mon, &mut bank).await
}
fn run(k: u64, mode: Mode, software: bool, camera: bool) -> u64 {
    let s = if software {
        world_with(ModelConfig {
            mdss: 0x4001_0030,
            ..ModelConfig::default()
        })
    } else {
        world()
    };

    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(100), async {
            if camera {
                preview(&s, regs, mode).await
            } else {
                path(&s, regs, mode).await
            }
        })
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, MDSS).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, MDSS).collect::<Vec<_>>(), []);
        assert!(s.with_device(|m, _| m.errors().is_empty()));
        assert!(r::VBIF.iter().all(|r| !r.ordered));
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
    for (mode, software, camera) in CASES {
        assert!(run(u64::MAX, mode, software, camera) > 200);
    }
}
const CASES: [(Mode, bool, bool); 6] = [
    (Mode::Direct, false, false),
    (Mode::RegisterDma, false, false),
    (Mode::RegisterDma, true, false),
    (Mode::Direct, false, true),
    (Mode::RegisterDma, false, true),
    (Mode::RegisterDma, true, true),
];

#[test]
fn surprise_removal() {
    for (mode, software, camera) in CASES {
        let count = run(u64::MAX, mode, software, camera);
        eprintln!(
            "qcom_rotator {mode:?} software={software} preview={camera} removal sweep over {count} accesses"
        );
        for k in 0..=count {
            run(k, mode, software, camera);
        }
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
    use hw::{BusAddr, dma::HostDma};
    let h = NopHal::new();
    let map = |i: u64| HostDma::new([0; 256], BusAddr(4096 * i));
    let mut c = Controller::new(ZeroMmio, ZeroMmio, cfg(), [map(1), map(2)], Some(map(3))).unwrap();
    let mut p = Power::default();
    let requests = [job(1)];
    let mut camera = Controller::camera(
        ZeroMmio,
        ZeroMmio,
        cfg(),
        [map(1), map(2)],
        Some(map(3)),
        map(4),
        4,
    )
    .unwrap();
    let mut bank = scm_model::display::Bank::default();
    let mut mon = scm_model::Model::default();
    let sizes = [
        measured(c.start(&h, &mut p)),
        measured(c.reserve(&h, &mut p, &requests)),
        measured(c.run(&h, &mut p, &requests[0])),
        measured(c.wait(&h)),
        measured(c.recover(&h, &mut p)),
        measured(c.stop(&h, &mut p)),
        measured(camera.enter_camera(&h, &mut mon, &mut bank)),
        measured(camera.leave_camera(&h, &mut mon, &mut bank)),
        measured(camera.stop_camera(&h, &mut p, &mut mon, &mut bank)),
    ];
    eprintln!("qcom_rotator future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
