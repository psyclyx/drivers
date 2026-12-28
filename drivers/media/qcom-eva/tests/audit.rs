//! Fences, cache maintenance, removal at every access and future sizes.
mod common;
use common::{
    Core, DATA, answered, buffer, cfg, clean, frame, open, read, run, session, submit, world,
};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_eva::{
    Access, Buffers, Controller, Error, Feature, Instance, Kind, Operation as Op, Result,
    SCRATCH_WORDS, SHARED, Setup, Storage, regs::EVA,
};
use qcom_eva_model::{Model, Port as Provider, Power};
use sim::Sim;

async fn work<M: Mmio>(s: &Sim<Model>, c: &mut Core<'_, M>) -> Result<()> {
    let id = session(s, c).await?;
    let job = submit(s, c, id, Kind::Config(Feature::Dmm), &[])?;
    answered(s, c, id, job).await?;
    let keep = [buffer(4096, 4096, Access::Write)];
    let job = submit(s, c, id, Kind::Persist, &keep)?;
    answered(s, c, id, job).await?;
    run(s, c, id, Op::Start).await?;
    c.instance_mut(id)?.write(s, 0, &[41; 256])?;
    let job = frame(s, c, id, 0, 1024)?;
    answered(s, c, id, job).await?;
    assert_eq!(read(s, c, id, 1024, 256), [42; 256]);
    for op in [Op::Flush, Op::Stop, Op::Close] {
        run(s, c, id, op).await?;
    }
    c.unregister(id)?;
    Ok(())
}
async fn path<M: Mmio>(s: &Sim<Model>, m: M, collapse: bool) -> Result<()> {
    let mut scratch = [0; SCRATCH_WORDS];
    let cfg = qcom_eva::Config { collapse, ..cfg() };
    let mut c = open(s, m, &mut scratch, &cfg);
    let mut power = Power::default();
    let mut provider = Provider {
        sim: s,
        power: &mut power,
    };
    let mut result = c.start(s, &mut provider).await;
    if result.is_ok() {
        result = async {
            work(s, &mut c).await?;
            c.log(s, &mut [])?;
            c.suspend(s, &mut provider).await?;
            c.resume(s, &mut provider).await
        }
        .await;
    }
    let stopped = c.stop(s, &mut provider).await;
    // Removal or not, no grant stays behind.
    assert!(s.with_device(|m, _| m.unpowered()));
    result.and(stopped)
}
fn sweep(k: u64, collapse: bool) -> u64 {
    let s = world();
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(500), path(&s, regs, collapse))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, EVA).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, EVA).collect::<Vec<_>>(), []);
        clean(&s);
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
    assert!(sweep(u64::MAX, true) > 150);
    assert!(sweep(u64::MAX, false) > 150);
}
#[test]
fn surprise_removal() {
    for collapse in [true, false] {
        let count = sweep(u64::MAX, collapse);
        eprintln!("qcom_eva removal sweep over {count} accesses, collapse {collapse}");
        for k in 0..=count {
            sweep(k, collapse);
        }
    }
}
#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl Future + Send) -> usize {
        assert_send(&f);
        let size = size_of_val(&f);
        drop(f);
        size
    }
    let h = NopHal::new();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut base = hw::BusAddr(0x4000_0000);
    let mut alloc = |n: usize| {
        let d = hw::dma::HostDma::new(vec![0u8; n], base);
        base = base.offset((n as u64).next_multiple_of(4096));
        d
    };
    let mut c = Controller::<_, _, 1, 8>::new(
        ZeroMmio,
        Buffers {
            shared: alloc(SHARED),
            scratch: &mut scratch,
        },
        cfg(),
    )
    .unwrap();
    let setup = Setup::default();
    let storage = Storage {
        scratch: alloc(setup.scratch_bytes().unwrap() as usize),
        data: alloc(DATA),
    };
    let id = c
        .register(&mut Some(Instance::new(storage, setup).unwrap()))
        .unwrap();
    let mut p = Power::default();
    let vote = c.config().policy.maximum();
    let sizes = [
        measured(c.start(&h, &mut p)),
        measured(c.scale(&h, &mut p, vote)),
        measured(c.execute(&h, id, Op::Open, |_, _| {})),
        measured(c.wait_next(&h)),
        measured(c.suspend(&h, &mut p)),
        measured(c.resume(&h, &mut p)),
        measured(c.stop(&h, &mut p)),
    ];
    eprintln!("qcom_eva future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
