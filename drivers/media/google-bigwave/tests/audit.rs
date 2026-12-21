//! Real register path, audit and removal after every access.
mod common;
#[path = "common/policy.rs"]
mod policy;
use common::*;
use google_bigwave::{Access, Controller, Error, Profile, Result, regs::BIGWAVE};
use google_bigwave_model::Model;
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use sim::Sim;
use video::Direction;

async fn path<M: Mmio>(s: &Sim<Model>, m: M) -> Result<()> {
    let rules = fields();
    let mut storage = [0u32; WORDS];
    let mut c = Controller::<_, _, 2, 4>::new(m, cfg())?;
    let profile = Profile::new(&rules)?;
    let id = c.open(profile, &mut storage, stream())?;
    let source = c.map(id, alloc(s), Access::Read)?;
    let target = c.map(id, alloc(s), Access::Write)?;
    let ports = Ports {
        session: id,
        source,
        target,
    };
    let identity = c.start(s).await?;
    assert!(
        identity
            .capabilities
            .contains(google_bigwave::Capabilities::AV1)
    );
    for direction in [Direction::Decode, Direction::Encode] {
        c.write(source, 20, b"hello")?;
        let token = push(&mut c, ports, direction)?;
        assert_eq!(c.next_job()?.unwrap().token(), token);
        let plan = c.next_job()?.unwrap();
        s.with_device(|m, _| m.enqueue(script()));
        let done = c.execute(s, plan).await?;
        assert!(done.successful());
        assert_eq!(done.token, token);
        let (result, data) = c.session(id)?.result().unwrap();
        assert_eq!(result, done);
        assert_eq!(data[2], done.status.0);
        assert_eq!(data[12], 0x1234_5678);
        assert_eq!(data[13], u32::MAX);
        assert_eq!(
            done.last_read,
            c.session(id)?.mapping(source)?.0.base() + 20
        );
        assert_eq!(
            done.last_write,
            c.session(id)?.mapping(target)?.0.base() + 129
        );
        assert_eq!(done.work.direction, direction);
        let mut output = [0; 5];
        c.read(s, target, 129, &mut output)?;
        assert_eq!(output, [5, 4, 3, 2, 1]);
        s.with_device(|m, _| {
            let job = m.requests().last().unwrap();
            assert_eq!(job.reads, [b"hello"]);
            assert_eq!(job.direction, direction);
            assert!(job.high_depth);
            assert_eq!(m.failure(), None);
        });
        c.release(token)?;
    }
    let token = push(&mut c, ports, Direction::Decode)?;
    c.launch(s, c.next_job()?.unwrap())?;
    let aborted = c.abort(s, token).await?;
    assert!(!aborted.successful());
    c.release(token)?;
    let src = c.unmap(source)?;
    let dst = c.unmap(target)?;
    s.with_device(|m, _| {
        m.unmap(&src);
        m.unmap(&dst);
    });
    c.close(id)?;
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
        assert_eq!(audit::fences(&t, BIGWAVE).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, BIGWAVE).collect::<Vec<_>>(), []);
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
    assert!(run(u64::MAX) > 100);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("google_bigwave removal sweep over {count} accesses");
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
    use hw::{BusAddr, dma::HostDma, hal::block_on};
    let h = NopHal::new();
    let rules = fields();
    let mut storage = [0u32; WORDS];
    let mut config = cfg();
    config.required = google_bigwave::Capabilities(0);
    let mut c = Controller::<_, _, 1, 2>::new(ZeroMmio, config).unwrap();
    let session = c
        .open(Profile::new(&rules).unwrap(), &mut storage, stream())
        .unwrap();
    let source = c
        .map(
            session,
            HostDma::new(vec![0u8; 8192], BusAddr(0x2000)),
            Access::Read,
        )
        .unwrap();
    let target = c
        .map(
            session,
            HostDma::new(vec![0u8; 8192], BusAddr(0x4000)),
            Access::Write,
        )
        .unwrap();
    let p = Ports {
        session,
        source,
        target,
    };
    block_on(c.start(&h), || panic!("idle ZeroMmio")).unwrap();
    let token = push(&mut c, p, Direction::Decode).unwrap();
    let dispatch = c.next_job().unwrap().unwrap();
    let mut votes = google_bigwave::Votes::default();
    let mut clocks = clock_model::Model::default();
    let mut fabric = interconnect_model::Directional::default();
    let mut provider = google_bigwave::Performance {
        clocks: &mut clocks,
        clock_bus: &mut (),
        fabric: &mut fabric,
        fabric_bus: &mut (),
        core: 0_u8,
        memory: None,
    };
    let table = policy::policy(config.revision);
    let sizes = [
        measured(c.start(&h)),
        measured(c.execute(&h, dispatch)),
        measured(c.wait(&h)),
        measured(c.abort(&h, token)),
        measured(c.recover(&h)),
        measured(c.stop(&h)),
        measured(c.reserve(&h, table, &mut votes, &mut provider)),
        measured(votes.restore(&mut provider, &h)),
    ];
    eprintln!("google_bigwave future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
