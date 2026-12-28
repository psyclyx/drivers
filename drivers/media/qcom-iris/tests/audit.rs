//! Fences, cache maintenance, removal at every access and future sizes.
mod common;
use common::{
    Core, cfg, clean, decoder, encoder, feed, header, instance, next, offer, open, run, world,
};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_iris::{
    Buffers, Codec, Controller, Error, Event, Instance, Operation as Op, Port, Result,
    SCRATCH_WORDS, SHARED, Setup, Storage, regs::IRIS,
};
use qcom_iris_model::{Item, Model, Port as Provider, Power};
use sim::Sim;

async fn session<M: Mmio>(s: &Sim<Model>, c: &mut Core<'_, M>, setup: Setup) -> Result<()> {
    let id = c.register(&mut Some(instance(s, setup)))?;
    run(s, c, id, Op::Open).await?;
    s.with_device(|m, _| {
        m.script(id.raw(), Item::picture(b"frame").header(header(320, 240)));
    });
    if setup.mode().decoding() {
        run(s, c, id, Op::Start(Port::Input)).await?;
        feed(s, c, id, 0, b"stream", 1)?;
        assert!(matches!(next(s, c, id).await?, Event::Settings(Ok(_))));
        run(s, c, id, Op::Start(Port::Output)).await?;
        offer(s, c, id, 0)?;
    } else {
        run(s, c, id, Op::Start(Port::Input)).await?;
        run(s, c, id, Op::Start(Port::Output)).await?;
        offer(s, c, id, 0)?;
        feed(s, c, id, 0, b"stream", 1)?;
    }
    assert!(matches!(next(s, c, id).await?, Event::Input(_)));
    let Event::Output(done) = next(s, c, id).await? else {
        panic!("no picture");
    };
    assert_eq!(common::read(s, c, id, done.ticket, 5), b"frame");
    c.execute(s, id, Op::Drain, |_, _| {}).await?;
    assert!(matches!(next(s, c, id).await?, Event::End(_)));
    for op in [
        Op::Resume,
        Op::Stop(Port::Output),
        Op::Stop(Port::Input),
        Op::Close,
    ] {
        run(s, c, id, op).await?;
    }
    c.unregister(id)?;
    Ok(())
}
async fn path<M: Mmio>(s: &Sim<Model>, m: M) -> Result<()> {
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(s, m, &mut scratch, &cfg());
    let mut power = Power::default();
    let mut provider = Provider {
        sim: s,
        power: &mut power,
    };
    let mut result = c.start(s, &mut provider).await;
    if result.is_ok() {
        result = async {
            session(s, &mut c, Setup::Decode(decoder(Codec::Hevc))).await?;
            session(s, &mut c, Setup::Encode(encoder(Codec::H264))).await?;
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
fn sweep(k: u64) -> u64 {
    let s = world();
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(500), path(&s, regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, IRIS).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, IRIS).collect::<Vec<_>>(), []);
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
    assert!(sweep(u64::MAX) > 150);
}
#[test]
fn surprise_removal() {
    let count = sweep(u64::MAX);
    eprintln!("qcom_iris removal sweep over {count} accesses");
    for k in 0..=count {
        sweep(k);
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
    let mut base = sim::DMA_BASE;
    let mut alloc = |n| {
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
    let setup = Setup::Decode(decoder(Codec::H264));
    let storage = Storage {
        work: alloc(setup.plan(2).unwrap().bytes() as usize),
        input: alloc(4096),
        output: alloc(4096),
    };
    let id = c
        .register(&mut Some(Instance::new(storage, setup, 2).unwrap()))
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
    eprintln!("qcom_iris future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
