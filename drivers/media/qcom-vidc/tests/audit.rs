//! Real register path, audit and removal after every access.
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_vidc::{Controller, Error, Result, regs::VIDC};
use sim::Sim;
mod common;
use common::{cfg, decoder, instance, open, stage, world};
use qcom_vidc::{
    Buffers, Event, Instance, Operation as Op, Phase, Pixel, Storage,
    transport::{SCRATCH_WORDS, SHARED},
};
use qcom_vidc_model::{Model, Picture, Power};
use video::{Port, Session};

async fn path<M: Mmio>(s: &Sim<Model>, m: M) -> Result<()> {
    let mut scratch = [0u32; SCRATCH_WORDS];
    let mut c = open(s, m, &mut scratch)?;
    let setup = decoder(Pixel::Nv12);
    let id = c.register(instance(s, setup))?;
    let mut p = Power::default();
    common::bring_up(s, &mut c, &mut p).await?;
    for op in [Op::Open, Op::Configure, Op::Load, Op::Start] {
        c.execute(s, id, op, |_| {}).await?;
    }
    c.scale(s, &mut p).await?;
    let request = stage(s, &mut c, id, 0);
    s.with_device(|m, _| {
        m.picture(
            id.raw(),
            Picture {
                data: b"frame".to_vec(),
                ..Picture::default()
            },
        );
    });
    c.enqueue(s, id, request)?;
    assert!(matches!(c.wait_next(s).await?.event, Event::Input(..)));
    assert!(matches!(c.wait_next(s).await?.event, Event::Private(_)));
    assert!(matches!(c.wait_next(s).await?.event, Event::Output(..)));
    let mut view = c.session(id)?;
    view.frames(Port::Input)
        .release(request.input.unwrap().ticket)
        .unwrap();
    let mut frames = view.frames(Port::Output);
    let ticket = request.output.unwrap();
    let mut data = [0; 5];
    frames.read(s, ticket, 0, &mut data).unwrap();
    assert_eq!(data, *b"frame");
    frames.release(ticket).unwrap();
    c.suspend(s, &mut p).await?;
    c.resume(s, &mut p).await?;
    for op in [Op::Pause, Op::Resume, Op::Stop, Op::Release, Op::End] {
        c.execute(s, id, op, |_| {}).await?;
    }
    assert_eq!(c.instance(id)?.phase(), Phase::Closed);
    c.unregister(id)?;
    c.stop(s, &mut p).await
}
fn run(k: u64) -> u64 {
    let s = world();

    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(500), path(&s, regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, VIDC).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, VIDC).collect::<Vec<_>>(), []);
        assert_eq!(s.with_device(|m, _| m.violation()), None);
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
    assert!(run(u64::MAX) > 75);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("qcom_vidc removal sweep over {count} accesses");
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
    let mut scratch = [0u32; SCRATCH_WORDS];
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
    let storage = Storage::new(alloc(32768), alloc(4096), alloc(65536));
    let id = c
        .register(Instance::new(storage, decoder(Pixel::Nv12Ubwc)).unwrap())
        .unwrap();
    let mut p = Power::default();
    let sizes = [
        measured(c.start(&h, &mut p)),
        measured(c.scale(&h, &mut p)),
        measured(c.boost(&h, &mut p)),
        measured(c.execute(&h, id, Op::Open, |_| {})),
        measured(c.wait_next(&h)),
        measured(c.suspend(&h, &mut p)),
        measured(c.resume(&h, &mut p)),
        measured(c.stop(&h, &mut p)),
    ];
    eprintln!("qcom_vidc future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
