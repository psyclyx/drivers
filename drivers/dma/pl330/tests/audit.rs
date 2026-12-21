//! Register, DMA publication, cancellation and removal checks.
mod common;
use common::*;
use hw::{
    DmaBuffer, Mmio, Segment,
    time::{ms, us},
};
use pl330::{Controller, Error, Phase, Result, regs};
use pl330_model::windows;
use probe::{Faulty, Record, Removal, audit};
async fn exercise(s: &S, m: &impl Mmio) -> Result<()> {
    let (core, ext) = windows(m);
    let mut c = Controller::new(core, Some(ext), s.alloc(1024, 64), config())?;
    let r = async {
        c.start(s).await?;
        let t = c.allocate(Some(LINE))?;
        let (_src, ring, _) = cyclic(s);
        s.with_device(|m, _| {
            m.connect(LINE, FIFO, &[]);
            m.request(LINE, 4);
        });
        c.submit(s, t, transfer(ring)).await?;
        c.wait(s, t).await?;
        c.position(t)?;
        c.stop_channel(s, t).await?;
        c.release(t)?;
        let t = c.allocate(None)?;
        let dst = s.alloc(16, 64);
        c.submit(
            s,
            t,
            dma::Transfer::Copy {
                source: Segment::new(ring.buffer.addr, 16),
                destination: dst.bus_addr(),
            },
        )
        .await?;
        c.wait(s, t).await?;
        c.stop_channel(s, t).await?;
        c.suspend(s)?;
        c.resume(s).await?;
        c.stop(s).await
    }
    .await;
    if r == Err(Error::Gone) {
        c.removed(s);
    }
    r
}
// Preserve event order in the combined trace. All of the model's
// contiguous extension words map to separate HIGH registers.
static MAP: [hw::regmap::RegInfo; regs::PL330.len() + 1] = {
    let mut out = [regs::EXTENSION[0]; regs::PL330.len() + 1];
    let mut i = 0;
    while i < regs::PL330.len() {
        out[i] = regs::PL330[i];
        i += 1;
    }
    out[i].offset = pl330_model::INSTRUCTION;
    out[i] = out[i].array(17, 4);
    out
};
#[test]
fn programs_are_published_and_windows_named() {
    let (s, _) = world();
    s.run(exercise(&s, &s.mmio())).unwrap();
    let records = s.records();
    for item in &records {
        if let Record::Mmio(io) = item.record {
            let (map, offset) = if io.offset < 0x1000 {
                (regs::PL330, io.offset)
            } else {
                (regs::EXTENSION, 0)
            };
            assert!(hw::regmap::lookup(map, offset).is_some(), "{io:?}");
        }
    }
    assert!(audit::fences(&records, &MAP).next().is_none());
    assert!(audit::sync(&records, &MAP).next().is_none());
    clean(&s);
}
#[test]
fn surprise_removal_at_every_access() {
    let run = |k| {
        let (s, _) = world();
        let removal = Removal::after(k);
        let faulty = Faulty::new(s.mmio(), &removal);
        let r = s
            .run_within(ms(10), exercise(&s, &faulty))
            .expect("bounded");
        if removal.lost_reads() > 0 {
            assert_eq!(r, Err(Error::Gone), "k={k}");
        } else {
            r.unwrap();
        }
        removal.accesses()
    };
    let count = run(u64::MAX);
    println!("removal points {count}");
    assert!(count > 100);
    for k in 0..=count {
        run(k);
    }
}
#[test]
fn canceled_start_is_stopped_before_reuse() {
    let (s, mut c) = world();
    let t = bring_up(&s, &mut c);
    let (_buf, ring, _) = cyclic(&s);
    assert!(
        s.run_within(us(1), c.submit(&s, t, transfer(ring)))
            .is_none()
    );
    assert_eq!(c.phase(t), Ok(Phase::Starting));
    s.run(c.stop_channel(&s, t)).unwrap();
    s.run(c.submit(&s, t, transfer(ring))).unwrap();
    s.run(c.stop(&s)).unwrap();
    clean(&s);
}
