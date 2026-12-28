//! Register coverage, ordering and removal at every access.
mod common;
use common::*;
use hw::Mmio;
use probe::{Faulty, Record, Removal, audit};
use qcom_dp::{Error, Pin, Result, regs};
use qcom_dp_model::{Held, Monitor, PHY, bind, resources};

async fn exercise(s: &S, m: impl Mmio + Clone) -> Result<()> {
    let mut c = bind(m, config(Pin::C, false))?;
    let mut op = resources(s);
    let r = async {
        c.start(s, &mut op).await?;
        c.probe(s).await?;
        c.read_edid(s, 0, &mut [0; 128]).await?;
        c.train(s, &mut op).await?;
        c.start_video(s, &mut op, video()).await?;
        c.hotplug()?;
        c.trouble()?;
        s.with_device(|b, _| b.monitor.drop_link());
        c.maintain(s).await?;
        c.stop_video(s, &mut op).await?;
        c.sink_power(s, false).await?;
        c.stop(s, &mut op).await
    }
    .await;
    if r == Err(Error::Gone) {
        c.release_removed(s, &mut op).await?;
    }
    assert!(c.released());
    r
}
fn board() -> S {
    world(Monitor::new(BEST), config(Pin::C, false)).0
}
#[test]
fn coverage() {
    let s = board();
    s.run(exercise(&s, s.mmio())).unwrap();
    let records: Vec<_> = s.records().into_iter().map(|r| r.record).collect();
    for r in &records {
        if let Record::Mmio(io) = r {
            let (map, offset) = if io.offset < PHY {
                (regs::DP, io.offset)
            } else {
                (regs::PHY, io.offset - PHY)
            };
            assert!(hw::regmap::lookup(map, offset).is_some(), "{io:?}");
        }
    }
    assert_eq!(audit::fences(&records, regs::DP).count(), 0);
    assert_eq!(audit::sync(&records, regs::DP).count(), 0);
}
#[test]
fn removal() {
    let run = |k| {
        let s = board();
        let removal = Removal::after(k);
        let m = Faulty::new(s.mmio(), &removal);
        let r = s
            .run_within(hw::time::ms(4000), exercise(&s, &m))
            .expect("bounded");
        if removal.lost_reads() > 0 {
            assert_eq!(r, Err(Error::Gone), "k={k}");
        } else {
            r.unwrap();
        }
        s.with_device(|b, _| assert_eq!(b.held, Held::NONE));
        removal.accesses()
    };
    let n = run(u64::MAX);
    println!("{n} accesses");
    for k in 0..=n {
        run(k);
    }
}
