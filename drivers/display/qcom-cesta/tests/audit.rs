//! Ordering, removal at every access and `Send`.
use hw::{Kind, NopHal};
use probe::{Faulty, Removal, audit};
use qcom_cesta::{Demand, Error, Mode, Timeouts, Voter, Windows};
use qcom_cesta_model::{Bus, Model, Votes, bind};
use sim::{DMA_BASE, Sim};

const PANEL: Mode = Mode::Command {
    interface: 1,
    sleep: true,
};
const MONITOR: Mode = Mode::Video {
    interface: 0,
    sleep: true,
};
fn need(clock: u32) -> Demand {
    Demand::Frame {
        sum: clock / 2,
        clock,
        bandwidth: 1_000_000_000,
    }
}
fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let regs = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(hw::time::s(1), async {
            let mut votes = Votes::default();
            let mut v = bind(&regs);
            v.start(&s)?;
            v.hold(&s, &mut votes, 650_000_000).await?;
            for (i, mode) in [(1, PANEL), (2, MONITOR)] {
                let bus = &mut Bus(i);
                for clock in [600_000_000, 100_000_000, 100_000_000] {
                    let f = v.begin(&s, &mut votes, bus, i, mode, need(clock)).await?;
                    if let Some(f) = f {
                        let now = s.now();
                        s.with_device(|d, _| d.flush(now, &f));
                    }
                    v.settle(&s, i).await?;
                    v.complete(&s, &mut votes, bus, i).await?;
                }
                v.status(i)?;
                v.recover(i)?;
                v.end(&s, &mut votes, bus, i).await?;
            }
            v.hold(&s, &mut votes, 0).await?;
            let now = s.now();
            s.with_device(|d, _| d.release(now));
            v.stop(&s).await
        })
        .expect("stalled");
    (s, r)
}
#[test]
fn audit_and_removal() {
    let full = Removal::after(u64::MAX);
    let (s, r) = run(&full);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, &[]).count(), 0);
    assert_eq!(audit::sync(&trace, &[]).count(), 0);
    s.with_device(|d, _| assert_eq!(d.violations, [""; 0]));
    println!("{} accesses", full.accesses());
    sim::sweep(full.accesses(), |k| {
        let plan = Removal::after(k);
        match run(&plan).1 {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "at {k}"),
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "at {k}"),
        }
    });
}
#[test]
fn send() {
    let h = NopHal::new();
    let regs = || hw::testing::PresetMmio(&[]);
    let mut v = Voter::new(
        Windows {
            power: regs(),
            clients: regs(),
            gate: regs(),
        },
        Timeouts::LINUX,
    );
    println!("voter {}", size_of_val(&v));
    let (mut votes, mut bus) = (Votes::default(), Bus(1));
    macro_rules! check {
        ($name:literal, $f:expr) => {{
            let f = $f;
            hw::testing::assert_send(&f);
            println!("{} {}", $name, size_of_val(&f));
        }};
    }
    check!("hold", v.hold(&h, &mut votes, 0));
    let begin = v.begin(&h, &mut votes, &mut bus, 1, PANEL, Demand::Most);
    check!("begin", begin);
    check!("settle", v.settle(&h, 1));
    check!("complete", v.complete(&h, &mut votes, &mut bus, 1));
    check!("end", v.end(&h, &mut votes, &mut bus, 1));
    check!("stop", v.stop(&h));
}
