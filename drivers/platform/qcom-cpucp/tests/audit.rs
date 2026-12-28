//! Register ordering and surprise removal on every access boundary.
mod common;
use common::{perf, run as drive, vendor, world};
use hw::Mmio;
use probe::{Faulty, Removal, audit};
use qcom_cpucp::{Error, Inbox, Irq, Receiver, regs};
use qcom_cpucp_model::{EVENTS, Model, RX};
use scmi::perf::Level;
use sim::Sim;

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let sim = world();
    let io = Faulty::new(sim.mmio(), plan);
    let r = drive(&sim, async {
        let mut r = Receiver::new(io.window(RX));
        r.start()?;
        r.enable(1, true)?;
        let mut p = perf(&io);
        p.start(&sim).await?;
        let d = p.domain(&sim, 0).await?;
        let mut levels = [Level::default(); 16];
        let n = p.levels(&sim, &d, &mut levels).await?;
        p.set(&sim, &d, &levels[n - 1]).await?;
        p.get(&sim, &d).await?;
        sim.with_device(|d, _| {
            d.notify(1, 0x13, 1, &[0, 0, u32::MAX]);
        });
        assert_eq!(Irq::new(io.window(RX)).take(2)?.iter().count(), 1);
        let mut buf = [0; 4];
        let mut inbox = Inbox::new(io.window(EVENTS), 0x80);
        assert!(inbox.take(&mut buf)?.is_some());
        vendor(&io).memlat_stop(&sim).await?;
        r.stop()
    });
    (sim, r)
}
#[test]
fn audit_and_removal() {
    let whole = Removal::after(u64::MAX);
    let (sim, r) = run(&whole);
    r.unwrap();
    let trace = sim.records();
    for map in [regs::TX, regs::RX, regs::SHMEM] {
        assert_eq!(audit::sync(&trace, map).count(), 0);
    }
    println!("{} accesses", whole.accesses());
    for k in 0..=whole.accesses() {
        let cut = Removal::after(k);
        match run(&cut).1 {
            Ok(()) => assert_eq!(cut.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
