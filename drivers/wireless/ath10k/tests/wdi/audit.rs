//! DMA ordering and surprise removal through CE5 setup and use.
use super::{common::*, ignore};
use ath10k::{Controller, Error, Result, regs, target::FRAME, wdi::Request};
use ath10k_model::Model;
use hw::{Mmio, time::ms};
use probe::{
    audit,
    fault::{Faulty, Removal},
};
use sim::Sim;

async fn exercise(sim: &S, m: impl Mmio) -> Result<()> {
    let mut b = [0; FRAME];
    let mut c = Controller::new(m, alloc(sim, DEPTHS), config())?;
    c.configure(sim)?;
    c.start_htc(sim, &mut b).await?;
    let mut d = data(sim, SETTINGS);
    c.start_htt(sim, &mut d, &mut b, ignore).await?;
    let mut offload = prepared(sim, &d);
    offload.bind(&mut c, sim, &d, BELLS, &mut b, ignore).await?;
    offload.enable(&mut c, sim, &mut b, ignore).await?;
    offload
        .issue(&mut c, sim, Request::Stats, &mut b, ignore)
        .await?;
    offload.pause(&mut c, sim, &mut b, ignore).await?;
    c.drain(sim).await?;
    c.quiesce(sim)?;
    sim.with_device(|m, _| m.reset());
    c.after_reset(sim);
    offload.after_reset(sim);
    d.after_reset(|_| panic!());
    Ok(())
}

#[test]
fn shared_ring_fences() {
    let sim = Sim::new(Model::new(firmware()), BASE);
    sim.run(exercise(&sim, sim.mmio())).unwrap();
    let t = sim.records();
    assert_eq!(audit::fences(&t, regs::CE).next(), None);
    assert_eq!(audit::sync(&t, regs::CE).next(), None);
    assert_clean(&sim);
}

#[test]
fn surprise_removal_at_every_access() {
    let run = |k| {
        let sim = Sim::new(Model::new(firmware()), BASE);
        let removal = Removal::after(k);
        let m = Faulty::new(sim.mmio(), &removal);
        let result = sim.run_within(ms(10), exercise(&sim, m)).unwrap();
        if removal.lost_reads() > 0 {
            assert_eq!(result, Err(Error::Gone), "k={k}");
        } else {
            result.unwrap();
        }
        removal.accesses()
    };
    let n = run(u64::MAX);
    println!("ath10k WDI2 accesses {n}");
    for k in 0..=n {
        run(k);
    }
}
