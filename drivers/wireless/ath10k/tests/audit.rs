//! DMA cache and ownership boundaries, plus bounded removal.
mod common;
use ath10k::{Controller, Error, Profile, Result, Rx, Service, regs, target::FRAME};
use ath10k_model::{Model, ModelConfig};
use common::*;
use hw::{Mmio, time::ms};
use probe::{
    audit,
    fault::{Faulty, Removal},
};
use sim::Sim;

async fn exercise(s: &S, m: impl Mmio) -> Result<()> {
    let mut out = [0; FRAME];
    let mut c = Controller::new(m, alloc(s, DEPTHS), config())?;
    c.configure(s)?;
    c.start_htc(s, &mut out).await?;
    c.send(s, Service::Wmi, b"credit")?;
    c.send(s, Service::Htt, b"data")?;
    c.drain(s).await?;
    let mut seen = 0u8;
    for _ in 0..2 {
        match c.poll(s, &mut out)? {
            Some(Rx::Wmi(b"credit")) => seen |= 1,
            Some(Rx::Htt(b"data")) => seen |= 2,
            _ => {}
        }
    }
    c.quiesce(s)?;
    assert_eq!(seen, 3);
    c.after_reset(s);
    Ok(())
}

#[test]
fn dma_publication_and_sync() {
    let s = Sim::new(Model::new(ModelConfig::default()), BASE);
    s.run(exercise(&s, s.mmio())).unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, regs::CE).next(), None);
    assert_eq!(audit::sync(&trace, regs::CE).next(), None);
    assert_clean(&s);
}
#[test]
fn surprise_removal_at_every_access() {
    let run = |k| {
        let s = Sim::new(Model::new(ModelConfig::default()), BASE);
        let fault = Removal::after(k);
        let m = Faulty::new(s.mmio(), &fault);
        let result = s.run_within(ms(5), exercise(&s, m)).expect("deadline");
        if fault.lost_reads() > 0 {
            assert_eq!(result, Err(Error::Gone), "k={k}");
        } else {
            result.unwrap();
        }
        fault.accesses()
    };
    let n = run(u64::MAX);
    println!("ath10k transport accesses {n}");
    for k in 0..=n {
        run(k);
    }
}

async fn full_stack(s: &S, mmio: impl Mmio, profile: Profile) -> Result<()> {
    use ath10k::{
        htt::Format,
        wmi::{Request, Sleep},
    };
    let mut ctl = Controller::with_profile(mmio, alloc(s, DEPTHS), config(), profile)?;
    let mut fw = Fw::new(s.alloc(1024, 64), Format::Native);
    let mut plane = profile_data(s, SETTINGS, profile);
    let mut storage = Scratch::new();
    let mut io = storage.workspace();
    ctl.start(s, &mut fw, &mut plane, &mut io, |_| Ok(()))
        .await?;
    let mut owner = fw.management()?;
    owner
        .issue(&mut ctl, s, Request::Echo(5), &mut io, |_| Ok(()))
        .await?;
    owner
        .suspend(&mut ctl, s, Sleep::Wireless, &plane, &mut io, |_| Ok(()))
        .await?;
    assert!(!ctl.wake_pending(s)?);
    owner.resume(&mut ctl, s, &mut io, |_| Ok(())).await?;
    ctl.quiesce(s)?;
    ctl.after_reset(s);
    fw.after_reset();
    plane.after_reset(|_| panic!("unexpected data packet"));
    owner.after_reset(|_| panic!("unexpected management packet"));
    Ok(())
}

#[test]
fn full_stack_ownership() {
    let s = Sim::new(Model::new(ModelConfig::firmware()), BASE);
    s.run(full_stack(&s, s.mmio(), Profile::Ath10k)).unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, regs::CE).next(), None);
    assert_eq!(audit::sync(&trace, regs::CE).next(), None);
    assert_clean(&s);
}

#[test]
fn surprise_removal_during_full_stack() {
    sweep(Profile::Ath10k);
}
#[test]
fn adrastea_setup_and_suspend_removal() {
    sweep(Profile::ADRASTEA);
}
fn sweep(profile: Profile) {
    let run = |k| {
        let s = Sim::new(Model::new(ModelConfig::firmware()), BASE);
        let fault = Removal::after(k);
        let mmio = Faulty::new(s.mmio(), &fault);
        let result = s
            .run_within(ms(5), full_stack(&s, mmio, profile))
            .expect("deadline");
        if fault.lost_reads() > 0 {
            assert_eq!(result, Err(Error::Gone), "k={k}");
        } else {
            result.unwrap();
        }
        fault.accesses()
    };
    let n = run(u64::MAX);
    println!("ath10k {profile:?} full-stack accesses {n}");
    for k in 0..=n {
        run(k);
    }
}
