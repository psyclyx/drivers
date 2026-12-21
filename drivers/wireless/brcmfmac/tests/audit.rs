//! Shared removal sweep across PCI, BAR0, TCM and DMA boundaries.
mod common;
use brcmfmac::{Buffer, Controller, Device, Error, Flow, Result, Ring, Slot, Wake};
use brcmfmac_model::{ModelConfig, TCM};
use common::*;
use hw::{Mmio, PciConfig, Window, time::ms};
use probe::{Faulty, FaultyConfig, Removal};

fn variant(aggregate: bool) -> ModelConfig {
    let mut cfg = ModelConfig::default();
    if !aggregate {
        cfg.features |= brcmfmac::Features::MAILBOX;
    }
    cfg
}

async fn exercise(s: &S, m: &impl Mmio, p: &impl PciConfig, aggregate: bool) -> Result<()> {
    let mut ctrl = Controller::new(
        Window::new(m, 0),
        Window::new(m, TCM),
        config(variant(aggregate)),
    )?;
    ctrl.prepare(s, p).await?;
    ctrl.boot(s, p, &image()).await?;
    let mut flows = [Flow::EMPTY; 2];
    let mut slots = [Slot::EMPTY; 4];
    let mut device = Device::new(ctrl, s.alloc(4096, 128), &mut flows, &mut slots);
    let rx: [_; 4] = core::array::from_fn(|_| s.alloc(64, 8));
    if aggregate {
        s.with_device(|m, _| m.offer_aggregation(0x0e, 10, 7));
        let modes = device.controller().aggregate_offer()?.modes();
        device.start_aggregated(s, DEPTHS, Wake::InBand, brcmfmac::TxTags::NONE, modes)?;
        for (i, pair) in rx.as_chunks::<2>().0.iter().enumerate() {
            for page in pair {
                hw::DmaBuffer::sync_for_device(page, 0, 64);
            }
            let id = i as u64 * 2;
            device.post_pair(s, [(segment(&pair[0]), id), (segment(&pair[1]), id + 1)])?;
        }
        let n = s.with_device(|m, cx| m.receive_many(cx, 0, &[("bulk".as_bytes(), 0, 0); 4]));
        for _ in 0..n {
            device.poll(s, Ring::Receive)?;
        }
    } else {
        device.start(s, DEPTHS, Wake::InBand)?;
        device.post(s, Buffer::Receive, segment(&rx[0]), 7)?;
    }
    device.create(s, KEY)?;
    device.controller().irq_handle().take_irq()?;
    device.poll(s, Ring::Control)?;
    let mut control = brcmfmac::Control::new(s.alloc(128, 128), s.alloc(128, 128));
    control
        .session(&mut device, s, 0, |_| {})
        .infrastructure()
        .await?;
    device.allow_sleep(s).await?;
    if aggregate {
        device.poll(s, Ring::Control)?;
    } else {
        device.take_mailbox()?;
    }
    device.answer_sleep(s, true).await?;
    device.wake(s, |_| {}).await?;
    device.suspend(s, |_| {}).await?;
    device.resume(s).await?;
    device.stop(s, p).await
}

#[test]
fn registers_and_dma_ordering() {
    for aggregate in [false, true] {
        check_order(aggregate);
    }
}
fn check_order(aggregate: bool) {
    let (s, _, p) = world_with(variant(aggregate));
    s.run(exercise(&s, &s.mmio(), &p, aggregate)).unwrap();
    control::check(&s);
}

#[test]
fn surprise_removal_at_every_access() {
    for aggregate in [false, true] {
        remove(aggregate);
    }
}
fn remove(aggregate: bool) {
    let run = |k| {
        let (s, _, p) = world_with(variant(aggregate));
        let removal = Removal::after(k);
        let m = Faulty::new(s.mmio(), &removal);
        let pci = FaultyConfig::new(p, &removal);
        let result = s
            .run_within(ms(2), exercise(&s, &m, &pci, aggregate))
            .expect("bounded");
        if removal.lost_reads() != 0 {
            assert_eq!(result, Err(Error::Gone), "access {k}");
        } else {
            result.unwrap();
        }
        removal.accesses()
    };
    let accesses = run(u64::MAX);
    println!("mailbox aggregate={aggregate} {accesses} accesses");
    assert!(accesses > 200);
    for k in 0..=accesses {
        run(k);
    }
}
