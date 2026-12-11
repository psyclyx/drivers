//! Surprise removal of the host controller at every host operation
//! (`ModelHost::vanish_after(k)` through `usb_model::sweep`) over the NCM
//! function's enumeration, `cdc_ncm_bind` (NTB parameters, format, input
//! size, datagram size, altsetting), an aggregated NTB sent, a receive
//! transfer parsed, and a notification read. Each run must end in an
//! error whose kind is Gone (a data-path completion reporting the host
//! gone counts, and its `After` must be `Stop`): never a panic, a hang or
//! `Ok`.

mod common;

use core::time::Duration;

use common::*;
use hw::error::Kind;
use hw::{DmaBuffer, Segment};
use usb::host::TransferError;
use usb::wire::ch9::Speed;
use usb_model::ncm::{EP_IN, NcmFunction, NcmModelConfig};
use usb_model::sweep::{End, run_bounded, sweep};
use usb_ncm::{After, Binding, Ncm, Push};

/// A data-path status as a sweep outcome: the host gone must also stop
/// the URB loop.
fn data(what: &'static str, r: Result<(), TransferError>) -> Result<(), End> {
    match r {
        Ok(()) => Ok(()),
        Err(e) if After::from_status(&Err(e)) != After::Stop => {
            Err(End::err(what, Kind::Device, &e))
        }
        Err(e) => Err(End::err(what, e.kind(), &e)),
    }
}

/// Poll until `(dev, ep)` completes; its status as a sweep outcome.
fn complete(w: &mut World, dev: &usb::Device, ep: u8, what: &'static str) -> Result<u32, End> {
    match w.wait_completion(dev, ep, Duration::from_millis(50)) {
        None => Err(End::Hung(what)),
        Some(c) => data(what, c.status).map(|()| c.transferred),
    }
}

fn path(w: &mut World) -> Result<(), End> {
    let start = w.sim.now();
    let sim = w.sim.clone();
    w.bring_up()
        .map_err(|e| End::err("bring_up", e.kind(), &e))?;
    let (mut dev, config) = w
        .devices
        .first()
        .cloned()
        .ok_or_else(|| End::err("bring_up: no device", Kind::Device, &()))?;
    let cfg = config_for(&dev, &config);
    let b = Binding::detect(&cfg, &config).map_err(|e| End::err("detect", e.kind(), &e))?;
    let mut alts = [0u8; 32];
    let ncm = match run_bounded(
        &sim,
        start,
        Ncm::bind(
            &mut w.host,
            &sim,
            &cfg,
            &mut dev,
            &config,
            &b,
            &mut alts,
            &mut w.scratch,
        ),
    ) {
        None => return Err(End::Hung("bind")),
        Some(r) => r.map_err(|e| End::err("bind", e.kind(), &e))?,
    };
    w.host.with(|m, _| {
        m.device_mut(1)
            .unwrap()
            .class_mut::<NcmFunction>()
            .unwrap()
            .loopback = true;
    });
    let mut tx = ncm.tx_aggregator(&cfg).unwrap();
    let mut buf = w.alloc(tx.buffer_len());
    for i in 0..3 {
        assert!(matches!(
            tx.push(&mut buf, &frame(100 + i * 50, i as u8)),
            Push::Queued { .. }
        ));
    }
    let ntb = tx.finish(&mut buf).unwrap();
    data("transmit", ncm.transmit(&mut w.host, &sim, &dev, &ntb, 1))?;
    complete(w, &dev, ncm.bulk_out.address, "tx completion")?;
    let rx = w.alloc(ncm.rx_max as usize);
    let seg = Segment::new(rx.bus_addr(), ncm.rx_max);
    data("submit_rx", ncm.submit_rx(&mut w.host, &sim, &dev, seg, 2))?;
    let n = complete(w, &dev, EP_IN, "rx completion")?;
    let mut parser = ncm.rx_parser(&cfg);
    let got = parser
        .receive(&sim, &rx, n)
        .map(Iterator::count)
        .map_err(|e| End::err("rx parse", Kind::Device, &e))?;
    if got != 3 {
        return Err(End::err("rx frames", Kind::Device, &got));
    }
    let note = w.alloc(64);
    data(
        "submit_status",
        ncm.submit_status(
            &mut w.host,
            &sim,
            &dev,
            Segment::new(note.bus_addr(), 64),
            3,
        ),
    )?;
    // The model's link notifications are waiting from the bind.
    complete(w, &dev, ncm.status.unwrap().address, "notification")?;
    Ok(())
}

#[test]
fn host_removal_at_every_operation_is_gone() {
    let (total, bad) = sweep(|k| {
        let mut w = world();
        w.attach(
            1,
            NcmFunction::device(Speed::High, NcmModelConfig::default()),
        );
        if let Some(k) = k {
            w.host.vanish_after(k);
        }
        let end = path(&mut w).err().unwrap_or(End::Ok);
        (end, w.host.ops())
    });
    eprintln!("{total} host operations in a clean run");
    assert!(total > 30, "the sweep covers the path");
    assert!(
        bad.is_empty(),
        "{} of {total} not Gone: {bad:#?}",
        bad.len()
    );
}
