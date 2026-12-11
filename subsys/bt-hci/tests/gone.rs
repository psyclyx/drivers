//! The controller leaving the bus at every transport call
//! (`ModelTransport::vanish_after(k)`, the transport's
//! `probe::fault::GoneAfter`) over bring-up (`hci_dev_open_sync` with
//! every init stage), inquiry, LE enable and scan, an ACL connection, a
//! data packet and its Number Of Completed Packets, disconnection and
//! close. Each run must end in an error whose kind is Gone: never a panic,
//! a hang (bounded in virtual time) or `Ok`.

#![allow(clippy::std_instead_of_core)]

mod common;

use std::future::Future;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::pin::pin;
use std::task::{Context, Poll};

use bt_hci::wire::data::{ACL_START, AclHeader};
use bt_hci::wire::event::InquiryResponse;
use bt_hci::{AdvSummary, BdAddr, Config, Error, PacketType, TxError, XportError};
use bt_hci_model::ModelConfig;
use common::*;
use hw::error::Kind;
use hw::{DmaBuffer, Segment};

#[derive(Debug, Clone, PartialEq, Eq)]
enum End {
    Ok,
    Err(&'static str, Kind, String),
    Hung(&'static str),
}

/// Drive `fut`; `None` once 600 s of virtual time have passed since `start`.
fn bounded<F: Future>(sim: &BSim, start: hw::Instant, fut: F) -> Option<F::Output> {
    let mut fut = pin!(fut);
    sim.run(std::future::poll_fn(|cx: &mut Context<'_>| {
        if sim.now().since(start) > core::time::Duration::from_secs(600) {
            return Poll::Ready(None);
        }
        fut.as_mut().poll(cx).map(Some)
    }))
}

macro_rules! step {
    ($what:literal, $sim:expr, $start:expr, $fut:expr) => {
        match bounded($sim, $start, $fut) {
            None => return End::Hung($what),
            Some(Err::<_, Error>(e)) => return End::Err($what, e.kind(), format!("{e:?}")),
            Some(Ok(v)) => v,
        }
    };
}

fn path(sim: &BSim, hci: &mut Hci) -> End {
    let start = sim.now();
    step!("up", sim, start, hci.up(sim));
    let mut found = [InquiryResponse::default(); 4];
    step!("inquiry", sim, start, hci.inquiry(sim, 1, 0, &mut found));
    step!("le enable", sim, start, hci.set_le_enabled(sim, true));
    let mut adv = [AdvSummary::default(); 4];
    step!(
        "le scan",
        sim,
        start,
        hci.le_scan(sim, true, ms(100), &mut adv)
    );
    let peer = BdAddr::from_msb([0x00, 0x11, 0x22, 0x33, 0x44, 0x55]);
    let c = step!("connect", sim, start, hci.create_connection(sim, peer));
    let mut buf = sim.alloc(64, 8);
    let hdr = AclHeader {
        handle: c.handle,
        pb: ACL_START,
        bc: 0,
        dlen: 4,
    };
    buf.write_bytes(0, &hdr.to_bytes());
    buf.write_bytes(4, &[1, 2, 3, 4]);
    buf.sync_for_device(0, 8);
    match hci.send_data(
        sim,
        PacketType::Acl,
        c.handle,
        Segment::new(buf.bus_addr(), 8),
        1,
    ) {
        Ok(()) => {}
        Err(TxError::Transport(XportError::Gone)) => {
            return End::Err("send", Kind::Gone, "transport gone".into());
        }
        Err(e) => return End::Err("send", Kind::Device, format!("{e:?}")),
    }
    // Pump until the credit comes back.
    let before = hci.flow().acl.cnt;
    while hci.flow().acl.cnt == before {
        if sim.now().since(start) > core::time::Duration::from_secs(600) {
            return End::Hung("nocp");
        }
        match hci.poll(sim) {
            Err(e) => return End::Err("poll", e.kind(), format!("{e:?}")),
            Ok(Some(_)) => {}
            Ok(None) => sim.advance(ms(1)),
        }
    }
    step!("disconnect", sim, start, hci.disconnect_user(sim, c.handle));
    step!("close", sim, start, hci.close(sim));
    End::Ok
}

fn one(k: Option<u64>) -> (End, u64) {
    let (sim, mut hci) = world_with(
        ModelConfig::dual_mode(),
        Config {
            timeouts: fast(),
            ..Config::LINUX
        },
    );
    if let Some(k) = k {
        hci.transport().vanish_after(k);
    }
    let end = path(&sim, &mut hci);
    (end, hci.transport().ops())
}

#[test]
fn controller_removal_at_every_transport_call_is_gone() {
    let (clean, total) = one(None);
    assert_eq!(clean, End::Ok, "the path works with the controller present");
    // Every call of bring-up; after it the calls are mostly `recv` polls
    // during the inquiry and scan, so 500 points spread over the rest, and
    // every call of the last 200 (data, disconnection, close).
    let up = {
        let (sim, mut hci) = world_with(ModelConfig::dual_mode(), Config::LINUX);
        sim.run(hci.up(&sim)).unwrap();
        hci.transport().ops()
    };
    eprintln!("{total} transport calls in a clean run, {up} in bring-up");
    let stride = ((total - up) / 500).max(1);
    let points = (0..up)
        .chain((up..total).step_by(usize::try_from(stride).unwrap()))
        .chain(total.saturating_sub(200).max(up)..total);
    let mut bad = Vec::new();
    for k in points {
        match catch_unwind(AssertUnwindSafe(|| one(Some(k)).0)) {
            Ok(End::Err(_, Kind::Gone, _)) => {}
            Ok(other) => bad.push(format!("k={k}: {other:?}")),
            Err(p) => bad.push(format!(
                "k={k}: panic: {}",
                p.downcast_ref::<String>().map_or("?", String::as_str)
            )),
        }
    }
    assert!(
        bad.is_empty(),
        "{} of {total} not Gone: {bad:#?}",
        bad.len()
    );
}
