//! `probe::audit::sync` over btusb on the model host (which fences and
//! rings a doorbell for every transfer it is handed, as an HCD does):
//! every command the transport writes into its command buffer is synced
//! for the device before the control transfer, and every event and ACL
//! byte it reassembles from its receive buffer is synced for the CPU.
//! Enumeration, `identify`, open, setup, the whole HCI init, an ACL
//! connection with data echoed back over split and coalesced transfers,
//! and an LE scan.

#![allow(clippy::many_single_char_names)]

mod common;

use bt_hci::wire::data::{ACL_START, AclHeader};
use bt_hci::{BdAddr, Inbound, PacketType};
use bt_hci_model::ModelConfig;
use btusb_model::UsbOptions;
use common::*;
use hw::{DmaBuffer, Segment};
use probe::{Dir, DmaOp, Record, Stamped, audit, decode};

#[test]
fn bring_up_acl_and_scan_are_synced() {
    let mut m = ModelConfig::dual_mode();
    m.acl_echo = true;
    let opts = UsbOptions {
        coalesce: true,
        acl_chunk: 7,
        ..UsbOptions::default()
    };
    let mut w = bring_up(model(m, opts));
    let sim = w.sim();
    let peer = BdAddr::from_msb([0x00, 0x11, 0x22, 0x33, 0x44, 0x55]);
    let h = sim.run(w.hci.create_connection(&sim, peer)).unwrap().handle;
    let mut buf = sim.alloc(4 * 64, 64);
    for i in 0..4usize {
        let payload: Vec<u8> = (0..10 + i as u8).collect();
        let hdr = AclHeader {
            handle: h,
            pb: ACL_START,
            bc: 0,
            dlen: payload.len() as u16,
        };
        buf.write_bytes(i * 64, &hdr.to_bytes());
        buf.write_bytes(i * 64 + 4, &payload);
        // The L2CAP layer maps the packet for the device.
        buf.sync_for_device(i * 64, 4 + payload.len());
        let seg = Segment::new(buf.bus_addr_at(i * 64), 4 + payload.len() as u32);
        w.hci
            .send_data(&sim, PacketType::Acl, h, seg, i as u32)
            .unwrap();
    }
    let mut got = 0;
    for _ in 0..50 {
        sim.advance(ms(1));
        while let Some(p) = w.hci.poll(&sim).unwrap() {
            got += usize::from(matches!(p, Inbound::Acl { .. }));
        }
    }
    assert_eq!(got, 4);
    sim.run(w.hci.set_le_enabled(&sim, true)).unwrap();
    let mut out = [bt_hci::AdvSummary::default(); 4];
    sim.run(w.hci.le_scan(&sim, true, ms(100), &mut out))
        .unwrap();

    let t = sim.records();
    // The trace has what the auditor needs: fences, syncs both ways.
    let c: probe::metrics::Counters = probe::metrics::Counters::of(&t);
    assert!(
        c.fences > 0 && c.syncs_for_device > 0 && c.syncs_for_cpu > 0,
        "{c}"
    );
    assert_eq!(audit::fences(&t, &[]).count(), 0);
    let unsynced: Vec<_> = audit::sync(&t, &[])
        .filter(|u| !republished_elsewhere(&t, u))
        .collect();
    for x in &unsynced {
        let (from, to) = match *x {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read.saturating_sub(6), read),
        };
        eprintln!("{x}\n{}", decode::with(&[]).span(&t, from, to));
    }
    assert_eq!(
        unsynced,
        [],
        "btusb: DMA accesses without cache maintenance"
    );
}

/// `audit::sync`'s read rule restarts at every doorbell, whatever buffer
/// it published: a read of receive slot B synced at its completion is
/// reported once slot A is resubmitted. The model host's doorbell carries
/// the published transfer's start address, so a read finding is kept only
/// if a doorbell between the read and its covering `sync_for_cpu`
/// republished the slot the read is in (the slot's start being the
/// greatest doorbell address at or below the read). That is the DMA API's
/// rule per buffer, which `probe` cannot see.
fn republished_elsewhere(t: &[Stamped], u: &audit::Unsynced) -> bool {
    let audit::Unsynced::Read { read, addr } = *u else {
        return false;
    };
    let doorbell = |r: &Record| match *r {
        Record::Mmio(io) if io.dir == Dir::Write => Some(io.value),
        _ => None,
    };
    let Some(slot) = t
        .iter()
        .filter_map(|s| doorbell(&s.record))
        .filter(|&v| v <= addr & 0xffff_ffff)
        .max()
    else {
        return false;
    };
    let Some(synced) = t[..read].iter().rposition(|s| {
        s.record
            .dma()
            .is_some_and(|d| d.op == DmaOp::SyncForCpu && d.addr() <= addr && addr < d.end())
    }) else {
        return false;
    };
    !t[synced..read]
        .iter()
        .any(|s| doorbell(&s.record) == Some(slot))
}
