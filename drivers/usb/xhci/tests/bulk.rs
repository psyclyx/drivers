//! Bulk loopback across TRB, segment and link boundaries, cycle wraps of
//! both rings, Event Data TRBs, and random sizes.

// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
mod common;

use core::time::Duration;

use common::{Harness, pattern};
use hw::DmaBuffer;
use proptest::prelude::*;
use xhci::quirks::Quirks;
use xhci::xfer::Completion;
use xhci_model::{DeviceSpeed, ModelConfig};

fn setup(
    segments: usize,
    per_segment: u32,
    speed: DeviceSpeed,
    port: u8,
) -> (Harness, common::Enumerated) {
    let mut h = Harness::new(ModelConfig::default(), Quirks::NONE, segments, per_segment);
    let sim = h.sim.clone();
    sim.run(h.bring_up()).unwrap();
    h.attach(port, speed);
    sim.run(h.wait_port_event(port)).unwrap();
    let dev = sim.run(h.enumerate_checked(port)).unwrap();
    (h, dev)
}

#[test]
fn loopback_sizes_through_small_rings() {
    // 4-TRB segments (3 payload) x 3 segments: every TD of more than three
    // TRBs crosses a link; repeated TDs wrap the ring and toggle the cycle.
    let (mut h, dev) = setup(3, 4, DeviceSpeed::High, 1);
    let sim = h.sim.clone();
    for (i, len) in [
        0usize, 1, 511, 512, 513, 1024, 4096, 65536, 65537, 70000, 200_000,
    ]
    .into_iter()
    .enumerate()
    {
        sim.run(h.loopback(&dev, &pattern(len, i as u32), false))
            .unwrap();
    }
    // Rings wrapped: the cycle state is no longer the initial 1 on at least one.
    let ring = &h.slots[&dev.slot].eps[&dev.bulk_out];
    assert!(ring.ring().index().enqueue() != 0 || !ring.ring().cycle());
}

#[test]
fn loopback_with_event_data_trbs() {
    let (mut h, dev) = setup(2, 8, DeviceSpeed::Super, 3);
    let sim = h.sim.clone();
    for (i, len) in [1usize, 1024, 3000, 65536 * 2 + 17].into_iter().enumerate() {
        sim.run(h.loopback(&dev, &pattern(len, 100 + i as u32), true))
            .unwrap();
    }
}

#[test]
fn unaligned_buffers_cross_64k_boundaries() {
    let (mut h, dev) = setup(2, 6, DeviceSpeed::High, 1);
    let sim = h.sim.clone();
    // Payload offsets that put a short first chunk right before a link.
    for off in [0x0u64, 0x100, 0xff00, 0xfe00, 0x1_fffc] {
        let data = pattern(0x2_0000, off as u32);
        let mut out = h.sim.alloc(0x4_0000, 0x1_0000);
        out.write_bytes(off as usize, &data);
        let inb = h.sim.alloc(0x4_0000, 0x1_0000);
        let t_out = h
            .queue_bulk(
                dev.slot,
                dev.bulk_out,
                out.bus_addr().offset(off),
                data.len() as u32,
                false,
                false,
            )
            .unwrap();
        let t_in = h
            .queue_bulk(
                dev.slot,
                dev.bulk_in,
                inb.bus_addr().offset(off),
                data.len() as u32,
                true,
                false,
            )
            .unwrap();
        assert!(matches!(
            sim.run(h.wait_transfer(dev.slot, dev.bulk_out, t_out, Duration::from_secs(1)))
                .unwrap(),
            Completion::Done(_)
        ));
        assert!(matches!(
            sim.run(h.wait_transfer(dev.slot, dev.bulk_in, t_in, Duration::from_secs(1)))
                .unwrap(),
            Completion::Done(_)
        ));
        let mut got = vec![0u8; data.len()];
        inb.read_bytes(off as usize, &mut got);
        assert!(got == data, "offset {off:#x}");
    }
}

#[test]
fn short_packet_reports_actual_length() {
    let (mut h, dev) = setup(1, 16, DeviceSpeed::High, 1);
    let sim = h.sim.clone();
    // Write 1000 bytes out, ask for 4096 in: a short packet after 1000.
    let data = pattern(1000, 9);
    let mut out = h.sim.alloc(4096, 4096);
    out.write_bytes(0, &data);
    let inb = h.sim.alloc(8192, 4096);
    let t_out = h
        .queue_bulk(dev.slot, dev.bulk_out, out.bus_addr(), 1000, false, false)
        .unwrap();
    sim.run(h.wait_transfer(dev.slot, dev.bulk_out, t_out, Duration::from_secs(1)))
        .unwrap();
    let t_in = h
        .queue_bulk(dev.slot, dev.bulk_in, inb.bus_addr(), 4096, true, false)
        .unwrap();
    let c = sim
        .run(h.wait_transfer(dev.slot, dev.bulk_in, t_in, Duration::from_secs(1)))
        .unwrap();
    let Completion::Done(d) = c else {
        panic!("{c:?}")
    };
    assert_eq!(d.transferred, 1000);
    assert_eq!(d.code, xhci::CompletionCode::ShortPacket);
    let mut got = vec![0u8; 1000];
    inb.read_bytes(0, &mut got);
    assert_eq!(got, data);
    // A multi-TRB IN (70000 bytes asked) short on the first TRB: the
    // model emits a Short Packet then the spurious Success for the IOC TRB,
    // which the ring must ignore.
    let data = pattern(100, 10);
    out.write_bytes(0, &data);
    let t_out = h
        .queue_bulk(dev.slot, dev.bulk_out, out.bus_addr(), 100, false, false)
        .unwrap();
    sim.run(h.wait_transfer(dev.slot, dev.bulk_out, t_out, Duration::from_secs(1)))
        .unwrap();
    let big = h.sim.alloc(70000, 4096);
    let t_in = h
        .queue_bulk(dev.slot, dev.bulk_in, big.bus_addr(), 70000, true, false)
        .unwrap();
    let c = sim
        .run(h.wait_transfer(dev.slot, dev.bulk_in, t_in, Duration::from_secs(1)))
        .unwrap();
    let Completion::Done(d) = c else {
        panic!("{c:?}")
    };
    assert_eq!(d.transferred, 100);
    // The following transfer still works (the spurious event was consumed).
    sim.run(h.loopback(&dev, &pattern(5000, 11), false))
        .unwrap();
    assert_eq!(h.slots[&dev.slot].eps[&dev.bulk_in].in_flight(), 0);
}

#[test]
fn many_small_transfers_wrap_event_ring_many_times() {
    let (mut h, dev) = setup(1, 32, DeviceSpeed::High, 1);
    let sim = h.sim.clone();
    for i in 0..200u32 {
        sim.run(h.loopback(&dev, &pattern(8 + (i as usize % 64), i), false))
            .unwrap();
    }
    assert!(h.mailbox.irqs > 100);
}

#[test]
#[allow(clippy::many_single_char_names)]
fn pipelined_transfers_complete_in_order() {
    let (mut h, dev) = setup(2, 16, DeviceSpeed::Super, 3);
    let sim = h.sim.clone();
    let n = 6;
    let mut bufs = Vec::new();
    let mut tokens = Vec::new();
    for i in 0..n {
        let data = pattern(1500 + i * 100, 50 + i as u32);
        let mut out = h.sim.alloc(4096, 4096);
        out.write_bytes(0, &data);
        tokens.push((
            h.queue_bulk(
                dev.slot,
                dev.bulk_out,
                out.bus_addr(),
                data.len() as u32,
                false,
                false,
            )
            .unwrap(),
            data.len(),
        ));
        bufs.push(out);
    }
    for (t, len) in &tokens {
        let c = sim
            .run(h.wait_transfer(dev.slot, dev.bulk_out, *t, Duration::from_secs(1)))
            .unwrap();
        let Completion::Done(d) = c else { panic!() };
        assert_eq!(d.transferred as usize, *len);
    }
    // Read everything back in one TD.
    let total: usize = tokens.iter().map(|t| t.1).sum();
    let inb = h.sim.alloc(total + 4096, 4096);
    let t = h
        .queue_bulk(
            dev.slot,
            dev.bulk_in,
            inb.bus_addr(),
            total as u32,
            true,
            false,
        )
        .unwrap();
    let c = sim
        .run(h.wait_transfer(dev.slot, dev.bulk_in, t, Duration::from_secs(1)))
        .unwrap();
    let Completion::Done(d) = c else { panic!() };
    assert_eq!(d.transferred as usize, total);
    let mut got = vec![0u8; total];
    inb.read_bytes(0, &mut got);
    let mut want = Vec::new();
    for i in 0..n {
        want.extend(pattern(1500 + i * 100, 50 + i as u32));
    }
    assert!(got == want);
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 24, .. ProptestConfig::default() })]

    /// Random payload sizes and buffer offsets survive the loopback through
    /// rings small enough that most TDs cross links (and large enough that
    /// a 150 KB TD with its alignment splits and Event Data TRB fits: the
    /// ring reports `RingFull` otherwise, which a caller resolves by
    /// splitting the transfer).
    #[test]
    fn random_sizes_and_offsets(len in 0usize..150_000, off in 0u64..0x2_0000, seed: u32, segs in 2usize..4, per in 8u32..17) {
        let (mut h, dev) = setup(segs, per, DeviceSpeed::High, 1);
        let sim = h.sim.clone();
        let data = pattern(len, seed);
        let mut out = h.sim.alloc(len + 0x2_0000 + 16, 0x1_0000);
        out.write_bytes(off as usize, &data);
        let inb = h.sim.alloc(len + 0x2_0000 + 16, 0x1_0000);
        let t_out = h.queue_bulk(dev.slot, dev.bulk_out, out.bus_addr().offset(off), len as u32, false, seed % 2 == 0).unwrap();
        let t_in = h.queue_bulk(dev.slot, dev.bulk_in, inb.bus_addr().offset(off), len as u32, true, seed % 3 == 0).unwrap();
        let c = sim.run(h.wait_transfer(dev.slot, dev.bulk_out, t_out, Duration::from_secs(2))).unwrap();
        prop_assert!(matches!(c, Completion::Done(d) if d.transferred as usize == len), "{c:?}");
        let c = sim.run(h.wait_transfer(dev.slot, dev.bulk_in, t_in, Duration::from_secs(2))).unwrap();
        prop_assert!(matches!(c, Completion::Done(d) if d.transferred as usize == len), "{c:?}");
        let mut got = vec![0u8; len];
        inb.read_bytes(off as usize, &mut got);
        prop_assert!(got == data);
    }
}
