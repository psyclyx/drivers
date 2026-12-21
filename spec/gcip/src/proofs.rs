//! Firmware field and bounds proofs.
use crate::{
    image::{self, Generation, Region},
    kci::{self, Dma},
    ring::Ring,
    telemetry, uci, vii,
};
use hw::{BusAddr, ByteSource, Segment};

#[kani::proof]
fn header_bounds() {
    let g: Generation = kani::any();
    assert!(g.config() >= g.magic() + 16);
    assert!(g.config() + image::CONFIG <= g.header());
}

#[kani::proof]
fn size_word_granularity() {
    let raw: u32 = kani::any();
    if let Ok(bytes) = image::mapping_size(raw, kani::any()) {
        assert!(bytes != 0 && bytes % image::PAGE == 0);
        if raw & 2048 != 0 {
            assert_eq!(bytes, (raw & 2047) * image::PAGE);
        }
    }
}

#[kani::proof]
fn subregion_containment() {
    if let Ok(region) = Region::new(kani::any(), kani::any()) {
        if let Ok(slice) = region.sub(kani::any(), kani::any()) {
            assert!(region.contains(slice) && region.overlaps(slice));
            assert!(slice.end() <= image::LIMIT);
        }
    }
}

fn queue() -> Ring {
    let wrap = if kani::any() { Ring::DSP } else { Ring::TPU };
    let capacity: u32 = kani::any();
    kani::assume(capacity > 0 && capacity < wrap);
    Ring::new(capacity, wrap).unwrap()
}

#[kani::proof]
fn ring_advance_and_count() {
    let ring = queue();
    let head: u32 = kani::any();
    let n: u32 = kani::any();
    if let Ok(tail) = ring.advance(head, n) {
        assert_eq!(ring.count(head, tail), Ok(n));
        assert_eq!(ring.free(head, tail), Ok(ring.entries() - n));
        assert!(ring.index(tail).unwrap() < ring.entries());
    }
}
#[kani::proof]
fn ring_decode_progress() {
    let ring = queue();
    let head: u32 = kani::any();
    let tail: u32 = kani::any();
    if let Ok(n) = ring.count(head, tail) {
        assert_eq!(ring.advance(head, n), Ok(tail));
        assert_eq!(n == ring.entries(), head ^ tail == ring.wrap());
    }
}

#[kani::proof]
fn dma_envelope() {
    let p = Segment::new(BusAddr(kani::any()), kani::any());
    if let Ok(d) = Dma::memory(p, kani::any()) {
        assert!(p.end() > p.addr.0);
        assert_eq!(Dma::parse(&d.bytes()), d);
    }
}

#[kani::proof]
fn reverse_sequence_direction() {
    let seq: u64 = kani::any();
    let ack = kci::Command {
        opcode: kci::Opcode::ReverseAck,
        dma: Dma::EMPTY,
    }
    .encode(seq);
    let host = kci::Command {
        opcode: kci::Opcode::Shutdown,
        dma: Dma::EMPTY,
    }
    .encode(seq);
    assert_eq!(ack.is_ok(), seq >= kci::REVERSE);
    assert_eq!(host.is_ok(), seq > 0 && seq < kci::REVERSE);
}

#[kani::proof]
fn uci_object_extent() {
    let seg = Segment::new(BusAddr(kani::any()), kani::any());
    let cmd = uci::Command::wakelock(uci::Power::default());
    if let Ok(packet) = cmd.encode(1, 3, Some(seg)) {
        assert!(seg.end() <= 1 << 32 && seg.len >= 80 && seg.len % 16 == 0);
        assert_eq!(u64::from(packet.u32_at(4)), seg.addr.0);
        assert_eq!(u32::from(packet.u16_at(14)), seg.len);
    }
}

#[kani::proof]
fn vii_identity() {
    let client: u32 = kani::any();
    let seq: u64 = kani::any();
    let cmd = vii::Command {
        priority: kani::any(),
        ..vii::Command::default()
    };
    if let Ok(packet) = cmd.encode(seq, client) {
        assert!(packet[10] < 12);
        assert_eq!(packet.u64_at(0), seq);
        assert_eq!(packet.u32_at(40), client);
    }
}

#[kani::proof]
fn telemetry_capacity() {
    let size: u32 = kani::any();
    if let Ok(header) = telemetry::header(size) {
        assert!(size.is_power_of_two() && size >= 256);
        assert_eq!(header.u32_at(4), size);
    }
}
