//! DMA boundaries, queue layout and reverse routing.
use crate::{Config, Endpoint, Port};
use gcip::{
    image::Target,
    kci::{self, Notice},
};
use hw::{BusAddr, Segment};

#[kani::proof]
#[kani::unwind(3)]
fn queue_separation() {
    let port: Port = kani::any();
    let cfg = Config {
        responses: kani::any(),
        extra: kani::any(),
        ..Config::new(port, kani::any())
    };
    let n: usize = kani::any();
    if let Ok(l) = cfg.layout(n) {
        let tx = l.command();
        assert!(tx.offset() % 64 == 0 && tx.entries() < port.wrap());
        assert!(tx.offset() + tx.bytes() <= l.workspace);
        if let Some(rx) = l.response() {
            assert!(rx.offset() % 64 == 0 && rx.entries() < port.wrap());
            assert!(rx.offset() >= tx.offset() + tx.bytes());
            assert!(rx.offset() + rx.bytes() <= l.workspace);
        }
        assert!(l.workspace <= l.bytes() && l.bytes() <= u32::MAX as usize);
        assert_eq!(l.bytes() % 64, 0);
    }
}
#[kani::proof]
#[kani::unwind(3)]
fn callisto_addressable() {
    let cfg = Config::uci(160);
    let layout = cfg.layout(64).unwrap();
    let addr = BusAddr(kani::any());
    if let Ok(m) = layout.check(addr, kani::any()) {
        assert!(m.end() <= 1 << 32 && m.addr.is_aligned(64));
        assert!(layout.workspace + 64 * 160 <= m.len as usize);
    }
}
#[kani::proof]
#[kani::unwind(3)]
fn rio_addressable() {
    let layout = Config::tpu_kci().layout(1).unwrap();
    if let Ok(m) = layout.check(BusAddr(kani::any()), kani::any()) {
        assert!(m.end() <= 1 << 36);
        assert!(m.addr.0 > 0 && layout.workspace + 4096 <= m.len as usize);
    }
}
#[kani::proof]
fn peer_entries() {
    let b = Segment::new(BusAddr(kani::any()), kani::any());
    if let Ok(p) = Endpoint::new(b, 64) {
        assert!(p.entries() > 0 && p.entries() < 1024);
        assert!(p.entries() * 64 <= b.len && b.end() <= 1 << 36);
    }
}
#[kani::proof]
fn reverse_routing() {
    let port: Port = kani::any();
    let r = kci::Response {
        sequence: kani::any(),
        code: kani::any(),
        argument: 0,
        value: 0,
    };
    if port.acknowledges(r) {
        assert!(r.reverse() && port.control());
        if port.target() == Target::Tpu {
            assert_eq!(r.notice(), Some(Notice::QosAndScenario));
        }
        assert!(!matches!(r.notice(), Some(Notice::Crash | Notice::Lockup)));
    }
}
#[kani::proof]
#[kani::unwind(3)]
fn cursor_offsets() {
    let cfg = Config::new(Port::Vii, kani::any());
    if let Ok(layout) = cfg.layout(1) {
        let q = layout.command();
        let cursor: u32 = kani::any();
        if q.ring.index(cursor).is_ok() {
            let pos = q.slot(cursor);
            assert!(pos >= q.offset() && pos + q.stride() <= q.offset() + q.bytes());
        }
    }
}
