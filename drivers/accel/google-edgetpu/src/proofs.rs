//! Field, mapping and authorization invariants.
use crate::{client, peer, wire};
use gcip::image::{Region, Telemetry};
use gcip_runtime::Access;

#[kani::proof]
fn external_mailbox_bits() {
    let mask: u8 = kani::any();
    let bits = peer::hardware_mask(mask);
    assert!(bits.is_some() == (mask > 0 && mask <= 7));
    if let Some(value) = bits {
        assert!(value >> 16 == u32::from(mask));
        assert!(value & !0x7_0000 == 0);
        assert!(value.count_ones() == mask.count_ones());
    }
}

#[kani::proof]
fn payload_rounded_to_full_pages() {
    let q = wire::Queue {
        bytes: kani::any(),
        stride: kani::any(),
    };
    if let Some(v) = q.allocation() {
        assert!(v != 0 && v & 4095 == 0);
        assert!(v >= q.bytes && v - q.bytes <= 4095);
    } else {
        assert!(q.bytes == 0 || q.bytes > u32::MAX - 4095);
    }
}

#[kani::proof]
fn elevated_clients_require_both_grants() {
    let id = kani::any();
    let vcid = kani::any();
    let privilege = kani::any();
    let clients = kani::any();
    let contexts = kani::any();
    let elevated = kani::any();
    if client::allowed(id, vcid, privilege, clients, contexts, elevated) {
        assert!(id > 0 && id < 16 && vcid < 16);
        assert!(clients >> id & 1 == 1);
        assert!(contexts >> vcid & 1 == 1);
        if privilege != 0 {
            assert!(elevated >> id & 1 == 1);
        }
    }
}

#[kani::proof]
fn peer_page_permissions_and_aperture() {
    let Ok(command) = Region::new(kani::any(), kani::any()) else {
        return;
    };
    let Ok(response) = Region::new(kani::any(), kani::any()) else {
        return;
    };
    let a = wire::Attachment { command, response };
    let start = kani::any();
    if let Ok([c, r]) = a.grants(start) {
        assert!(c.device() == start && c.device() != 0);
        assert!(c.physical() == command.start() && r.physical() == response.start());
        assert!(c.bytes() == command.bytes() && r.bytes() == response.bytes());
        assert!(r.device() == c.device() + u64::from(c.bytes()));
        assert!(r.device() + u64::from(r.bytes()) <= 1 << 32);
        assert!(c.access() == Access::ReadWrite && r.access() == Access::Read);
    }
}

#[kani::proof]
fn firmware_envelope_and_telemetry_prefix() {
    let Ok(code) = Region::new(kani::any(), kani::any()) else {
        return;
    };
    let data = Region::new(kani::any(), kani::any()).ok();
    let secure = Region::new(kani::any(), kani::any()).ok();
    let instruction = kani::any();
    let t = Telemetry {
        count: kani::any(),
        log: 4096,
        trace: 8192,
    };
    if let Ok(l) = wire::Layout::checked(instruction, code, data, secure, kani::any(), t) {
        let shared = l.shared();
        assert!(l.code().contains(code));
        assert!(l.code().end() == shared.physical());
        assert!(shared.device() >= instruction + u64::from(code.bytes()));
        assert!(l.pool().start() == shared.device() + t.bytes());
        assert!(l.pool().end() == shared.device() + u64::from(shared.bytes()));
        assert!(l.pool().end() <= 1 << 32);
        if let Some(s) = secure {
            assert!(!s.overlaps(l.code()));
            assert!(!shared.overlaps(s));
        }
    }
}

#[kani::proof]
fn ring_instances_never_touch_the_pool() {
    let code = Region::new(0x1_0000_0000, 4096).unwrap();
    let t = Telemetry {
        count: kani::any(),
        log: kani::any(),
        trace: kani::any(),
    };
    let i: usize = kani::any();
    if let Ok(l) = wire::Layout::checked(0x8000_0000, code, None, None, 0, t) {
        if let Ok([log, trace]) = l.rings(i) {
            assert!(i < 2);
            assert!(log.addr.0 >= l.shared().device());
            assert!(log.addr.0 + u64::from(log.len) == trace.addr.0);
            assert!(trace.addr.0 + u64::from(trace.len) <= l.pool().start());
        } else {
            assert!(i >= usize::from(t.count));
        }
    }
}

#[kani::proof]
fn pll_observes_multiplier_only() {
    let word = kani::any();
    let rate = wire::Rate::decode(word);
    assert!(rate == wire::Rate::decode(word & 0x03ff_0000));
    if let Some(r) = rate {
        assert!(r as u32 >= 226_000 && r as u32 <= 1_119_000);
    }
}

#[kani::proof]
fn shutdown_is_stable_in_the_presence_of_other_status_bits() {
    let status: u32 = kani::any();
    assert!(wire::stopped(status) == (status == 0 || status & 0x100 != 0));
    assert!(!wire::stopped(8));
}
