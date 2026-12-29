//! Kani harnesses for the pure functions: queue index arithmetic and the
//! posting rule, the SG list shape, Linux's queue and I/O sizing, the
//! memory layouts, the configuration table walk, the request-state
//! round trip, the outcome decisions, the heartbeat rule and the CISS
//! addressing.

use crate::ctrl::{Beat, heartbeat_alive, reset_bound};
use crate::io::{Geometry, QueueState, restore_tags};
use crate::queue::{GroupLayout, advance, align_up};
use crate::wire::admin::{DeviceCapability, IoResources, QueueResources};
use crate::wire::bmic::{Device, DeviceKind, LunAddr, LunEntry};
use crate::wire::config_table::{ConfigTable, FeatureSection};
use crate::wire::error_info::{AioErrorInfo, aio_outcome};
use crate::wire::iu::{SgList, adjust_timeout, event_index, route_events};
use crate::wire::{elements_for, elements_free};

/// `pqi_num_elements_free()` counts the slots strictly between the
/// producer and the consumer (going forward from the producer), minus
/// the one kept empty, and never exceeds `n - 1`.
#[kani::proof]
fn free_elements_are_the_gap() {
    let n: u32 = kani::any();
    kani::assume(n >= 2 && n <= 1 << 16);
    let pi: u32 = kani::any();
    let ci: u32 = kani::any();
    kani::assume(pi < n && ci < n);
    let f = elements_free(pi, ci, n);
    assert!(f < n);
    let used = if pi >= ci { pi - ci } else { n - ci + pi };
    assert_eq!(f + used + 1, n);
}

/// The producer stays in range and moves by exactly `k` (mod `n`).
#[kani::proof]
fn advance_in_range() {
    let n: u32 = kani::any();
    kani::assume(n >= 2 && n <= 1 << 16);
    let pi: u32 = kani::any();
    let k: u32 = kani::any();
    kani::assume(pi < n && k <= n);
    let p = advance(pi, k, n);
    assert!(p < n);
    assert_eq!((u64::from(pi) + u64::from(k)) % u64::from(n), u64::from(p));
}

/// `Inbound::post`'s rule: an IU of `need <= elements_free` elements
/// written at `pi, pi+1, ..` never lands on an element the firmware has
/// not consumed (those from `ci` up to the producer), and the new
/// producer never catches up with the consumer.
#[kani::proof]
fn posting_never_overwrites_unconsumed_elements() {
    let n: u32 = kani::any();
    kani::assume(n >= 2 && n <= 64);
    let pi: u32 = kani::any();
    let ci: u32 = kani::any();
    kani::assume(pi < n && ci < n);
    let need: u32 = kani::any();
    kani::assume(need >= 1 && need <= elements_free(pi, ci, n));
    let k: u32 = kani::any();
    kani::assume(k < need);
    let slot = advance(pi, k, n);
    // `slot` is occupied iff it lies in [ci, pi) going forward.
    let occupied = if ci <= pi {
        slot >= ci && slot < pi
    } else {
        slot >= ci || slot < pi
    };
    assert!(!occupied);
    let after = advance(pi, need, n);
    assert!(after != ci);
}

/// `pqi_build_sg_list()`'s shape: the IU never holds more than its limit,
/// every data descriptor is in the IU or the chain, and it chains exactly
/// when the count reaches the limit.
#[kani::proof]
fn sg_list_shape() {
    let count: u32 = kani::any();
    let max: u32 = kani::any();
    kani::assume(count <= 1 << 20 && max <= 1 << 12);
    let l = SgList::new(count, max);
    assert!(l.in_iu() <= l.max_in_iu);
    assert!(l.max_in_iu >= 2);
    assert_eq!(l.data_in_iu() + l.in_chain(), count);
    assert_eq!(l.chained(), count >= l.max_in_iu);
    if l.chained() {
        assert_eq!(l.in_iu(), l.data_in_iu() + 1);
        assert!(l.in_chain() >= 1);
    } else {
        assert_eq!(l.in_chain(), 0);
    }
    // The IU's length fits `iu_length` (u16) whenever the limit does.
    if max <= 4092 {
        assert!(64 + l.in_iu() as usize * 16 - 4 <= u16::MAX as usize);
    }
}

/// `pqi_calculate_queue_resources()` stays within the firmware's caps,
/// keeps one element of each IQ free for a maximal IU, and never
/// overflows, for any capability.
#[kani::proof]
fn queue_resources_within_caps() {
    let c = DeviceCapability {
        max_inbound_queues: kani::any(),
        max_elements_per_iq: kani::any(),
        max_iq_element_length: 128,
        max_outbound_queues: kani::any(),
        max_elements_per_oq: kani::any(),
        max_oq_element_length: 16,
        max_inbound_iu_length: kani::any(),
        inbound_spanning: true,
        outbound_spanning: false,
    };
    let q = QueueResources::of(&c);
    assert!(q.iq_elements <= c.max_elements_per_iq);
    assert!(q.oq_elements <= c.max_elements_per_oq);
    assert_eq!(q.max_inbound_iu_length % 128, 0);
    assert!(q.max_inbound_iu_length <= u32::from(c.max_inbound_iu_length));
    assert!(q.max_data_groups <= 64);
    assert!(q.max_data_groups * 2 + 1 <= u32::from(c.max_inbound_queues).max(1));
    if u32::from(c.max_elements_per_iq) > q.max_inbound_iu_length / 128 {
        assert_eq!(u32::from(q.iq_elements), q.max_inbound_iu_length / 128 + 1);
    }
    // A maximal IU always fits an empty IQ of Linux's size.
    if c.max_inbound_iu_length >= 128
        && u32::from(c.max_elements_per_iq) > q.max_inbound_iu_length / 128
    {
        let need = elements_for(q.max_inbound_iu_length as usize);
        assert!(need <= elements_free(0, 0, u32::from(q.iq_elements)));
    }
}

/// `pqi_calculate_io_resources()`: never overflows, the transfer the SG
/// table describes covers `max_sectors`, and the cap holds.
#[kani::proof]
fn io_resources_bounds() {
    let sg: u32 = kani::any();
    let xfer: u32 = kani::any();
    let out: u32 = kani::any();
    let r = IoResources::of(sg, xfer, out, 1 << 20);
    assert!(r.sg_tablesize <= sg);
    assert!(r.sg_tablesize <= (1 << 20) / 4096 + 1);
    assert!(u64::from(r.max_sectors) * 512 <= 1 << 20);
    assert!(r.can_queue <= out);
}

/// A group's queues and index words are aligned, disjoint and in order for
/// any shape the driver accepts, and the chain buffers come after them.
#[kani::proof]
fn group_layout_disjoint() {
    let l = GroupLayout {
        iq_elements: kani::any(),
        oq_elements: kani::any(),
        slots: 0,
        chain_sgs: 0,
    };
    kani::assume(l.iq_elements >= 2 && l.iq_elements <= 65535);
    kani::assume(l.oq_elements >= 2 && l.oq_elements <= 65535);
    let iq = l.iq_elements as usize * 128;
    assert!(l.raid_iq() + iq <= l.aio_iq());
    assert!(l.aio_iq() + iq <= l.oq());
    assert!(l.oq() + l.oq_elements as usize * 16 <= l.raid_ci());
    assert!(l.raid_ci() + 4 <= l.aio_ci() && l.aio_ci() + 4 <= l.oq_pi());
    assert!(l.oq_pi() + 4 <= l.chain(0));
    assert_eq!(l.aio_iq() % 64, 0);
    assert_eq!(l.oq() % 64, 0);
    assert_eq!(l.raid_ci() % 64, 0);
}

/// Every slot's chain buffer ends where the next one starts, so for any
/// number of slots none overlap.
#[kani::proof]
#[kani::solver(kissat)]
fn chain_buffers_are_end_to_end() {
    let l = GroupLayout {
        iq_elements: 2,
        oq_elements: 2,
        slots: 0,
        chain_sgs: kani::any(),
    };
    let slot: u32 = kani::any();
    kani::assume(slot < 64 && l.chain_sgs <= 4096);
    assert_eq!(l.chain_bytes(), l.chain_sgs as usize * 16);
    assert_eq!(l.chain(slot) + l.chain_bytes(), l.chain(slot + 1));
}

/// The records start where the last chain buffer ends and lie end to end
/// up to the end of the memory.
#[kani::proof]
fn records_are_end_to_end() {
    let l = GroupLayout {
        iq_elements: 2,
        oq_elements: 2,
        slots: kani::any(),
        chain_sgs: kani::any(),
    };
    let slot: u32 = kani::any();
    kani::assume(slot < l.slots && l.slots <= 64 && l.chain_sgs <= 4096);
    assert_eq!(l.chain(l.slots), l.record(0));
    assert_eq!(l.record(slot) + 16, l.record(slot + 1));
    assert_eq!(l.record(l.slots), l.bytes());
}

/// `align_up` rounds to the next multiple and never by a whole step.
#[kani::proof]
fn align_up_rounds() {
    let x: usize = kani::any();
    let s: u32 = kani::any();
    kani::assume(s < 12);
    let a = 1usize << s;
    kani::assume(x <= 1 << 40);
    let r = align_up(x, a);
    assert!(r >= x && r - x < a && r % a == 0);
}

/// One section of the configuration table walk, at any offset in an
/// adversarial 32-byte table and after any sections before it: it counts,
/// up to the section limit, and only offsets inside the table are reported.
/// The walk is nothing but such steps, from the default, which is such a
/// state too, and each counts one more. So it ends, and this holds after it.
#[kani::proof]
fn config_table_walk_is_bounded() {
    let t: [u8; 32] = kani::any();
    let good = |c: &ConfigTable| {
        c.sections <= crate::wire::config_table::MAX_SECTIONS
            && c.heartbeat.is_none_or(|h| h as usize + 4 <= t.len())
            && c.soft_reset.is_none_or(|s| s as usize + 1 <= t.len())
            && c.features.is_none_or(|f| f.at as usize + 6 <= t.len())
    };
    assert!(good(&ConfigTable::default()));
    let mut c = ConfigTable {
        heartbeat: kani::any(),
        soft_reset: kani::any(),
        features: kani::any::<bool>().then(|| FeatureSection {
            at: kani::any(),
            num_elements: kani::any(),
        }),
        sections: kani::any(),
    };
    // No sum of an offset overflows.
    kani::assume(c.heartbeat.is_none_or(|h| h < 32) && c.soft_reset.is_none_or(|s| s < 32));
    kani::assume(c.features.is_none_or(|f| f.at < 32) && good(&c));
    let before = c.sections;
    let off: u32 = kani::any();
    let next = c.visit(&t, off.into());
    assert!(good(&c));
    assert_eq!(c.sections, before + u32::from(next.is_some()));
    assert!(next.is_none_or(|n| n <= u32::MAX.into()));
}

/// A queue state taken from a queue fits it, and restoring its tags
/// gives back exactly the outstanding slots.
#[kani::proof]
#[kani::unwind(65)]
fn queue_state_round_trips() {
    let slots: u32 = kani::any();
    kani::assume(slots >= 1 && slots <= 64);
    let outstanding: u64 = kani::any();
    let usable = if slots == 64 {
        u64::MAX
    } else {
        (1u64 << slots) - 1
    };
    kani::assume(outstanding & !usable == 0);
    let geo = Geometry {
        iq_elements: kani::any(),
        oq_elements: kani::any(),
        max_sg_per_iu: 4,
        multi_lun: false,
    };
    let s = QueueState {
        raid_pi: kani::any(),
        aio_pi: kani::any(),
        oq_ci: kani::any(),
        outstanding,
        created: None,
        fault: None,
        progress: 0,
    };
    kani::assume(
        s.raid_pi < geo.iq_elements && s.aio_pi < geo.iq_elements && s.oq_ci < geo.oq_elements,
    );
    assert!(s.fits(&geo, slots));
    assert_eq!(restore_tags(slots, outstanding).reserved(), outstanding);
    let bad = QueueState {
        outstanding: outstanding | (1u64 << 63),
        ..s
    };
    if slots < 64 {
        assert!(!bad.fits(&geo, slots));
    }
}

/// `pqi_process_aio_io_error()`: the residual never exceeds the command,
/// the path is retried only when the firmware says it is disabled, and a
/// RAID bypass never takes the volume offline.
#[kani::proof]
fn aio_outcome_rules() {
    let info = AioErrorInfo {
        status: kani::any(),
        service_response: kani::any(),
        data_present: kani::any(),
        residual_count: kani::any(),
        data_length: kani::any(),
    };
    let len: u32 = kani::any();
    let bypass: bool = kani::any();
    let o = aio_outcome(&info, len, bypass);
    assert!(o.residual <= len);
    assert!(o.sense_len <= 256);
    assert_eq!(
        o.aio_disabled,
        info.service_response == 1 && info.status == 0xe
    );
    if bypass {
        assert!(!o.device_offline);
    }
}

/// The heartbeat is dead only when neither number moved; the reset bound
/// is the register's 100 ms units.
#[kani::proof]
fn heartbeat_and_reset_bound() {
    let a = Beat {
        activity: kani::any(),
        counter: kani::any(),
    };
    let b = Beat {
        activity: kani::any(),
        counter: kani::any(),
    };
    assert_eq!(!heartbeat_alive(a, b), a == b);
    let units: u16 = kani::any();
    let bd = reset_bound(units, hw::time::ms(100));
    assert_eq!(bd.limit.as_millis(), u128::from(units) * 100);
    let s: u32 = kani::any();
    let t = adjust_timeout(s);
    assert!(t <= s && (s < 8 || t == s - 3));
}

/// `pqi_assign_bus_target_lun()` over any address: the bus is one of
/// Linux's four, LUNs and targets fit their fields, and masked physical
/// devices and foreign controllers are never exposed.
#[kani::proof]
fn bus_target_lun_assignment() {
    let addr = LunAddr(kani::any());
    let physical: bool = kani::any();
    let device_type: u8 = kani::any();
    let kind = if physical {
        DeviceKind::Physical {
            wwid: [0; 16],
            device_type,
            device_flags: kani::any(),
            lun_count: 0,
            aio_handle: kani::any(),
        }
    } else {
        DeviceKind::Logical { volume_id: [0; 16] }
    };
    match Device::from_entry(LunEntry { addr, kind }) {
        None => {
            assert!(physical && (addr.is_masked() || (device_type == 7 && !addr.is_controller())))
        }
        Some(d) => {
            assert!(d.bus <= 3);
            assert!(d.lun <= 0x3fff && d.target <= 0x3fff);
            if d.is_controller() {
                assert_eq!(d.bus, 2);
            }
            if let Some(h) = d.aio_handle() {
                assert!(physical && h != 0);
            }
        }
    }
}

/// `pqi_configure_events()`'s routing over a small configuration: every
/// descriptor goes to the event queue iff Linux handles its type.
#[kani::proof]
#[kani::unwind(9)]
fn events_are_routed() {
    let mut b: [u8; 4 + 4 * 4] = kani::any();
    let n = b[2];
    let r = route_events(&mut b, 1, true);
    let shown = usize::from(n).min(4);
    let mut want = 0;
    let mut i = 0;
    while i < shown {
        let supported = event_index(b[4 + i * 4]).is_some();
        let oq = u16::from_le_bytes([b[6 + i * 4], b[7 + i * 4]]);
        assert_eq!(oq, u16::from(supported));
        want += u32::from(supported);
        i += 1;
    }
    assert_eq!(r, want);
}
