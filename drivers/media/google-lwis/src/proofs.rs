//! Width, range, interrupt and response invariants.
use crate::{Mapping, Need, Register, Registers, Span, Width, regs::Field, zuma::isp_fe};
use hw::BusAddr;

fn width() -> Width {
    match kani::any::<u8>() & 3 {
        0 => Width::W8,
        1 => Width::W16,
        2 => Width::W32,
        _ => Width::W64,
    }
}

#[kani::proof]
fn whole_native_word_inside_window() {
    let len: usize = kani::any();
    let offset: usize = kani::any();
    let native = width();
    let access = width();
    if let Ok(f) = Field::new(len, native, offset, access) {
        assert!(f.offset <= offset);
        assert_eq!(f.offset & (native.bytes() - 1), 0);
        assert!(offset + access.bytes() <= f.offset + native.bytes());
        assert!(f.offset + native.bytes() <= len);
        assert_eq!(f.shift as usize, (offset - f.offset) * 8);
    }
}

#[kani::proof]
fn modifying_a_subword_preserves_neighbors() {
    let offset: usize = kani::any();
    let Ok(f) = Field::new(8, Width::W64, offset, width()) else {
        return;
    };
    let old: u64 = kani::any();
    let selected: u64 = kani::any();
    let value: u64 = kani::any();
    let result = f.replace(old, selected, value);
    let physical = (selected & f.mask) << f.shift;
    assert_eq!(result & !physical, old & !physical);
    assert_eq!(f.get(result) & selected, selected & value & f.mask);
}

#[kani::proof]
fn dma_span_has_representable_ends() {
    let address: u64 = kani::any();
    let capacity: usize = kani::any();
    let offset: usize = kani::any();
    let length: usize = kani::any();
    let span = Span::new(BusAddr(address), capacity, offset, length);
    let end = offset as u128 + length as u128;
    let valid = length > 0 && end <= capacity as u128 && u128::from(address) + end <= 1u128 << 64;
    assert_eq!(span.is_ok(), valid);
    if let Ok(s) = span {
        assert_eq!(s.address().0, address + offset as u64);
        assert_eq!(s.offset() + s.bytes(), end as usize);
    }
}

#[kani::proof]
fn response_shape_is_atomic() {
    let mut a = Need {
        reads: kani::any(),
        bytes: kani::any(),
    };
    let before = a;
    let len: usize = kani::any();
    if a.add(len).is_ok() {
        assert_eq!(a.bytes, before.bytes + len);
        assert_eq!(a.reads, before.reads + 1);
    } else {
        assert_eq!(a, before);
    }
}

#[kani::proof]
fn mask_inversion_is_reversible() {
    let regs = Registers {
        inverted: kani::any(),
        ..Registers::w1c(Register::dword(0, 8), 4)
    };
    let bits: u64 = kani::any();
    let value: u64 = kani::any();
    let physical = regs.physical(value, bits);
    assert_eq!(physical & !bits, 0);
    assert_eq!(regs.physical(physical, bits), value & bits);
}

#[kani::proof]
fn event_offsets_round_trip() {
    let code: u32 = kani::any();
    let base: u32 = kani::any();
    let bits: u64 = kani::any();
    let mapping = Mapping::linear(base, bits);
    if let Some(bit) = mapping.bit(code) {
        assert!(bit < 64);
        assert_eq!(code, base + u32::from(bit));
        assert_eq!(mapping.route(bit).unwrap().code, code);
    }
}

#[kani::proof]
fn frame_id_has_no_channel_alias() {
    let owner: u16 = kani::any();
    let context: u8 = kani::any();
    let channel: u8 = kani::any();
    let event = isp_fe::CSIS_FS_INT.event(owner, context, channel);
    assert_eq!(event.is_some(), context < 12 && channel < 32);
    if let Some(id) = event {
        assert_eq!(id.owner(), owner);
        assert_eq!(
            id.code(),
            5696 + u32::from(context) * 32 + u32::from(channel)
        );
        assert!(id.code() < 6080);
    }
}

#[kani::proof]
#[kani::solver(kissat)]
fn signed_qos_floor() {
    use crate::platform::dpm::khz;
    let hz: u64 = kani::any();
    if let Ok(rate) = khz(hz) {
        if let Some(k) = rate {
            assert!(k > 0 && k <= i32::MAX as u32);
            let floor = u64::from(k) * 1000;
            assert!(floor <= hz && hz - floor < 1000);
        } else {
            assert_eq!(hz, 0);
        }
    } else {
        assert!(hz < 1000 || hz / 1000 > i32::MAX as u64);
    }
}

#[kani::proof]
fn bts_peak_is_idempotent() {
    use crate::platform::dpm::Bandwidth;
    let input = Bandwidth {
        read: kani::any(),
        write: kani::any(),
        peak: kani::any(),
        realtime: kani::any(),
    };
    let normalized = input.effective();
    assert_eq!(normalized.effective(), normalized);
    assert_eq!(normalized.read, input.read);
    assert_eq!(normalized.write, input.write);
    assert_eq!(normalized.realtime, input.realtime);
    let request = input.traffic();
    assert_eq!(request.read, u64::from(input.read) * 1000);
    assert_eq!(request.write, u64::from(input.write) * 1000);
    assert_eq!(request.peak, u64::from(normalized.peak) * 1000);
    assert_eq!(request.rt, u64::from(input.realtime) * 1000);
    if input.peak != 0 {
        assert_eq!(normalized, input);
    } else {
        assert_eq!(normalized.peak, input.read.max(input.write) / 4);
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn cache_selection_is_free_and_large_enough() {
    use crate::platform::slc::{Partition, select};
    let size: u32 = kani::any();
    let bytes: u64 = kani::any();
    let busy: u16 = kani::any();
    let table = [
        Partition {
            key: 1,
            id: 0,
            kib: size,
        },
        Partition {
            key: 2,
            id: 1,
            kib: u32::MAX,
        },
    ];
    let found = select(&table, busy, bytes);
    let first = busy & 1 == 0 && bytes > 0 && u64::from(size) * 1024 >= bytes;
    let second = busy & 2 == 0 && bytes > 0 && u64::from(u32::MAX) * 1024 >= bytes;
    assert_eq!(found.is_some(), first || second);
    assert_eq!(found == Some(0), first);
    assert_eq!(found == Some(1), !first && second);
}

#[kani::proof]
#[kani::unwind(4)]
fn power_sequence_must_cover_up_and_down() {
    use crate::platform::power::{Power, Resource, Sequence, Step};
    let table = [Resource::Gpio(1), Resource::Clock(1)];
    let second = Step::new(kani::any::<usize>());
    let sequence = [Sequence {
        up: &[Step::new(0), Step::new(1)],
        down: &[second, Step::new(0)],
    }];
    let mut scratch = [!0; 3];
    assert_eq!(
        Power::new(&table, &sequence, &mut scratch).is_ok(),
        second.index == 1
    );
    for word in scratch {
        assert_eq!(word, if second.index == 1 { 0 } else { !0 });
    }
}
