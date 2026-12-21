//! Symbolic hardware fields, addressing and queue invariants.
use crate::{
    Capabilities, Format, Modifier, Pixel, Queue, WORDS,
    job::downscale,
    power::limit,
    program::{MASK, descriptor},
    queue::elapsed,
    regs as r,
    vbif::limit_field,
};

fn queue() -> Queue {
    if kani::any() { Queue::High } else { Queue::Low }
}

#[kani::proof]
fn hardware_capability_mask() {
    let mdss: u32 = kani::any();
    let top: u32 = kani::any();
    if let Ok(c) = Capabilities::detect(mdss, top) {
        assert_eq!((c.mdss(), c.top()), (mdss, top));
        assert_eq!(c.counters(), mdss >= 0x5000_0000);
        if c.inline() {
            assert!(c.ubwc() >= 2 && c.ubwc() <= 4);
        }
        if mdss >> 16 == 0x6006 || mdss >> 16 == 0x6009 {
            assert_eq!(c.ubwc(), 0);
        }
        assert!(matches!(top >> 16, 0x1000 | 0x1001));
    }
}

#[kani::proof]
fn visible_completions_stay_inside_live_ring() {
    let seq = kani::any::<u16>() & MASK;
    let sample = kani::any::<u16>() & MASK;
    let depth = kani::any::<u16>();
    kani::assume(depth <= 8);
    let count = elapsed(seq, sample, depth);
    let target = if sample >= seq { sample } else { sample + 4096 };
    assert_eq!(count.is_some(), target <= seq + depth);
    if let Some(n) = count {
        assert!(n <= depth);
        assert_eq!((seq + n) & MASK, sample);
    }
}

#[kani::proof]
fn active_slot_and_priority_do_not_alias() {
    let seq = kani::any::<u16>() & MASK;
    let dist = kani::any::<u16>();
    kani::assume((1..8).contains(&dist));
    let q = queue();
    let slot = q.slot(seq);
    assert_ne!(slot, q.slot((seq + dist) & MASK));
    assert_ne!(Queue::Low.slot(seq), Queue::High.slot(kani::any()));
    assert_eq!(slot / 8, q as usize);
    assert!(slot * WORDS + WORDS <= 2048);
}

#[kani::proof]
fn descriptor_fields_are_disjoint() {
    let seq: u16 = kani::any();
    let words = usize::from(kani::any::<u8>());
    let offset = queue().slot(seq) * WORDS;
    let irq: bool = kani::any();
    let inline: bool = kani::any();
    kani::assume((1..=WORDS).contains(&words));
    let raw = descriptor(offset, words, seq, irq, inline);
    assert_eq!((raw & 0x3fff) as usize, offset);
    assert_eq!((raw >> 14 & 0x3ff) as usize, words);
    assert_eq!(raw & (1 << 27) != 0, inline);
    assert_eq!(raw >> 30, if irq { u32::from(seq & 1) + 1 } else { 0 });
    assert_eq!(raw & 0x3700_0000, 0);
}

#[kani::proof]
fn packed_read_write_queues_select_exactly_one_byte() {
    let client = kani::any::<u8>() & 15;
    let bank = if kani::any() {
        r::VBIF_RD_LIM_CONF
    } else {
        r::VBIF_WR_LIM_CONF
    };
    let (reg, shift) = limit_field(client, bank);
    assert_eq!(
        reg.offset - bank.offset + usize::from(shift) / 8,
        usize::from(client)
    );
    let value = kani::any::<u32>();
    let limit = kani::any::<u8>();
    let mask = 0xff << shift;
    let next = (value & !mask) | (u32::from(limit) << shift);
    assert_eq!(next & !mask, value & !mask);
    assert_eq!((next >> shift) as u8, limit);
}
#[kani::proof]
fn compressed_output_is_never_overdecimated() {
    let raw = || u32::from(kani::any::<u8>());
    let (w, h, dw, dh) = (raw(), raw(), raw(), raw());
    let frac: bool = kani::any();
    let pixel = if kani::any() {
        Pixel::Tp10
    } else {
        Pixel::P010
    };
    if let Some(code) = downscale(frac, Format::new(pixel, Modifier::Ubwc), (w, h), (dw, dh)) {
        assert!(dw > 0 && dh > 0);
        match code {
            0 => assert!(w == dw && h == dh),
            1 => assert!(frac && 2 * w == 3 * dw && 2 * h == 3 * dh),
            n => {
                assert!(matches!(n, 2 | 4));
                if pixel == Pixel::Tp10 {
                    assert!(n <= 2);
                }
                assert!(w == dw * u32::from(n) && h == dh * u32::from(n));
            }
        }
    }
}
#[kani::proof]
fn level_mask_respects_disabled_policy() {
    let caps = Capabilities::detect(
        if kani::any() {
            0x5004_0001
        } else {
            0x6003_0000
        },
        0x1001_0000,
    )
    .unwrap();
    let p = if kani::any() {
        Pixel::Argb8888
    } else {
        Pixel::Nv12
    };
    let base: u8 = kani::any();
    let bound = limit(caps, p, kani::any(), base);
    assert_eq!(bound == 0, base == 0);
    assert!(bound == base || matches!(bound, 2 | 4 | 8 | 16));
}
#[kani::proof]
fn ten_bit_components_use_the_correct_port() {
    let pixel = if kani::any() {
        Pixel::P010
    } else {
        Pixel::Tp10
    };
    let modifier = if kani::any() {
        Modifier::Tiled
    } else {
        Modifier::Ubwc
    };
    let write: bool = kani::any();
    let pack = Format::new(pixel, modifier).packing(write).unwrap();
    let word = pack.format;
    assert_eq!(word >> 21 & 1, u32::from(write));
    assert_eq!(word >> 14 & 1, u32::from(!write));
    assert_eq!(word >> 17 & 3, if pixel == Pixel::Tp10 { 1 } else { 2 });
    assert_eq!(word >> 23 & 3, 3);
    assert_eq!(pack.compressed, modifier == Modifier::Ubwc);
}

#[kani::proof]
fn camera_dma_is_below_four_gib() {
    let addr: u64 = kani::any();
    let bytes: usize = kani::any();
    let valid = addr != 0
        && bytes != 0
        && addr
            .checked_add(bytes as u64)
            .is_some_and(|end| end <= u64::from(u32::MAX));
    assert_eq!(crate::security::physical(addr, bytes), valid);
}
#[kani::proof]
fn no_protected_domain_crossing() {
    use crate::security::domain;
    use scm::display::{Phase, Purpose::Camera};
    let src: bool = kani::any();
    let dst: bool = kani::any();
    assert_eq!(domain(None, src, dst).ok(), (src == dst).then_some(src));
    assert_eq!(
        domain(Some(Phase::Active(Camera)), src, dst).ok(),
        (src && dst).then_some(true)
    );
    assert_eq!(
        domain(Some(Phase::Attached), src, dst).ok(),
        (!src && !dst).then_some(false)
    );
    assert!(domain(Some(Phase::Switching(Camera)), src, dst).is_err());
    assert!(domain(Some(Phase::Returning(Camera)), src, dst).is_err());
}
