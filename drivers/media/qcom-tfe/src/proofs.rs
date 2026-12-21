//! Capture layout, sampling, clock and event invariants.
use crate::{Block, Camif, Events, Format, Path, Paths, Pattern, Port, Sampling, Stream, Sync};
use csi2::{Bayer, Raw};

#[kani::proof]
fn camif_epoch() {
    let lines = kani::any::<u16>();
    let blank = kani::any::<u16>();
    let c = Camif::new(Pattern::Bayer(Bayer::Rggb), lines, blank);
    let epoch = c.epoch();
    assert_eq!(epoch.is_ok(), lines > 0);
    if let Ok(v) = epoch {
        let end = u32::from(lines) - 1;
        assert_eq!(v >> 16, ((end + u32::from(blank)) / 2).min(end));
        assert_eq!(v as u16, 20);
    }
}
#[kani::proof]
fn dual_groups() {
    let id = kani::any::<u8>();
    let slave = kani::any::<bool>();
    let mask = kani::any::<u8>();
    let sync = if slave {
        Sync::Slave(id)
    } else {
        Sync::Master(id)
    };
    let mut c = Camif::new(Pattern::Bayer(Bayer::Grbg), 100, 7);
    c.sync = sync;
    let r = c.core();
    assert_eq!(r.is_ok(), id < 3);
    if let Ok(v) = r {
        assert_eq!(v >> 18, u32::from(id) + 1);
        assert_eq!(v & 1, u32::from(slave));
        assert_eq!(v & 0x106, 0x106);
    }
    let [x, y] = sync.composite(mask);
    assert_eq!(x >> 16, u32::from(mask));
    assert_eq!(x as u16, if slave { u16::from(mask) } else { 0 });
    assert_eq!(y, u32::from(mask));
}

#[kani::proof]
fn rdi_word_count() {
    let width = kani::any::<u16>();
    let height = kani::any::<u16>();
    let stride = kani::any::<u32>();
    let stream = Stream::new(Port::Rdi1, Format::Mipi(Raw::Bits10), width, height, stride);
    let g = stream.geometry();
    let row = u32::from(width) / 4 * 5;
    let bytes = u64::from(stride) * u64::from(height);
    let valid = width != 0
        && width % 4 == 0
        && height != 0
        && stride % 8 == 0
        && stride >= row
        && bytes < 1 << 32;
    assert_eq!(g.is_ok(), valid);
    if let Ok(g) = g {
        assert_eq!(g.size >> 16, u32::from(height));
        assert_eq!(u32::from(g.size as u16), row.div_ceil(8));
        assert_eq!(g.row, row);
        assert_eq!(u64::from(g.bytes), bytes);
        assert_eq!(g.packer, 10);
        assert_eq!(g.config, 1);
    }
}
#[kani::proof]
fn client_groups() {
    let i = kani::any::<usize>();
    kani::assume(i < Port::ALL.len());
    let p = Port::ALL[i];
    assert!(p.wm() < 10 && p.group() < 8 && p.rup() < 4);
    assert_eq!(p.mid() as usize, p.wm() + 16);
    assert_eq!(p.wm(), i.min(9));
    assert_eq!(p.flag().0, 1 << i);
    assert_eq!(p.group() == 7, p == Port::Pdaf || p == Port::Rdi2);
}
#[kani::proof]
#[kani::unwind(34)]
fn valid_sampling_words() {
    let s = Sampling {
        period: kani::any(),
        frames: kani::any(),
        interrupts: kani::any(),
    };
    if let Ok([p, frames, q, irqs]) = s.words() {
        assert!(p < 32 && p == q);
        assert_eq!(p + 1, u32::from(s.period));
        assert_eq!(frames, s.frames);
        assert_eq!(irqs, s.interrupts);
        assert!(irqs != 0 && irqs & !frames == 0);
        assert_eq!(frames & !(u32::MAX >> (31 - p)), 0);
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn path_events() {
    let status = kani::any::<u32>();
    let active = Paths(kani::any());
    let bus = kani::any::<u32>();
    let e = Events::decode(status, bus, active);
    let i = kani::any::<usize>();
    kani::assume(i < 4);
    let p = Path::ALL[i];
    let bits = if active.contains(p.flag()) {
        p.events(status)
    } else {
        0
    };
    assert_eq!(e.sof.contains(p.flag()), bits & 1 != 0);
    assert_eq!(e.eof.contains(p.flag()), bits & 2 != 0);
    assert_eq!(e.epoch[0].contains(p.flag()), bits & 4 != 0);
    assert_eq!(e.epoch[1].contains(p.flag()), bits & 8 != 0);
    assert_eq!(u32::from(e.updates), bus & 15);
}
#[kani::proof]
fn iq_isolation() {
    let index = kani::any::<usize>();
    kani::assume(index < Block::ALL.len());
    let off = kani::any::<u32>();
    let b = Block::ALL[index];
    if b.contains(off) {
        assert_eq!(off % 4, 0);
        assert!(off >= 0x2660 && off < 0x3900);
        assert_eq!((off - 0x2600) / 0x200, index as u32);
    }
}

#[kani::proof]
fn camera_memory_fits_address_registers() {
    let a: u64 = kani::any();
    let capacity: usize = kani::any();
    let bytes: usize = kani::any();
    let ok = a % 64 == 0
        && bytes > 0
        && bytes <= capacity
        && u128::from(a) + bytes as u128 <= 1u128 << 32;
    assert_eq!(crate::arena::base(a, capacity, bytes).is_ok(), ok);
}

#[kani::proof]
fn separate_camera_regions() {
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    let n: usize = kani::any();
    let m: usize = kani::any();
    kani::assume(n != 0 && m != 0);
    let separate =
        u128::from(a) + n as u128 <= u128::from(b) || u128::from(b) + m as u128 <= u128::from(a);
    assert_eq!(crate::arena::disjoint(a, n, b, m), separate);
}

#[kani::proof]
fn secure_capability_matches_write_master_and_route() {
    let i: usize = kani::any();
    kani::assume(i < Port::ALL.len());
    let port = Port::ALL[i];
    let eligible = match port.wm() {
        0 | 1 | 7 | 8 => true,
        9 => matches!(port.path(), Path::Rdi2),
        _ => false,
    };
    assert_eq!(port.supports_protection(), eligible);
}
