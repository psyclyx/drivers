//! Kani bounded proofs: the bit-mask decode, page alignment, range
//! containment, and the binding invariant (whatever `for_screen_info`
//! accepts fits its memory).

#![allow(dead_code)]

use crate::ctrl::{Config, MemRange, page_align};
use crate::sysfb::{LfbBar, Relocation, relocate};
use crate::wire::gop::find_bits;
use crate::wire::screen_info::{ScreenInfo, VIDEO_TYPE_EFI};

/// `find_bits` recovers any contiguous mask exactly.
#[kani::proof]
fn find_bits_recovers_contiguous_masks() {
    let pos: u32 = kani::any();
    let len: u32 = kani::any();
    kani::assume(len >= 1 && len <= 32 && pos < 32 && pos + len <= 32);
    let mask = if len == 32 {
        u32::MAX
    } else {
        ((1u32 << len) - 1) << pos
    };
    assert_eq!(find_bits(mask), (pos as u8, len as u8));
}

/// `page_align` rounds up to the next page, never down, and only fails at
/// the top of the address space.
#[kani::proof]
fn page_align_rounds_up() {
    let x: u64 = kani::any();
    match page_align(x) {
        Some(a) => {
            assert!(a >= x && a - x < 4096 && a % 4096 == 0);
        }
        None => assert!(x > u64::MAX - 4095),
    }
}

/// `MemRange::contains` is interval inclusion, without overflow.
#[kani::proof]
fn contains_is_inclusion() {
    let a = MemRange::new(kani::any(), kani::any());
    let b = MemRange::new(kani::any(), kani::any());
    let (ae, be) = (
        u128::from(a.start) + u128::from(a.len),
        u128::from(b.start) + u128::from(b.len),
    );
    assert_eq!(a.contains(&b), b.start >= a.start && be <= ae);
}

/// An EFI `screen_info` (32-bit XRGB layout, any width, line length, base
/// and memory size) that `for_screen_info` accepts describes a framebuffer
/// inside its memory with a stride that holds a line. The height is a
/// power of two per harness (`size / height` with a symbolic height is
/// beyond the gate's time budget); the proptest
/// `random_screen_info_never_misbinds` covers every height.
fn accepted_screen_info_fits(height: u16) {
    let si = ScreenInfo {
        orig_video_is_vga: VIDEO_TYPE_EFI,
        lfb_width: kani::any(),
        lfb_height: height,
        lfb_depth: 32,
        lfb_base: kani::any(),
        lfb_size: kani::any(),
        lfb_linelength: kani::any(),
        red_size: 8,
        red_pos: 16,
        green_size: 8,
        green_pos: 8,
        blue_size: 8,
        blue_pos: 0,
        ..ScreenInfo::default()
    };
    if let Ok(c) = Config::for_screen_info(&si) {
        assert!(u64::from(c.height) * u64::from(c.stride) <= c.mem.len);
        assert!(u64::from(c.stride) >= u64::from(c.width) * 4);
        assert!(c.mem.start != 0);
    }
}

#[kani::proof]
fn accepted_screen_info_fits_512() {
    accepted_screen_info_fits(512);
}

#[kani::proof]
fn accepted_screen_info_fits_1024() {
    accepted_screen_info_fits(1024);
}

/// A relocation that moves the framebuffer keeps it inside the new BAR.
#[kani::proof]
fn relocation_stays_in_the_bar() {
    let mut si = ScreenInfo {
        orig_video_is_vga: VIDEO_TYPE_EFI,
        lfb_size: kani::any(),
        ..ScreenInfo::default()
    };
    let lfb = LfbBar {
        bar: 0,
        offset: kani::any(),
        res_start: kani::any(),
    };
    let bar = MemRange::new(kani::any(), kani::any());
    if let Relocation::Moved(base) = relocate(&mut si, &lfb, bar) {
        let size = u64::from(si.lfb_size);
        assert!(bar.contains(&MemRange::new(base, size)));
        assert_eq!(si.lfb_base(), base);
    }
}
