//! Keyboard scancode tables from `drivers/input/keyboard/atkbd.c`, copied
//! verbatim: `atkbd_set2_keycode[]`, `atkbd_set3_keycode[]`,
//! `atkbd_unxlate_table[]` and `atkbd_scroll_keys[]`.
//!
//! The tables are indexed by the "compat scancode" `atkbd_compat_scancode`
//! builds: for set 2, bits 0..7 are the code with its high bit moved to
//! bit 8, and bit 7 marks an `0xe0` prefix; for set 3, bit 8 marks the
//! prefix. The values are Linux `KEY_*` codes; `0` is
//! [`ATKBD_KEY_UNKNOWN`], `255` is [`ATKBD_KEY_NULL`] (a code to ignore),
//! and the `0xfff8..=0xfffe` values are the scroll-wheel pseudo keys.

/// `ATKBD_KEYMAP_SIZE`.
pub const ATKBD_KEYMAP_SIZE: usize = 512;
/// `ATKBD_KEY_UNKNOWN`: the table has no key here.
pub const ATKBD_KEY_UNKNOWN: u16 = 0;
/// `ATKBD_KEY_NULL`: a code to swallow silently.
pub const ATKBD_KEY_NULL: u16 = 255;
/// `ATKBD_SCR_1`: scroll by 1.
pub const ATKBD_SCR_1: u16 = 0xfffe;
/// `ATKBD_SCR_2`: scroll by 2.
pub const ATKBD_SCR_2: u16 = 0xfffd;
/// `ATKBD_SCR_4`: scroll by 4.
pub const ATKBD_SCR_4: u16 = 0xfffc;
/// `ATKBD_SCR_8`: scroll by 8.
pub const ATKBD_SCR_8: u16 = 0xfffb;
/// `ATKBD_SCR_CLICK`: wheel click.
pub const ATKBD_SCR_CLICK: u16 = 0xfffa;
/// `ATKBD_SCR_LEFT`: horizontal scroll left.
pub const ATKBD_SCR_LEFT: u16 = 0xfff9;
/// `ATKBD_SCR_RIGHT`: horizontal scroll right.
pub const ATKBD_SCR_RIGHT: u16 = 0xfff8;
/// `ATKBD_SPECIAL`: every keycode at or above this is a scroll pseudo key.
pub const ATKBD_SPECIAL: u16 = ATKBD_SCR_RIGHT;

/// `atkbd_scroll_keys[]`: `(keycode, set-2 code)` of the scroll wheel on
/// MS Office and similar keyboards, applied when `atkbd.scroll` is set.
pub const ATKBD_SCROLL_KEYS: [(u16, u8); 7] = [
    (ATKBD_SCR_1, 0xc5),
    (ATKBD_SCR_2, 0x9d),
    (ATKBD_SCR_4, 0xa4),
    (ATKBD_SCR_8, 0x9b),
    (ATKBD_SCR_CLICK, 0xe0),
    (ATKBD_SCR_LEFT, 0xcb),
    (ATKBD_SCR_RIGHT, 0xd2),
];

const fn table(init: &[u16]) -> [u16; ATKBD_KEYMAP_SIZE] {
    let mut t = [0u16; ATKBD_KEYMAP_SIZE];
    let mut i = 0;
    while i < init.len() {
        t[i] = init[i];
        i += 1;
    }
    t
}

/// `atkbd_set2_keycode[ATKBD_KEYMAP_SIZE]`.
pub static ATKBD_SET2_KEYCODE: [u16; ATKBD_KEYMAP_SIZE] = table(&[
    0, 67, 65, 63, 61, 59, 60, 88, 183, 68, 66, 64, 62, 15, 41, 117, //
    184, 56, 42, 93, 29, 16, 2, 0, 185, 0, 44, 31, 30, 17, 3, 0, //
    186, 46, 45, 32, 18, 5, 4, 95, 187, 57, 47, 33, 20, 19, 6, 183, //
    188, 49, 48, 35, 34, 21, 7, 184, 189, 0, 50, 36, 22, 8, 9, 185, //
    190, 51, 37, 23, 24, 11, 10, 0, 191, 52, 53, 38, 39, 25, 12, 0, //
    192, 89, 40, 0, 26, 13, 0, 193, 58, 54, 28, 27, 0, 43, 0, 194, //
    0, 86, 91, 90, 92, 0, 14, 94, 0, 79, 124, 75, 71, 121, 0, 0, //
    82, 83, 80, 76, 77, 72, 1, 69, 87, 78, 81, 74, 55, 73, 70, 99, //
    //
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, //
    217, 100, 255, 0, 97, 165, 0, 0, 156, 0, 0, 0, 0, 0, 0, 125, //
    173, 114, 0, 113, 0, 0, 0, 126, 128, 0, 0, 140, 0, 0, 0, 127, //
    159, 0, 115, 0, 164, 0, 0, 116, 158, 0, 172, 166, 0, 0, 0, 142, //
    157, 0, 0, 0, 0, 0, 0, 0, 155, 0, 98, 0, 0, 163, 0, 0, //
    226, 0, 0, 0, 0, 0, 0, 0, 0, 255, 96, 0, 0, 0, 143, 0, //
    0, 0, 0, 0, 0, 0, 0, 0, 0, 107, 0, 105, 102, 0, 0, 112, //
    110, 111, 108, 112, 106, 103, 0, 119, 0, 118, 109, 0, 99, 104, 119, 0, //
    //
    0, 0, 0, 65, 99,
]);

/// `atkbd_set3_keycode[ATKBD_KEYMAP_SIZE]`.
pub static ATKBD_SET3_KEYCODE: [u16; ATKBD_KEYMAP_SIZE] = table(&[
    0, 0, 0, 0, 0, 0, 0, 59, 1, 138, 128, 129, 130, 15, 41, 60, //
    131, 29, 42, 86, 58, 16, 2, 61, 133, 56, 44, 31, 30, 17, 3, 62, //
    134, 46, 45, 32, 18, 5, 4, 63, 135, 57, 47, 33, 20, 19, 6, 64, //
    136, 49, 48, 35, 34, 21, 7, 65, 137, 100, 50, 36, 22, 8, 9, 66, //
    125, 51, 37, 23, 24, 11, 10, 67, 126, 52, 53, 38, 39, 25, 12, 68, //
    113, 114, 40, 43, 26, 13, 87, 99, 97, 54, 28, 27, 43, 43, 88, 70, //
    108, 105, 119, 103, 111, 107, 14, 110, 0, 79, 106, 75, 71, 109, 102, 104, //
    82, 83, 80, 76, 77, 72, 69, 98, 0, 96, 81, 0, 78, 73, 55, 183, //
    //
    184, 185, 186, 187, 74, 94, 92, 93, 0, 0, 0, 125, 126, 127, 112, 0, //
    0, 139, 172, 163, 165, 115, 152, 172, 166, 140, 160, 154, 113, 114, 167, 168, //
    148, 149, 147, 140,
]);

/// `atkbd_unxlate_table[128]`: set-1 (translated) code to set-2 code, how
/// `atkbd_set_keycode_table` builds the keymap of a translating controller.
pub static ATKBD_UNXLATE_TABLE: [u8; 128] = [
    0, 118, 22, 30, 38, 37, 46, 54, 61, 62, 70, 69, 78, 85, 102, 13, //
    21, 29, 36, 45, 44, 53, 60, 67, 68, 77, 84, 91, 90, 20, 28, 27, //
    35, 43, 52, 51, 59, 66, 75, 76, 82, 14, 18, 93, 26, 34, 33, 42, //
    50, 49, 58, 65, 73, 74, 89, 124, 17, 41, 88, 5, 6, 4, 12, 3, //
    11, 2, 10, 1, 9, 119, 126, 108, 117, 125, 123, 107, 115, 116, 121, 105, //
    114, 122, 112, 113, 127, 96, 97, 120, 7, 15, 23, 31, 39, 47, 55, 63, //
    71, 79, 86, 94, 8, 16, 24, 32, 40, 48, 56, 64, 72, 80, 87, 111, //
    19, 25, 57, 81, 83, 92, 95, 98, 99, 100, 101, 103, 104, 106, 109, 110,
];

/// The set-2 to set-1 translation a translating controller applies to the
/// bytes from the keyboard (the inverse of [`ATKBD_UNXLATE_TABLE`], what
/// QEMU's `ps2_raw_keycode[]` holds): set-2 code `c` (without its release
/// prefix) becomes set-1 code `xlate(c)`; the `0xf0` prefix becomes bit 7
/// of the following byte. Codes with no set-1 counterpart (`0xe0`, `0xe1`,
/// `0xfa`, `0xaa`, ...) pass through unchanged.
#[must_use]
pub fn xlate(set2: u8) -> u8 {
    // F7 is set-2 0x83, which does not fit in seven bits; translating
    // controllers (and `atkbd_unxlate_table[0x41] == 2`) use 0x02 for it.
    if set2 == 0x83 {
        return 0x41;
    }
    let mut i = 0u8;
    while usize::from(i) < ATKBD_UNXLATE_TABLE.len() {
        if ATKBD_UNXLATE_TABLE[usize::from(i)] == set2 && i != 0x41 {
            return i;
        }
        i += 1;
    }
    set2
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tables_have_linux_spot_values() {
        assert_eq!(ATKBD_SET2_KEYCODE[0x1c], 30); // 'A'
        assert_eq!(ATKBD_SET2_KEYCODE[0x5a], 28); // Enter
        assert_eq!(ATKBD_SET2_KEYCODE[0x76], 1); // Esc
        assert_eq!(ATKBD_SET2_KEYCODE[0x02], 65); // F7 (0x83 folded)
        assert_eq!(ATKBD_SET2_KEYCODE[0x103], 65); // F7 at 0x83 | 0x80 << 1
        assert_eq!(ATKBD_SET2_KEYCODE[0x104], 99);
        assert_eq!(ATKBD_SET2_KEYCODE[0x1f0], 0); // never filled
        assert_eq!(ATKBD_SET3_KEYCODE[0x07], 59);
        assert_eq!(ATKBD_SET3_KEYCODE[0x93], 163);
        assert_eq!(ATKBD_SET3_KEYCODE[0x99], 140);
        assert_eq!(ATKBD_UNXLATE_TABLE[1], 118);
        assert_eq!(ATKBD_UNXLATE_TABLE[0x1c], 90); // set-1 Enter -> set-2 0x5a
        assert_eq!(xlate(0x5a), 0x1c);
        assert_eq!(xlate(0x76), 0x01);
        assert_eq!(xlate(0x83), 0x41);
        assert_eq!(xlate(0xfa), 0xfa);
        assert_eq!(xlate(0xe0), 0xe0);
        // Round trip for every set-1 code with a set-2 counterpart.
        for (s1, &s2) in ATKBD_UNXLATE_TABLE.iter().enumerate().skip(1) {
            if s1 != 0x41 {
                assert_eq!(usize::from(xlate(s2)), s1, "set-2 {s2:#x}");
            }
        }
    }
}
