//! The SD CMD19 and eMMC CMD21 tuning sequences, in little-endian
//! words as read from the DMA buffer. SD Physical Layer, JESD84-B51,
//! Linux `mmc_send_tuning`.

use crate::BusWidth;

/// 64 bytes for a 4-bit transfer.
pub const FOUR: [u32; 16] = [
    0x00ff_0fff,
    0xccc3_ccff,
    0xffcc_3cc3,
    0xeffe_fffe,
    0xddff_dfff,
    0xfbff_fbff,
    0xff7f_ffbf,
    0xefbd_f777,
    0xf0ff_f0ff,
    0x3ccc_fc0f,
    0xcfcc_33cc,
    0xeeff_efff,
    0xfdff_fdff,
    0xffbf_ffdf,
    0xfff7_ffbb,
    0xde7b_7ff7,
];

/// 128 bytes for an 8-bit transfer.
pub const EIGHT: [u32; 32] = [
    0xff00_ffff,
    0x0000_ffff,
    0xcccc_ffff,
    0xcccc_33cc,
    0xcc33_33cc,
    0xffff_cccc,
    0xffff_eeff,
    0xffee_eeff,
    0xffdd_ffff,
    0xdddd_ffff,
    0xbbff_ffff,
    0xbbff_ffff,
    0xffff_ffbb,
    0xffff_ff77,
    0x77ff_7777,
    0xffee_ddbb,
    0x00ff_ffff,
    0x00ff_ffff,
    0xccff_ff00,
    0xcc33_cccc,
    0x3333_cccc,
    0xffcc_cccc,
    0xffee_ffff,
    0xeeee_ffff,
    0xddff_ffff,
    0xddff_ffff,
    0xffff_ffdd,
    0xffff_ffbb,
    0xffff_bbbb,
    0xffff_77ff,
    0xff77_77ff,
    0xeedd_bb77,
];

/// Tuning requires a four- or eight-bit bus.
#[must_use]
pub const fn words(width: BusWidth) -> Option<&'static [u32]> {
    match width {
        BusWidth::W4 => Some(&FOUR),
        BusWidth::W8 => Some(&EIGHT),
        BusWidth::W1 => None,
    }
}
