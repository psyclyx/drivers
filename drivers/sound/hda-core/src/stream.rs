//! The stream descriptor steps both HD Audio hosts take the same way,
//! over a window onto one descriptor block ([`sd`]
//! offsets; `hw::Window::new(bar, sd_base(index))`).
//!
//! The sequences around them are not shared: `halos-hda`'s stream reset
//! (`snd_hdac_stream_reset()`: byte-wide `SD_CTL` updates on most
//! controllers, timeouts logged and ignored, the position buffer entry
//! zeroed) and `halos-sof`'s (`hda_dsp_stream_reset()`: dword updates, a
//! timeout fails the boot, a settle delay between the two waits) differ
//! in access width, order and error policy, as their Linux originals do.
//! What is the same register traffic in both is here.

use hw::Mmio;

use crate::regs::{SD_INT_MASK, SdCtl, SdSts, sd};

/// Point the engine at a BDL: `SD_BDLPL` then `SD_BDLPU`
/// (`snd_hdac_stream_setup()`, `hda_dsp_stream_hw_params()`). The list
/// must be 128-byte aligned; the low bits are written as given.
#[inline]
pub fn set_bdl<M: Mmio>(sd: &M, addr: u64) {
    sd.write(sd::BDLPL, addr as u32);
    sd.write(sd::BDLPU, (addr >> 32) as u32);
}

/// "reset BDL address": `SD_BDLPL` = `SD_BDLPU` = 0
/// (`snd_hdac_stream_setup_periods()`, `hda_dsp_stream_hw_params()`).
#[inline]
pub fn clear_bdl<M: Mmio>(sd: &M) {
    set_bdl(sd, 0);
}

/// Acknowledge the three interrupt status bits (`SD_STS`, write one to
/// clear): "clear stream status" (`azx_int_clear()`,
/// `hda_dsp_ctrl_init_chip()`, `snd_hdac_stream_clear()`).
#[inline]
pub fn clear_status<M: Mmio>(sd: &M) {
    sd.write(sd::STS, SdSts(SD_INT_MASK));
}

/// The BDL pointer and `SD_CTL` zeroed (`snd_hdac_stream_cleanup()`,
/// `hda_data_stream_cleanup()`).
#[inline]
pub fn cleanup<M: Mmio>(sd: &M) {
    clear_bdl(sd);
    sd.write(sd::CTL, SdCtl(0));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::regs::sd_base;
    use hw::{ArrayMmio, Window};

    #[test]
    fn steps_touch_only_their_descriptor() {
        let m = ArrayMmio::<0x80>::new();
        let w = Window::new(&m, sd_base(2));
        m.write32(sd_base(2), 0x0014_0006);
        set_bdl(&w, 0x1_2345_6780);
        assert_eq!(m.read32(sd_base(2) + 0x18), 0x2345_6780);
        assert_eq!(m.read32(sd_base(2) + 0x1c), 1);
        clear_status(&w);
        assert_eq!(m.read8(sd_base(2) + 3), SD_INT_MASK);
        cleanup(&w);
        assert_eq!(m.read32(sd_base(2) + 0x18), 0);
        assert_eq!(m.read32(sd_base(2) + 0x1c), 0);
        assert_eq!(m.read32(sd_base(2)), 0);
        assert_eq!(m.read32(sd_base(1)), 0);
        assert_eq!(m.read32(sd_base(3)), 0);
    }
}
