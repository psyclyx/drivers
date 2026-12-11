//! Per-device behaviour from Linux `sound/usb/quirks.c`
//! (`quirk_flags_table[]`, `snd_usb_init_quirk_flags_table`) and the
//! `QUIRK_FLAG_*` bits of `sound/usb/usbaudio.h`, bit for bit.
//!
//! The whole table is here, in Linux order, so the flags a device gets are
//! the ones Linux gives it. Which flags this crate acts on is listed on
//! [`AudioQuirks`]; the others are carried so a caller (a mixer, a power
//! policy) can act on them.

use pure_hw::flags;

flags! {
    /// `chip->quirk_flags`, bit-compatible with Linux `QUIRK_FLAG_*`.
    ///
    /// Acted on here: `GET_SAMPLE_RATE` (skip the UAC1 rate read-back),
    /// `SKIP_CLOCK_SELECTOR`, `IGNORE_CLOCK_SOURCE`, `CTL_MSG_DELAY*`
    /// (pause after each class request), `IFACE_DELAY`, `SET_IFACE_FIRST`,
    /// `SKIP_IFACE_SETUP`, `IFACE_SKIP_CLOSE`, `ALWAYS_SET_RATE`,
    /// `SWAP_RATES`; `TX_LENGTH` makes `open` refuse the device. The rest are
    /// carried for the caller.
    pub struct AudioQuirks(u64) {
        /// Skip reading back the sample rate.
        GET_SAMPLE_RATE = 0, "QUIRK_FLAG_GET_SAMPLE_RATE";
        /// Share the media device.
        SHARE_MEDIA_DEVICE = 1, "QUIRK_FLAG_SHARE_MEDIA_DEVICE";
        /// Align transfers to the frame size.
        ALIGN_TRANSFER = 2, "QUIRK_FLAG_ALIGN_TRANSFER";
        /// Each packet carries a 4-byte length prefix.
        TX_LENGTH = 3, "QUIRK_FLAG_TX_LENGTH";
        /// Start playback before capture.
        PLAYBACK_FIRST = 4, "QUIRK_FLAG_PLAYBACK_FIRST";
        /// Do not set the clock selector after finding the source.
        SKIP_CLOCK_SELECTOR = 5, "QUIRK_FLAG_SKIP_CLOCK_SELECTOR";
        /// Rates are fixed; an invalid clock source is not an error.
        IGNORE_CLOCK_SOURCE = 6, "QUIRK_FLAG_IGNORE_CLOCK_SOURCE";
        /// USB DSD DAC interface quirk.
        ITF_USB_DSD_DAC = 7, "QUIRK_FLAG_ITF_USB_DSD_DAC";
        /// 20 ms delay after each control message.
        CTL_MSG_DELAY = 8, "QUIRK_FLAG_CTL_MSG_DELAY";
        /// 1 ms delay after each control message.
        CTL_MSG_DELAY_1M = 9, "QUIRK_FLAG_CTL_MSG_DELAY_1M";
        /// 5 ms delay after each control message.
        CTL_MSG_DELAY_5M = 10, "QUIRK_FLAG_CTL_MSG_DELAY_5M";
        /// 50 ms delay after each SET_INTERFACE.
        IFACE_DELAY = 11, "QUIRK_FLAG_IFACE_DELAY";
        /// Validate each rate against VAL_ALT_SETTINGS.
        VALIDATE_RATES = 12, "QUIRK_FLAG_VALIDATE_RATES";
        /// Disable autosuspend.
        DISABLE_AUTOSUSPEND = 13, "QUIRK_FLAG_DISABLE_AUTOSUSPEND";
        /// Ignore mixer control errors.
        IGNORE_CTL_ERROR = 14, "QUIRK_FLAG_IGNORE_CTL_ERROR";
        /// Raw DSD.
        DSD_RAW = 15, "QUIRK_FLAG_DSD_RAW";
        /// Set the altsetting before the rate (as for UAC1).
        SET_IFACE_FIRST = 16, "QUIRK_FLAG_SET_IFACE_FIRST";
        /// Generic implicit feedback.
        GENERIC_IMPLICIT_FB = 17, "QUIRK_FLAG_GENERIC_IMPLICIT_FB";
        /// No implicit feedback.
        SKIP_IMPLICIT_FB = 18, "QUIRK_FLAG_SKIP_IMPLICIT_FB";
        /// Do not reset the interface on close.
        IFACE_SKIP_CLOSE = 19, "QUIRK_FLAG_IFACE_SKIP_CLOSE";
        /// Force an interface reset on (re)open.
        FORCE_IFACE_RESET = 20, "QUIRK_FLAG_FORCE_IFACE_RESET";
        /// Only one fixed rate.
        FIXED_RATE = 21, "QUIRK_FLAG_FIXED_RATE";
        /// Mic volume resolution 16.
        MIC_RES_16 = 22, "QUIRK_FLAG_MIC_RES_16";
        /// Mic volume resolution 384.
        MIC_RES_384 = 23, "QUIRK_FLAG_MIC_RES_384";
        /// Playback minimum volume is mute.
        MIXER_PLAYBACK_MIN_MUTE = 24, "QUIRK_FLAG_MIXER_PLAYBACK_MIN_MUTE";
        /// Capture minimum volume is mute.
        MIXER_CAPTURE_MIN_MUTE = 25, "QUIRK_FLAG_MIXER_CAPTURE_MIN_MUTE";
        /// Skip the interface setup at probe.
        SKIP_IFACE_SETUP = 26, "QUIRK_FLAG_SKIP_IFACE_SETUP";
        /// Linear playback volume.
        MIXER_PLAYBACK_LINEAR_VOL = 27, "QUIRK_FLAG_MIXER_PLAYBACK_LINEAR_VOL";
        /// Linear capture volume.
        MIXER_CAPTURE_LINEAR_VOL = 28, "QUIRK_FLAG_MIXER_CAPTURE_LINEAR_VOL";
        /// Implicit feedback: send silence on empty sync packets.
        IFB_SILENCE_ON_EMPTY = 29, "QUIRK_FLAG_IFB_SILENCE_ON_EMPTY";
        /// GET_CUR of the mixer works.
        MIXER_GET_CUR_OK = 30, "QUIRK_FLAG_MIXER_GET_CUR_OK";
        /// Playback URB fix-up (ASAP scheduling, all URBs).
        PLAYBACK_URB_FIXUP = 31, "QUIRK_FLAG_PLAYBACK_URB_FIXUP";
        /// Always send the rate, even when unchanged.
        ALWAYS_SET_RATE = 32, "QUIRK_FLAG_ALWAYS_SET_RATE";
        /// The device swaps the 44.1/48 kHz rate families.
        SWAP_RATES = 33, "QUIRK_FLAG_SWAP_RATES";
    }
}

/// One `quirk_flags_table[]` entry: `DEVICE_FLG` (`product != 0`),
/// `VENDOR_FLG` (`product == 0`), and the `*_STRING_FLG` forms with a
/// manufacturer or product string that must also match.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QuirkRow {
    /// idVendor.
    pub vendor: u16,
    /// idProduct; 0 matches any product of the vendor.
    pub product: u16,
    /// iManufacturer string that must match exactly, if any.
    pub manufacturer: Option<&'static str>,
    /// iProduct string that must match exactly, if any.
    pub product_name: Option<&'static str>,
    /// Flags.
    pub flags: AudioQuirks,
}

/// Linux `quirk_flags_table[]`, every row in Linux order.
#[rustfmt::skip]
pub const QUIRK_FLAGS_TABLE: &[QuirkRow] = &[
// Generated from Linux sound/usb/quirks.c quirk_flags_table[] (215 rows, Linux order).
    QuirkRow { vendor: 0x05ac, product: 0x110b, manufacturer: Some("JKY Technology"), product_name: None, flags: AudioQuirks::FORCE_IFACE_RESET.with(AudioQuirks::IFACE_DELAY) },
    QuirkRow { vendor: 0x001f, product: 0x0b21, manufacturer: None, product_name: None, flags: AudioQuirks::FORCE_IFACE_RESET.with(AudioQuirks::IFACE_DELAY) },
    QuirkRow { vendor: 0x001f, product: 0x0b23, manufacturer: None, product_name: None, flags: AudioQuirks::FORCE_IFACE_RESET.with(AudioQuirks::IFACE_DELAY) },
    QuirkRow { vendor: 0x0020, product: 0x0b21, manufacturer: None, product_name: None, flags: AudioQuirks::FORCE_IFACE_RESET.with(AudioQuirks::IFACE_DELAY) },
    QuirkRow { vendor: 0x0124, product: 0x0c21, manufacturer: None, product_name: None, flags: AudioQuirks::FORCE_IFACE_RESET.with(AudioQuirks::IFACE_DELAY) },
    QuirkRow { vendor: 0x0124, product: 0x0c36, manufacturer: None, product_name: None, flags: AudioQuirks::FORCE_IFACE_RESET.with(AudioQuirks::IFACE_DELAY) },
    QuirkRow { vendor: 0x03f0, product: 0x0c56, manufacturer: None, product_name: None, flags: AudioQuirks::FIXED_RATE },
    QuirkRow { vendor: 0x03f0, product: 0x654a, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE.with(AudioQuirks::MIC_RES_16) },
    QuirkRow { vendor: 0x041e, product: 0x3000, manufacturer: None, product_name: None, flags: AudioQuirks::IGNORE_CTL_ERROR },
    QuirkRow { vendor: 0x041e, product: 0x324d, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_MIN_MUTE },
    QuirkRow { vendor: 0x041e, product: 0x4080, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x045e, product: 0x083c, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE.with(AudioQuirks::CTL_MSG_DELAY.with(AudioQuirks::DISABLE_AUTOSUSPEND)) },
    QuirkRow { vendor: 0x045e, product: 0x070f, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_MIN_MUTE },
    QuirkRow { vendor: 0x046d, product: 0x0802, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::MIC_RES_384) },
    QuirkRow { vendor: 0x046d, product: 0x0807, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::MIC_RES_384) },
    QuirkRow { vendor: 0x046d, product: 0x0808, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::MIC_RES_384) },
    QuirkRow { vendor: 0x046d, product: 0x0809, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::MIC_RES_384) },
    QuirkRow { vendor: 0x046d, product: 0x0819, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::MIC_RES_384) },
    QuirkRow { vendor: 0x046d, product: 0x081b, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::MIC_RES_384) },
    QuirkRow { vendor: 0x046d, product: 0x081d, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::MIC_RES_384) },
    QuirkRow { vendor: 0x046d, product: 0x0825, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::MIC_RES_384) },
    QuirkRow { vendor: 0x046d, product: 0x0826, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::MIC_RES_384) },
    QuirkRow { vendor: 0x046d, product: 0x084c, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE.with(AudioQuirks::CTL_MSG_DELAY_1M) },
    QuirkRow { vendor: 0x046d, product: 0x08ca, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::MIC_RES_384) },
    QuirkRow { vendor: 0x046d, product: 0x08e5, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x046d, product: 0x094c, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::MIC_RES_384) },
    QuirkRow { vendor: 0x046d, product: 0x0991, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::IGNORE_CTL_ERROR.with(AudioQuirks::MIC_RES_384)) },
    QuirkRow { vendor: 0x046d, product: 0x09a2, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::MIC_RES_384) },
    QuirkRow { vendor: 0x046d, product: 0x09a4, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::IGNORE_CTL_ERROR) },
    QuirkRow { vendor: 0x046d, product: 0x0a8f, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::MIXER_PLAYBACK_MIN_MUTE) },
    QuirkRow { vendor: 0x046d, product: 0x0aba, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_GET_CUR_OK.with(AudioQuirks::MIXER_PLAYBACK_MIN_MUTE) },
    QuirkRow { vendor: 0x0499, product: 0x1506, manufacturer: None, product_name: None, flags: AudioQuirks::GENERIC_IMPLICIT_FB },
    QuirkRow { vendor: 0x0499, product: 0x1509, manufacturer: None, product_name: None, flags: AudioQuirks::GENERIC_IMPLICIT_FB },
    QuirkRow { vendor: 0x0499, product: 0x1516, manufacturer: None, product_name: None, flags: AudioQuirks::GENERIC_IMPLICIT_FB },
    QuirkRow { vendor: 0x0499, product: 0x3108, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x04d8, product: 0xfeea, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x04e8, product: 0xa051, manufacturer: None, product_name: None, flags: AudioQuirks::SKIP_CLOCK_SELECTOR.with(AudioQuirks::CTL_MSG_DELAY_5M) },
    QuirkRow { vendor: 0x0525, product: 0xa4ad, manufacturer: None, product_name: None, flags: AudioQuirks::IFACE_SKIP_CLOSE },
    QuirkRow { vendor: 0x054c, product: 0x0b8c, manufacturer: None, product_name: None, flags: AudioQuirks::SET_IFACE_FIRST },
    QuirkRow { vendor: 0x0556, product: 0x0014, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x0572, product: 0x1b08, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_MIN_MUTE },
    QuirkRow { vendor: 0x0572, product: 0x1b09, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_MIN_MUTE },
    QuirkRow { vendor: 0x05a3, product: 0x9420, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x05a7, product: 0x1020, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x05e1, product: 0x0408, manufacturer: None, product_name: None, flags: AudioQuirks::ALIGN_TRANSFER },
    QuirkRow { vendor: 0x05e1, product: 0x0480, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x05fc, product: 0x0231, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_LINEAR_VOL.with(AudioQuirks::MIXER_CAPTURE_LINEAR_VOL.with(AudioQuirks::GET_SAMPLE_RATE)) },
    QuirkRow { vendor: 0x0624, product: 0x3d3f, manufacturer: None, product_name: None, flags: AudioQuirks::FORCE_IFACE_RESET.with(AudioQuirks::IFACE_DELAY) },
    QuirkRow { vendor: 0x0644, product: 0x8043, manufacturer: None, product_name: None, flags: AudioQuirks::ITF_USB_DSD_DAC.with(AudioQuirks::CTL_MSG_DELAY.with(AudioQuirks::IFACE_DELAY)) },
    QuirkRow { vendor: 0x0644, product: 0x8044, manufacturer: None, product_name: None, flags: AudioQuirks::ITF_USB_DSD_DAC.with(AudioQuirks::CTL_MSG_DELAY.with(AudioQuirks::IFACE_DELAY.with(AudioQuirks::FORCE_IFACE_RESET))) },
    QuirkRow { vendor: 0x0644, product: 0x8047, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY.with(AudioQuirks::IFACE_DELAY.with(AudioQuirks::FORCE_IFACE_RESET)) },
    QuirkRow { vendor: 0x0644, product: 0x804a, manufacturer: None, product_name: None, flags: AudioQuirks::ITF_USB_DSD_DAC.with(AudioQuirks::CTL_MSG_DELAY.with(AudioQuirks::IFACE_DELAY)) },
    QuirkRow { vendor: 0x0644, product: 0x805f, manufacturer: None, product_name: None, flags: AudioQuirks::FORCE_IFACE_RESET },
    QuirkRow { vendor: 0x0644, product: 0x806b, manufacturer: None, product_name: None, flags: AudioQuirks::ITF_USB_DSD_DAC.with(AudioQuirks::CTL_MSG_DELAY.with(AudioQuirks::IFACE_DELAY.with(AudioQuirks::FORCE_IFACE_RESET))) },
    QuirkRow { vendor: 0x0644, product: 0x807d, manufacturer: None, product_name: None, flags: AudioQuirks::ITF_USB_DSD_DAC.with(AudioQuirks::CTL_MSG_DELAY.with(AudioQuirks::IFACE_DELAY.with(AudioQuirks::FORCE_IFACE_RESET))) },
    QuirkRow { vendor: 0x0644, product: 0x806c, manufacturer: None, product_name: None, flags: AudioQuirks::ITF_USB_DSD_DAC.with(AudioQuirks::CTL_MSG_DELAY.with(AudioQuirks::IFACE_DELAY.with(AudioQuirks::FORCE_IFACE_RESET))) },
    QuirkRow { vendor: 0x0661, product: 0x0883, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x0666, product: 0x0880, manufacturer: None, product_name: None, flags: AudioQuirks::FORCE_IFACE_RESET.with(AudioQuirks::IFACE_DELAY.with(AudioQuirks::CTL_MSG_DELAY_5M)) },
    QuirkRow { vendor: 0x06f8, product: 0xb000, manufacturer: None, product_name: None, flags: AudioQuirks::IGNORE_CTL_ERROR },
    QuirkRow { vendor: 0x06f8, product: 0xd002, manufacturer: None, product_name: None, flags: AudioQuirks::IGNORE_CTL_ERROR },
    QuirkRow { vendor: 0x0711, product: 0x5800, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x074d, product: 0x3553, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x0763, product: 0x2030, manufacturer: None, product_name: None, flags: AudioQuirks::GENERIC_IMPLICIT_FB },
    QuirkRow { vendor: 0x0763, product: 0x2031, manufacturer: None, product_name: None, flags: AudioQuirks::GENERIC_IMPLICIT_FB },
    QuirkRow { vendor: 0x0763, product: 0x2080, manufacturer: None, product_name: None, flags: AudioQuirks::GENERIC_IMPLICIT_FB },
    QuirkRow { vendor: 0x0763, product: 0x2081, manufacturer: None, product_name: None, flags: AudioQuirks::GENERIC_IMPLICIT_FB },
    QuirkRow { vendor: 0x0763, product: 0x2084, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE.with(AudioQuirks::DISABLE_AUTOSUSPEND) },
    QuirkRow { vendor: 0x07fd, product: 0x000b, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M },
    QuirkRow { vendor: 0x08bb, product: 0x2702, manufacturer: None, product_name: None, flags: AudioQuirks::IGNORE_CTL_ERROR },
    QuirkRow { vendor: 0x0951, product: 0x16ad, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M },
    QuirkRow { vendor: 0x0a73, product: 0x003a, manufacturer: None, product_name: None, flags: AudioQuirks::ALWAYS_SET_RATE },
    QuirkRow { vendor: 0x0b05, product: 0x1826, manufacturer: None, product_name: None, flags: AudioQuirks::DISABLE_AUTOSUSPEND },
    QuirkRow { vendor: 0x0b05, product: 0x1827, manufacturer: None, product_name: None, flags: AudioQuirks::DISABLE_AUTOSUSPEND },
    QuirkRow { vendor: 0x0b05, product: 0x18a6, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_CAPTURE_MIN_MUTE },
    QuirkRow { vendor: 0x0b0e, product: 0x0349, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M },
    QuirkRow { vendor: 0x0bda, product: 0x498a, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_MIN_MUTE.with(AudioQuirks::MIXER_CAPTURE_MIN_MUTE) },
    QuirkRow { vendor: 0x0bda, product: 0x8808, manufacturer: None, product_name: None, flags: AudioQuirks::FORCE_IFACE_RESET.with(AudioQuirks::IFACE_DELAY) },
    QuirkRow { vendor: 0x0c45, product: 0x6340, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x0c45, product: 0x636b, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x0d8c, product: 0x000c, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_MIN_MUTE },
    QuirkRow { vendor: 0x0d8c, product: 0x0012, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_MIN_MUTE },
    QuirkRow { vendor: 0x0d8c, product: 0x0014, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M.with(AudioQuirks::MIXER_PLAYBACK_MIN_MUTE) },
    QuirkRow { vendor: 0x0d8c, product: 0x0102, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x0db0, product: 0xa073, manufacturer: None, product_name: None, flags: AudioQuirks::SKIP_IFACE_SETUP },
    QuirkRow { vendor: 0x0e0b, product: 0xfa01, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE.with(AudioQuirks::MIXER_PLAYBACK_MIN_MUTE) },
    QuirkRow { vendor: 0x0ecb, product: 0x205c, manufacturer: None, product_name: None, flags: AudioQuirks::FIXED_RATE },
    QuirkRow { vendor: 0x0ecb, product: 0x2125, manufacturer: None, product_name: None, flags: AudioQuirks::FIXED_RATE },
    QuirkRow { vendor: 0x0ecb, product: 0x2069, manufacturer: None, product_name: None, flags: AudioQuirks::FIXED_RATE },
    QuirkRow { vendor: 0x0fd9, product: 0x0008, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x1038, product: 0x1294, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_MIN_MUTE },
    QuirkRow { vendor: 0x1101, product: 0x0003, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x1237, product: 0x17b8, manufacturer: None, product_name: None, flags: AudioQuirks::FORCE_IFACE_RESET.with(AudioQuirks::IFACE_DELAY) },
    QuirkRow { vendor: 0x12d1, product: 0x3a07, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_MIN_MUTE.with(AudioQuirks::MIXER_CAPTURE_MIN_MUTE.with(AudioQuirks::FORCE_IFACE_RESET.with(AudioQuirks::IFACE_DELAY))) },
    QuirkRow { vendor: 0x1224, product: 0x2a25, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE.with(AudioQuirks::MIC_RES_16) },
    QuirkRow { vendor: 0x1395, product: 0x740a, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x1397, product: 0x0507, manufacturer: None, product_name: None, flags: AudioQuirks::PLAYBACK_FIRST.with(AudioQuirks::GENERIC_IMPLICIT_FB) },
    QuirkRow { vendor: 0x1397, product: 0x0508, manufacturer: None, product_name: None, flags: AudioQuirks::PLAYBACK_FIRST.with(AudioQuirks::GENERIC_IMPLICIT_FB) },
    QuirkRow { vendor: 0x1397, product: 0x0509, manufacturer: None, product_name: None, flags: AudioQuirks::PLAYBACK_FIRST.with(AudioQuirks::GENERIC_IMPLICIT_FB) },
    QuirkRow { vendor: 0x1397, product: 0x050c, manufacturer: None, product_name: None, flags: AudioQuirks::IFB_SILENCE_ON_EMPTY },
    QuirkRow { vendor: 0x1397, product: 0x0510, manufacturer: None, product_name: None, flags: AudioQuirks::PLAYBACK_FIRST.with(AudioQuirks::GENERIC_IMPLICIT_FB) },
    QuirkRow { vendor: 0x13e5, product: 0x0001, manufacturer: None, product_name: None, flags: AudioQuirks::IGNORE_CTL_ERROR },
    QuirkRow { vendor: 0x152a, product: 0x85dd, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW.with(AudioQuirks::DISABLE_AUTOSUSPEND.with(AudioQuirks::SKIP_IFACE_SETUP)) },
    QuirkRow { vendor: 0x152a, product: 0x880a, manufacturer: None, product_name: None, flags: AudioQuirks::NONE },
    QuirkRow { vendor: 0x1532, product: 0x055e, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_MIN_MUTE },
    QuirkRow { vendor: 0x154e, product: 0x1002, manufacturer: None, product_name: None, flags: AudioQuirks::ITF_USB_DSD_DAC.with(AudioQuirks::CTL_MSG_DELAY) },
    QuirkRow { vendor: 0x154e, product: 0x1003, manufacturer: None, product_name: None, flags: AudioQuirks::ITF_USB_DSD_DAC.with(AudioQuirks::CTL_MSG_DELAY) },
    QuirkRow { vendor: 0x154e, product: 0x3005, manufacturer: None, product_name: None, flags: AudioQuirks::ITF_USB_DSD_DAC.with(AudioQuirks::CTL_MSG_DELAY) },
    QuirkRow { vendor: 0x154e, product: 0x3006, manufacturer: None, product_name: None, flags: AudioQuirks::ITF_USB_DSD_DAC.with(AudioQuirks::CTL_MSG_DELAY) },
    QuirkRow { vendor: 0x154e, product: 0x300b, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x154e, product: 0x500e, manufacturer: None, product_name: None, flags: AudioQuirks::IGNORE_CLOCK_SOURCE },
    QuirkRow { vendor: 0x1686, product: 0x00dd, manufacturer: None, product_name: None, flags: AudioQuirks::TX_LENGTH.with(AudioQuirks::CTL_MSG_DELAY_1M) },
    QuirkRow { vendor: 0x16d0, product: 0x0ab1, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x16d0, product: 0xeca1, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x17aa, product: 0x1046, manufacturer: None, product_name: None, flags: AudioQuirks::DISABLE_AUTOSUSPEND },
    QuirkRow { vendor: 0x17aa, product: 0x104d, manufacturer: None, product_name: None, flags: AudioQuirks::DISABLE_AUTOSUSPEND },
    QuirkRow { vendor: 0x17ef, product: 0x3083, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x1852, product: 0x5062, manufacturer: None, product_name: None, flags: AudioQuirks::ITF_USB_DSD_DAC.with(AudioQuirks::CTL_MSG_DELAY) },
    QuirkRow { vendor: 0x1852, product: 0x5065, manufacturer: None, product_name: None, flags: AudioQuirks::ITF_USB_DSD_DAC.with(AudioQuirks::CTL_MSG_DELAY) },
    QuirkRow { vendor: 0x1901, product: 0x0191, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x194f, product: 0x0301, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x19f7, product: 0x0003, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_MIN_MUTE },
    QuirkRow { vendor: 0x19f7, product: 0x0035, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x1bcf, product: 0x2281, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE.with(AudioQuirks::MIC_RES_16) },
    QuirkRow { vendor: 0x1bcf, product: 0x2283, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE.with(AudioQuirks::MIC_RES_16) },
    QuirkRow { vendor: 0x1e0b, product: 0xd01e, manufacturer: None, product_name: None, flags: AudioQuirks::PLAYBACK_URB_FIXUP },
    QuirkRow { vendor: 0x1ff7, product: 0x0f81, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x2040, product: 0x7200, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x2040, product: 0x7201, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x2040, product: 0x7210, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x2040, product: 0x7211, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x2040, product: 0x7213, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x2040, product: 0x7217, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x2040, product: 0x721b, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x2040, product: 0x721e, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x2040, product: 0x721f, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x2040, product: 0x7240, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x2040, product: 0x7260, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x2040, product: 0x7270, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x2040, product: 0x7280, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x2040, product: 0x7281, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x20b1, product: 0x2009, manufacturer: None, product_name: None, flags: AudioQuirks::SKIP_IMPLICIT_FB.with(AudioQuirks::DSD_RAW) },
    QuirkRow { vendor: 0x2040, product: 0x8200, manufacturer: None, product_name: None, flags: AudioQuirks::SHARE_MEDIA_DEVICE.with(AudioQuirks::ALIGN_TRANSFER) },
    QuirkRow { vendor: 0x21b4, product: 0x0081, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x21b4, product: 0x0230, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x21b4, product: 0x0232, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x22e8, product: 0xca10, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x2522, product: 0x0007, manufacturer: None, product_name: None, flags: AudioQuirks::SET_IFACE_FIRST },
    QuirkRow { vendor: 0x25aa, product: 0x600b, manufacturer: None, product_name: None, flags: AudioQuirks::FORCE_IFACE_RESET.with(AudioQuirks::IFACE_DELAY) },
    QuirkRow { vendor: 0x262a, product: 0x9302, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x2772, product: 0x0502, manufacturer: None, product_name: None, flags: AudioQuirks::NONE },
    QuirkRow { vendor: 0x2912, product: 0x30c8, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x2a70, product: 0x1881, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_MIN_MUTE.with(AudioQuirks::MIXER_CAPTURE_MIN_MUTE) },
    QuirkRow { vendor: 0x2b53, product: 0x0023, manufacturer: None, product_name: None, flags: AudioQuirks::GENERIC_IMPLICIT_FB },
    QuirkRow { vendor: 0x2b53, product: 0x0024, manufacturer: None, product_name: None, flags: AudioQuirks::GENERIC_IMPLICIT_FB },
    QuirkRow { vendor: 0x2b53, product: 0x0031, manufacturer: None, product_name: None, flags: AudioQuirks::GENERIC_IMPLICIT_FB },
    QuirkRow { vendor: 0x2b73, product: 0x0047, manufacturer: None, product_name: None, flags: AudioQuirks::PLAYBACK_FIRST.with(AudioQuirks::GENERIC_IMPLICIT_FB) },
    QuirkRow { vendor: 0x2bdf, product: 0x0280, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M },
    QuirkRow { vendor: 0x2d95, product: 0x8011, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M },
    QuirkRow { vendor: 0x2d95, product: 0x8021, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M },
    QuirkRow { vendor: 0x2d99, product: 0x0026, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_MIN_MUTE },
    QuirkRow { vendor: 0x2fc6, product: 0xf06b, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY },
    QuirkRow { vendor: 0x2fc6, product: 0xf0b5, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M },
    QuirkRow { vendor: 0x2fc6, product: 0xf0b7, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M },
    QuirkRow { vendor: 0x30be, product: 0x0101, manufacturer: None, product_name: None, flags: AudioQuirks::IGNORE_CTL_ERROR },
    QuirkRow { vendor: 0x3255, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::ITF_USB_DSD_DAC.with(AudioQuirks::CTL_MSG_DELAY) },
    QuirkRow { vendor: 0x32bb, product: 0x0004, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x3302, product: 0x17c2, manufacturer: None, product_name: None, flags: AudioQuirks::FORCE_IFACE_RESET.with(AudioQuirks::IFACE_DELAY) },
    QuirkRow { vendor: 0x3302, product: 0x39c3, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x339b, product: 0x3a07, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_MIN_MUTE },
    QuirkRow { vendor: 0x3443, product: 0x930d, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE.with(AudioQuirks::MIC_RES_16) },
    QuirkRow { vendor: 0x35d8, product: 0x011d, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x36f9, product: 0xc009, manufacturer: None, product_name: None, flags: AudioQuirks::FORCE_IFACE_RESET.with(AudioQuirks::IFACE_DELAY) },
    QuirkRow { vendor: 0x3703, product: 0x2000, manufacturer: None, product_name: None, flags: AudioQuirks::SWAP_RATES },
    QuirkRow { vendor: 0x3c20, product: 0x3d21, manufacturer: None, product_name: None, flags: AudioQuirks::FORCE_IFACE_RESET.with(AudioQuirks::IFACE_DELAY) },
    QuirkRow { vendor: 0x413c, product: 0xa506, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x534d, product: 0x0021, manufacturer: None, product_name: None, flags: AudioQuirks::ALIGN_TRANSFER },
    QuirkRow { vendor: 0x534d, product: 0x2109, manufacturer: None, product_name: None, flags: AudioQuirks::ALIGN_TRANSFER },
    QuirkRow { vendor: 0x84ef, product: 0x002a, manufacturer: None, product_name: None, flags: AudioQuirks::GENERIC_IMPLICIT_FB },
    QuirkRow { vendor: 0x84ef, product: 0x0082, manufacturer: None, product_name: None, flags: AudioQuirks::MIXER_PLAYBACK_LINEAR_VOL.with(AudioQuirks::MIXER_CAPTURE_LINEAR_VOL) },
    QuirkRow { vendor: 0x1235, product: 0x0000, manufacturer: Some("MV-SILICON"), product_name: None, flags: AudioQuirks::NONE },
    QuirkRow { vendor: 0x045e, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x046d, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY_1M },
    QuirkRow { vendor: 0x047f, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE.with(AudioQuirks::CTL_MSG_DELAY) },
    QuirkRow { vendor: 0x0644, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY.with(AudioQuirks::IFACE_DELAY) },
    QuirkRow { vendor: 0x07fd, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::VALIDATE_RATES },
    QuirkRow { vendor: 0x1235, product: 0x8006, manufacturer: None, product_name: None, flags: AudioQuirks::NONE },
    QuirkRow { vendor: 0x1235, product: 0x800a, manufacturer: None, product_name: None, flags: AudioQuirks::NONE },
    QuirkRow { vendor: 0x1235, product: 0x800c, manufacturer: None, product_name: None, flags: AudioQuirks::NONE },
    QuirkRow { vendor: 0x1235, product: 0x8016, manufacturer: None, product_name: None, flags: AudioQuirks::NONE },
    QuirkRow { vendor: 0x1235, product: 0x801c, manufacturer: None, product_name: None, flags: AudioQuirks::NONE },
    QuirkRow { vendor: 0x1235, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::SKIP_CLOCK_SELECTOR.with(AudioQuirks::SKIP_IFACE_SETUP) },
    QuirkRow { vendor: 0x1511, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x152a, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x18d1, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x1de7, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::GET_SAMPLE_RATE },
    QuirkRow { vendor: 0x20b1, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x21ed, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x22d9, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x23ba, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::CTL_MSG_DELAY.with(AudioQuirks::IFACE_DELAY.with(AudioQuirks::DSD_RAW)) },
    QuirkRow { vendor: 0x25ce, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x2622, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x2708, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::IGNORE_CTL_ERROR },
    QuirkRow { vendor: 0x2772, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x278b, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x292b, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x2972, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x2ab6, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x2afd, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x2d87, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x2fc6, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x3336, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x3353, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x35f4, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0x3842, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
    QuirkRow { vendor: 0xc502, product: 0x0000, manufacturer: None, product_name: None, flags: AudioQuirks::DSD_RAW },
];

/// `snd_usb_init_quirk_flags_table`: the flags of the first row matching
/// `(vendor, product)` (or the vendor alone for a vendor row) whose
/// string conditions hold. A missing string compares as `""` as in Linux.
#[must_use]
pub fn quirk_flags(
    vendor: u16,
    product: u16,
    manufacturer: Option<&str>,
    product_name: Option<&str>,
) -> AudioQuirks {
    for r in QUIRK_FLAGS_TABLE {
        if r.vendor != vendor || (r.product != 0 && r.product != product) {
            continue;
        }
        if let Some(m) = r.manufacturer
            && m != manufacturer.unwrap_or("")
        {
            continue;
        }
        if let Some(p) = r.product_name
            && p != product_name.unwrap_or("")
        {
            continue;
        }
        return r.flags;
    }
    AudioQuirks::NONE
}

/// The pause after each class control message (`snd_usb_ctl_msg_quirk`):
/// 20 ms, 1 ms or 5 ms by flag, in microseconds; 0 for none.
#[must_use]
pub const fn ctl_msg_delay_us(q: AudioQuirks) -> u32 {
    if q.contains(AudioQuirks::CTL_MSG_DELAY) {
        20_000
    } else if q.contains(AudioQuirks::CTL_MSG_DELAY_1M) {
        1_000
    } else if q.contains(AudioQuirks::CTL_MSG_DELAY_5M) {
        5_000
    } else {
        0
    }
}

/// `swap_base_rate` (`QUIRK_FLAG_SWAP_RATES`): the partner rate in the
/// other base-rate family.
#[must_use]
pub const fn swap_base_rate(rate: u32) -> u32 {
    match rate {
        44100 => 48000,
        48000 => 44100,
        88200 => 96000,
        96000 => 88200,
        176_400 => 192_000,
        192_000 => 176_400,
        r => r,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lookups() {
        assert_eq!(QUIRK_FLAGS_TABLE.len(), 215);
        assert_eq!(
            quirk_flags(0x041e, 0x4080, None, None),
            AudioQuirks::GET_SAMPLE_RATE
        );
        // String rows need the string.
        assert_eq!(quirk_flags(0x05ac, 0x110b, None, None), AudioQuirks::NONE);
        assert!(
            quirk_flags(0x05ac, 0x110b, Some("JKY Technology"), None)
                .contains(AudioQuirks::IFACE_DELAY)
        );
        // MV-SILICON stops matching for Focusrite's VID with flags 0.
        assert_eq!(
            quirk_flags(0x1235, 0x9999, Some("MV-SILICON"), None),
            AudioQuirks::NONE
        );
        // QEMU's usb-audio has no row.
        assert_eq!(quirk_flags(0x46f4, 0x0002, None, None), AudioQuirks::NONE);
        assert_eq!(swap_base_rate(44100), 48000);
        assert_eq!(swap_base_rate(32000), 32000);
        assert_eq!(ctl_msg_delay_us(AudioQuirks::CTL_MSG_DELAY_1M), 1000);
        // Linux's bit numbers.
        assert_eq!(AudioQuirks::SWAP_RATES.0, 1 << 33);
        assert_eq!(AudioQuirks::SKIP_IFACE_SETUP.0, 1 << 26);
    }
}
