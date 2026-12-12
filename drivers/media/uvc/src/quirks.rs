//! Per-device behaviour from Linux: the `UVC_QUIRK_*` bits
//! (`uvcvideo.h`), the whole `uvc_ids[]` table (`uvc_driver.c`, every row
//! in Linux order) with `usb_match_one_id`'s matching, and the per-device
//! control tables (`uvc_ctrl_fixup_flags`, `uvc_ctrl_prune_entity`) and the
//! Elgato Cam Link 4K probe fix-up, all resolved once at attach.

use hw::flags;

use crate::controls::ControlFlags;
use crate::wire::request::ct;
use crate::wire::{CLASS_VENDOR_SPEC, CLASS_VIDEO};

flags! {
    /// `dev->quirks`, bit-compatible with Linux `UVC_QUIRK_*`.
    ///
    /// Acted on here: `PROBE_MINMAX`, `PROBE_EXTRAFIELDS`, `PROBE_DEF`,
    /// `FIX_BANDWIDTH` (probe negotiation); `STREAM_NO_FID`,
    /// `MJPEG_NO_EOF` (reassembly); `RESTRICT_FRAME_RATE`, `FORCE_Y8`
    /// (descriptor parsing);
    /// `STATUS_INTERVAL` (the status endpoint's interval, reported);
    /// `WAKE_AUTOSUSPEND` (the altsetting toggle at stream start);
    /// `BUILTIN_ISIGHT` (no status endpoint; the iSight's proprietary
    /// payload is refused). The rest are carried for the caller (V4L2
    /// input selection for `IGNORE_SELECTOR_UNIT`, power management,
    /// metadata, timestamps, `FORCE_BPP`, `RESTORE_CTRLS_ON_INIT`).
    pub struct UvcQuirks(u32) {
        /// HS interrupt endpoint `bInterval` given in frames, not as an exponent.
        STATUS_INTERVAL = 0, "UVC_QUIRK_STATUS_INTERVAL";
        /// GET_MIN/GET_MAX on the probe control are broken: skip them.
        PROBE_MINMAX = 1, "UVC_QUIRK_PROBE_MINMAX";
        /// Fill dwMaxVideoFrameSize in the probe SET_CUR.
        PROBE_EXTRAFIELDS = 2, "UVC_QUIRK_PROBE_EXTRAFIELDS";
        /// Apple built-in iSight (proprietary payload, no status endpoint).
        BUILTIN_ISIGHT = 3, "UVC_QUIRK_BUILTIN_ISIGHT";
        /// The device does not toggle FID: use EOF to find frame ends.
        STREAM_NO_FID = 4, "UVC_QUIRK_STREAM_NO_FID";
        /// Ignore selector units in the chain.
        IGNORE_SELECTOR_UNIT = 5, "UVC_QUIRK_IGNORE_SELECTOR_UNIT";
        /// Estimate the bandwidth of uncompressed formats instead of trusting the device.
        FIX_BANDWIDTH = 7, "UVC_QUIRK_FIX_BANDWIDTH";
        /// GET_DEF on the probe control is broken: skip it.
        PROBE_DEF = 8, "UVC_QUIRK_PROBE_DEF";
        /// Only the default frame interval works.
        RESTRICT_FRAME_RATE = 9, "UVC_QUIRK_RESTRICT_FRAME_RATE";
        /// Restore control values when streaming starts.
        RESTORE_CTRLS_ON_INIT = 10, "UVC_QUIRK_RESTORE_CTRLS_ON_INIT";
        /// YUYV is really 8-bit greyscale of twice the width.
        FORCE_Y8 = 11, "UVC_QUIRK_FORCE_Y8";
        /// Recompute bpp from the pixel format.
        FORCE_BPP = 12, "UVC_QUIRK_FORCE_BPP";
        /// Toggle the altsetting before streaming to wake from autosuspend.
        WAKE_AUTOSUSPEND = 13, "UVC_QUIRK_WAKE_AUTOSUSPEND";
        /// Clear the USB core's RESET_RESUME quirk.
        NO_RESET_RESUME = 14, "UVC_QUIRK_NO_RESET_RESUME";
        /// Never autosuspend.
        DISABLE_AUTOSUSPEND = 15, "UVC_QUIRK_DISABLE_AUTOSUSPEND";
        /// The device SOF is unreliable: use the host's for clock recovery.
        INVALID_DEVICE_SOF = 16, "UVC_QUIRK_INVALID_DEVICE_SOF";
        /// MJPEG frames may lack EOF: a JPEG SOI starts a new frame.
        MJPEG_NO_EOF = 17, "UVC_QUIRK_MJPEG_NO_EOF";
        /// Microsoft XU metadata.
        MSXU_META = 18, "UVC_QUIRK_MSXU_META";
    }
}

/// What a `uvc_ids[]` row's `driver_info` says (`struct uvc_device_info`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct DeviceInfo {
    /// `quirks`.
    pub quirks: UvcQuirks,
    /// `meta_format == V4L2_META_FMT_D4XX` (Intel RealSense metadata).
    pub meta_d4xx: bool,
    /// `uvc_version`: overrides the header's `bcdUVC` when non-zero
    /// ("Forcing UVC version").
    pub uvc_version: u16,
}

impl DeviceInfo {
    /// `uvc_quirk_none`.
    pub const NONE: Self = Self {
        quirks: UvcQuirks::NONE,
        meta_d4xx: false,
        uvc_version: 0,
    };
}

/// How a row matches (`match_flags`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Match {
    /// `USB_DEVICE_ID_MATCH_DEVICE` (+ `_DEV_HI`) `| _INT_INFO`.
    Device {
        /// `idVendor`.
        vendor: u16,
        /// `idProduct`.
        product: u16,
        /// `bcdDevice_hi`: the row applies to `bcdDevice <= hi`.
        bcd_hi: Option<u16>,
    },
    /// `USB_INTERFACE_INFO` only (the generic class rows).
    Interface,
}

/// One `uvc_ids[]` row.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct IdRow {
    /// The comment above the row in `uvc_driver.c`.
    pub name: &'static str,
    /// Device match.
    pub matches: Match,
    /// `bInterfaceClass`.
    pub class: u8,
    /// `bInterfaceSubClass`.
    pub sub_class: u8,
    /// `bInterfaceProtocol`.
    pub protocol: u8,
    /// `driver_info`.
    pub info: DeviceInfo,
}

impl IdRow {
    #[allow(clippy::too_many_arguments, clippy::fn_params_excessive_bools)]
    const fn device(
        name: &'static str,
        vendor: u16,
        product: u16,
        bcd_hi: Option<u16>,
        class: u8,
        sub_class: u8,
        protocol: u8,
        quirks: UvcQuirks,
        meta_d4xx: bool,
        uvc_version: u16,
    ) -> Self {
        Self {
            name,
            matches: Match::Device {
                vendor,
                product,
                bcd_hi,
            },
            class,
            sub_class,
            protocol,
            info: DeviceInfo {
                quirks,
                meta_d4xx,
                uvc_version,
            },
        }
    }
    const fn generic(name: &'static str, protocol: u8) -> Self {
        Self {
            name,
            matches: Match::Interface,
            class: CLASS_VIDEO,
            sub_class: 1,
            protocol,
            info: DeviceInfo::NONE,
        }
    }

    /// `usb_match_one_id` for this row.
    #[must_use]
    pub const fn matches(&self, id: &UsbIds) -> bool {
        if let Match::Device {
            vendor,
            product,
            bcd_hi,
        } = self.matches
        {
            if vendor != id.vendor || product != id.product {
                return false;
            }
            if let Some(hi) = bcd_hi
                && id.bcd_device > hi
            {
                return false;
            }
        }
        self.class == id.class && self.sub_class == id.sub_class && self.protocol == id.protocol
    }
}

/// What `uvc_ids[]` is matched on: the device's ids and the VideoControl
/// interface's class triple.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct UsbIds {
    /// `idVendor`.
    pub vendor: u16,
    /// `idProduct`.
    pub product: u16,
    /// `bcdDevice`.
    pub bcd_device: u16,
    /// `bInterfaceClass`.
    pub class: u8,
    /// `bInterfaceSubClass`.
    pub sub_class: u8,
    /// `bInterfaceProtocol`.
    pub protocol: u8,
}

type Q = UvcQuirks;

/// `uvc_ids[]`: all rows, in Linux order (84 device rows, then the two
/// generic class rows). Generated from `drivers/media/usb/uvc/uvc_driver.c`.
pub const UVC_IDS: &[IdRow] = &[
    IdRow::device(
        "HP Webcam HD 2300",
        0x03f0,
        0xe207,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::STREAM_NO_FID,
        false,
        0,
    ),
    IdRow::device(
        "Quanta ACER HD User Facing",
        0x0408,
        0x4033,
        None,
        CLASS_VIDEO,
        1,
        1,
        Q::NONE,
        false,
        0x010a,
    ),
    IdRow::device(
        "Quanta ACER HD User Facing",
        0x0408,
        0x4035,
        None,
        CLASS_VIDEO,
        1,
        1,
        Q::NONE,
        false,
        0x010a,
    ),
    IdRow::device(
        "LogiLink Wireless Webcam",
        0x0416,
        0xa91a,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX,
        false,
        0,
    ),
    IdRow::device(
        "Genius eFace 2025",
        0x0458,
        0x706e,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX,
        false,
        0,
    ),
    IdRow::device(
        "Microsoft Lifecam NX-6000",
        0x045e,
        0x00f8,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX,
        false,
        0,
    ),
    IdRow::device(
        "Microsoft Lifecam NX-3000",
        0x045e,
        0x0721,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_DEF,
        false,
        0,
    ),
    IdRow::device(
        "Microsoft Lifecam VX-7000",
        0x045e,
        0x0723,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX,
        false,
        0,
    ),
    IdRow::device(
        "Logitech, Webcam C910",
        0x046d,
        0x0821,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::WAKE_AUTOSUSPEND,
        false,
        0,
    ),
    IdRow::device(
        "Logitech, Webcam B910",
        0x046d,
        0x0823,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::WAKE_AUTOSUSPEND,
        false,
        0,
    ),
    IdRow::device(
        "Logitech Quickcam Fusion",
        0x046d,
        0x08c1,
        None,
        CLASS_VENDOR_SPEC,
        1,
        0,
        Q::NONE,
        false,
        0,
    ),
    IdRow::device(
        "Logitech Quickcam Orbit MP",
        0x046d,
        0x08c2,
        None,
        CLASS_VENDOR_SPEC,
        1,
        0,
        Q::NONE,
        false,
        0,
    ),
    IdRow::device(
        "Logitech Quickcam Pro for Notebook",
        0x046d,
        0x08c3,
        None,
        CLASS_VENDOR_SPEC,
        1,
        0,
        Q::NONE,
        false,
        0,
    ),
    IdRow::device(
        "Logitech Quickcam Pro 5000",
        0x046d,
        0x08c5,
        None,
        CLASS_VENDOR_SPEC,
        1,
        0,
        Q::NONE,
        false,
        0,
    ),
    IdRow::device(
        "Logitech Quickcam OEM Dell Notebook",
        0x046d,
        0x08c6,
        None,
        CLASS_VENDOR_SPEC,
        1,
        0,
        Q::NONE,
        false,
        0,
    ),
    IdRow::device(
        "Logitech Quickcam OEM Cisco VT Camera II",
        0x046d,
        0x08c7,
        None,
        CLASS_VENDOR_SPEC,
        1,
        0,
        Q::NONE,
        false,
        0,
    ),
    IdRow::device(
        "Logitech HD Pro Webcam C920",
        0x046d,
        0x082d,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::RESTORE_CTRLS_ON_INIT.with(Q::INVALID_DEVICE_SOF),
        false,
        0,
    ),
    IdRow::device(
        "Logitech HD Pro Webcam C925e",
        0x046d,
        0x085b,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::INVALID_DEVICE_SOF,
        false,
        0,
    ),
    IdRow::device(
        "Logitech HD Pro Webcam C922",
        0x046d,
        0x085c,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::INVALID_DEVICE_SOF,
        false,
        0,
    ),
    IdRow::device(
        "Logitech Rally Bar Huddle",
        0x046d,
        0x087c,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::NO_RESET_RESUME,
        false,
        0,
    ),
    IdRow::device(
        "Logitech Rally Bar",
        0x046d,
        0x089b,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::NO_RESET_RESUME,
        false,
        0,
    ),
    IdRow::device(
        "Logitech Rally Bar Mini",
        0x046d,
        0x08d3,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::NO_RESET_RESUME,
        false,
        0,
    ),
    IdRow::device(
        "Chicony CNF7129 (Asus EEE 100HE)",
        0x04f2,
        0xb071,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::RESTRICT_FRAME_RATE,
        false,
        0,
    ),
    IdRow::device(
        "Alcor Micro AU3820 (Future Boy PC USB Webcam)",
        0x058f,
        0x3820,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX,
        false,
        0,
    ),
    IdRow::device(
        "Dell XPS m1530",
        0x05a9,
        0x2640,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_DEF,
        false,
        0,
    ),
    IdRow::device(
        "Dell SP2008WFP Monitor",
        0x05a9,
        0x2641,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_DEF,
        false,
        0,
    ),
    IdRow::device(
        "Dell Alienware X51",
        0x05a9,
        0x2643,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_DEF,
        false,
        0,
    ),
    IdRow::device(
        "Dell Studio Hybrid 140g (OmniVision webcam)",
        0x05a9,
        0x264a,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_DEF,
        false,
        0,
    ),
    IdRow::device(
        "Dell XPS M1330 (OmniVision OV7670 webcam)",
        0x05a9,
        0x7670,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_DEF,
        false,
        0,
    ),
    IdRow::device(
        "Apple Built-In iSight",
        0x05ac,
        0x8501,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX.with(Q::BUILTIN_ISIGHT),
        false,
        0,
    ),
    IdRow::device(
        "Apple FaceTime HD Camera (Built-In)",
        0x05ac,
        0x8514,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_DEF,
        false,
        0,
    ),
    IdRow::device(
        "Apple Built-In iSight via iBridge",
        0x05ac,
        0x8600,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_DEF,
        false,
        0,
    ),
    IdRow::device(
        "Foxlink (\"HP Webcam\" on HP Mini 5103)",
        0x05c8,
        0x0403,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::FIX_BANDWIDTH,
        false,
        0,
    ),
    IdRow::device(
        "Genesys Logic USB 2.0 PC Camera",
        0x05e3,
        0x0505,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::STREAM_NO_FID,
        false,
        0,
    ),
    IdRow::device(
        "Hercules Classic Silver",
        0x06f8,
        0x300c,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::FIX_BANDWIDTH,
        false,
        0,
    ),
    IdRow::device(
        "Avermedia GC515",
        0x07ca,
        0x1515,
        None,
        CLASS_VIDEO,
        1,
        1,
        Q::NONE,
        false,
        0x0110,
    ),
    IdRow::device(
        "AVerMedia Live Gamer HD 2 capture card",
        0x07ca,
        0x1570,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::DISABLE_AUTOSUSPEND,
        false,
        0,
    ),
    IdRow::device(
        "ViMicro Vega",
        0x0ac8,
        0x332d,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::FIX_BANDWIDTH,
        false,
        0,
    ),
    IdRow::device(
        "ViMicro - Minoru3D",
        0x0ac8,
        0x3410,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::FIX_BANDWIDTH,
        false,
        0,
    ),
    IdRow::device(
        "ViMicro Venus - Minoru3D",
        0x0ac8,
        0x3420,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::FIX_BANDWIDTH,
        false,
        0,
    ),
    IdRow::device(
        "Ophir Optronics - SPCAM 620U",
        0x0bd3,
        0x0555,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX,
        false,
        0,
    ),
    IdRow::device(
        "Sonix Technology Co. Ltd. - 292A IPC AR0330",
        0x0c45,
        0x6366,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::MJPEG_NO_EOF,
        false,
        0,
    ),
    IdRow::device(
        "MT6227",
        0x0e8d,
        0x0004,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX.with(Q::PROBE_DEF),
        false,
        0,
    ),
    IdRow::device(
        "IMC Networks (Medion Akoya)",
        0x13d3,
        0x5103,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::STREAM_NO_FID,
        false,
        0,
    ),
    IdRow::device(
        "JMicron USB2.0 XGA WebCam",
        0x152d,
        0x0310,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX,
        false,
        0,
    ),
    IdRow::device(
        "Kurokesu C1 PRO",
        0x16d0,
        0x0ed1,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::MJPEG_NO_EOF,
        false,
        0,
    ),
    IdRow::device(
        "Syntek (HP Spartan)",
        0x174f,
        0x5212,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::STREAM_NO_FID,
        false,
        0,
    ),
    IdRow::device(
        "Syntek (Samsung Q310)",
        0x174f,
        0x5931,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::STREAM_NO_FID,
        false,
        0,
    ),
    IdRow::device(
        "Syntek (Packard Bell EasyNote MX52",
        0x174f,
        0x8a12,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::STREAM_NO_FID,
        false,
        0,
    ),
    IdRow::device(
        "Syntek (Asus F9SG)",
        0x174f,
        0x8a31,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::STREAM_NO_FID,
        false,
        0,
    ),
    IdRow::device(
        "Syntek (Asus U3S)",
        0x174f,
        0x8a33,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::STREAM_NO_FID,
        false,
        0,
    ),
    IdRow::device(
        "Syntek (JAOtech Smart Terminal)",
        0x174f,
        0x8a34,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::STREAM_NO_FID,
        false,
        0,
    ),
    IdRow::device(
        "Miricle 307K",
        0x17dc,
        0x0202,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::STREAM_NO_FID,
        false,
        0,
    ),
    IdRow::device(
        "Lenovo Thinkpad SL400/SL500",
        0x17ef,
        0x480b,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::STREAM_NO_FID,
        false,
        0,
    ),
    IdRow::device(
        "Aveo Technology USB 2.0 Camera",
        0x1871,
        0x0306,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX.with(Q::PROBE_EXTRAFIELDS),
        false,
        0,
    ),
    IdRow::device(
        "Aveo Technology USB 2.0 Camera (Tasco USB Microscope)",
        0x1871,
        0x0516,
        None,
        CLASS_VENDOR_SPEC,
        1,
        0,
        Q::NONE,
        false,
        0,
    ),
    IdRow::device(
        "Ecamm Pico iMage",
        0x18cd,
        0xcafe,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_EXTRAFIELDS,
        false,
        0,
    ),
    IdRow::device(
        "Manta MM-353 Plako",
        0x18ec,
        0x3188,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX,
        false,
        0,
    ),
    IdRow::device(
        "FSC WebCam V30S",
        0x18ec,
        0x3288,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX,
        false,
        0,
    ),
    IdRow::device(
        "Arkmicro unbranded",
        0x18ec,
        0x3290,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_DEF,
        false,
        0,
    ),
    IdRow::device(
        "The Imaging Source USB CCD cameras",
        0x199e,
        0x8102,
        None,
        CLASS_VENDOR_SPEC,
        1,
        0,
        Q::NONE,
        false,
        0,
    ),
    IdRow::device(
        "Bodelin ProScopeHR",
        0x19ab,
        0x1000,
        Some(0x0126),
        CLASS_VIDEO,
        1,
        0,
        Q::STATUS_INTERVAL,
        false,
        0,
    ),
    IdRow::device(
        "MSI StarCam 370i",
        0x1b3b,
        0x2951,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX,
        false,
        0,
    ),
    IdRow::device(
        "Generalplus Technology Inc. 808 Camera",
        0x1b3f,
        0x2002,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX,
        false,
        0,
    ),
    IdRow::device(
        "Shenzhen Aoni Electronic Co.,Ltd 2K FHD camera",
        0x1bcf,
        0x0b40,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::NONE,
        false,
        0x010a,
    ),
    IdRow::device(
        "SiGma Micro USB Web Camera",
        0x1c4f,
        0x3000,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX.with(Q::IGNORE_SELECTOR_UNIT),
        false,
        0,
    ),
    IdRow::device(
        "Actions Microelectronics Co. Display capture-UVC05",
        0x1de1,
        0xf105,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::DISABLE_AUTOSUSPEND,
        false,
        0,
    ),
    IdRow::device(
        "NXP Semiconductors IR VIDEO",
        0x1fc9,
        0x009b,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::PROBE_MINMAX,
        false,
        0,
    ),
    IdRow::device(
        "Oculus VR Positional Tracker DK2",
        0x2833,
        0x0201,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::FORCE_Y8,
        false,
        0,
    ),
    IdRow::device(
        "Oculus VR Rift Sensor",
        0x2833,
        0x0211,
        None,
        CLASS_VENDOR_SPEC,
        1,
        0,
        Q::FORCE_Y8,
        false,
        0,
    ),
    IdRow::device(
        "GEO Semiconductor GC6500",
        0x29fe,
        0x4d53,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::FORCE_BPP,
        false,
        0,
    ),
    IdRow::device(
        "Insta360 Link",
        0x2e1a,
        0x4c01,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::DISABLE_AUTOSUSPEND,
        false,
        0,
    ),
    IdRow::device(
        "Luxvisions Innotech Integrated RGB Camera (Lenovo laptops)",
        0x30c9,
        0x0122,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::DISABLE_AUTOSUSPEND,
        false,
        0,
    ),
    IdRow::device(
        "Intel Realsense D410/ASR depth camera",
        0x8086,
        0x0ad2,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::NONE,
        true,
        0,
    ),
    IdRow::device(
        "Intel Realsense D415/ASRC depth camera",
        0x8086,
        0x0ad3,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::NONE,
        true,
        0,
    ),
    IdRow::device(
        "Intel Realsense D430/AWG depth camera",
        0x8086,
        0x0ad4,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::NONE,
        true,
        0,
    ),
    IdRow::device(
        "Intel Realsense RealSense D4M",
        0x8086,
        0x0b03,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::NONE,
        true,
        0,
    ),
    IdRow::device(
        "Intel Realsense D435/AWGC depth camera",
        0x8086,
        0x0b07,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::NONE,
        true,
        0,
    ),
    IdRow::device(
        "Intel Realsense D435i depth camera",
        0x8086,
        0x0b3a,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::NONE,
        true,
        0,
    ),
    IdRow::device(
        "Intel Realsense D555 Depth Camera",
        0x8086,
        0x0b56,
        None,
        CLASS_VIDEO,
        1,
        1,
        Q::NONE,
        true,
        0,
    ),
    IdRow::device(
        "Intel Realsense D405 Depth Camera",
        0x8086,
        0x0b5b,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::NONE,
        true,
        0,
    ),
    IdRow::device(
        "Intel Realsense D455 Depth Camera",
        0x8086,
        0x0b5c,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::NONE,
        true,
        0,
    ),
    IdRow::device(
        "Intel Realsense D421 Depth Module",
        0x8086,
        0x1155,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::NONE,
        true,
        0,
    ),
    IdRow::device(
        "Intel Realsense D436 Camera",
        0x8086,
        0x1156,
        None,
        CLASS_VIDEO,
        1,
        0,
        Q::NONE,
        true,
        0,
    ),
    IdRow::generic("Generic USB Video Class", 0),
    IdRow::generic("Generic USB Video Class", 1),
];

/// `usb_match_id(intf, uvc_ids)`: the first matching row's `driver_info`;
/// `None` when no row matches (Linux does not bind: a vendor-class
/// interface not in the table, a VideoControl interface with an unknown
/// protocol).
#[must_use]
pub fn device_info(id: &UsbIds) -> Option<DeviceInfo> {
    UVC_IDS.iter().find(|r| r.matches(id)).map(|r| r.info)
}

/// `{ USB_DEVICE(0x0fd9, 0x0066) }`: the Elgato Cam Link 4K, whose probe
/// replies put `bFormatIndex` in `bmHint`'s high byte
/// (`uvc_fixup_video_ctrl`) and which Linux resets after a crashed probe.
pub const ELGATO_CAM_LINK_4K: (u16, u16) = (0x0fd9, 0x0066);

/// One `uvc_ctrl_fixup_flags` row: control `selector` of entity `entity`
/// on `vendor:product` has these flags, and `GET_INFO` is not asked.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct FlagFixup {
    /// `idVendor`.
    pub vendor: u16,
    /// `idProduct`.
    pub product: u16,
    /// Entity id.
    pub entity: u8,
    /// Control selector.
    pub selector: u8,
    /// The flags to use.
    pub flags: ControlFlags,
}

const FIXUP_XU: ControlFlags = ControlFlags(
    ControlFlags::GET_MIN.0
        | ControlFlags::GET_MAX.0
        | ControlFlags::GET_DEF.0
        | ControlFlags::SET_CUR.0
        | ControlFlags::AUTO_UPDATE.0,
);
const FIXUP_ABS: ControlFlags = ControlFlags(
    ControlFlags::SET_CUR.0
        | ControlFlags::GET_RANGE.0
        | ControlFlags::RESTORE.0
        | ControlFlags::AUTO_UPDATE.0,
);
const FIXUP_REL: ControlFlags =
    ControlFlags(ControlFlags::SET_CUR.0 | ControlFlags::GET_RANGE.0 | ControlFlags::AUTO_UPDATE.0);

/// `uvc_ctrl_fixup_flags`'s `fixups[]`, in Linux order.
pub const FLAG_FIXUPS: &[FlagFixup] = &[
    FlagFixup {
        vendor: 0x046d,
        product: 0x08c2,
        entity: 9,
        selector: 1,
        flags: FIXUP_XU,
    },
    FlagFixup {
        vendor: 0x046d,
        product: 0x08cc,
        entity: 9,
        selector: 1,
        flags: FIXUP_XU,
    },
    FlagFixup {
        vendor: 0x046d,
        product: 0x0994,
        entity: 9,
        selector: 1,
        flags: FIXUP_XU,
    },
    FlagFixup {
        vendor: 0x3564,
        product: 0xfef8,
        entity: 1,
        selector: ct::PANTILT_ABSOLUTE,
        flags: FIXUP_ABS,
    },
    FlagFixup {
        vendor: 0x3564,
        product: 0xfef8,
        entity: 1,
        selector: ct::PANTILT_RELATIVE,
        flags: FIXUP_REL,
    },
    FlagFixup {
        vendor: 0x3564,
        product: 0xfef8,
        entity: 1,
        selector: ct::ZOOM_ABSOLUTE,
        flags: FIXUP_ABS,
    },
    FlagFixup {
        vendor: 0x3564,
        product: 0xfefc,
        entity: 1,
        selector: ct::PANTILT_ABSOLUTE,
        flags: FIXUP_ABS,
    },
    FlagFixup {
        vendor: 0x3564,
        product: 0xfefc,
        entity: 1,
        selector: ct::PANTILT_RELATIVE,
        flags: FIXUP_REL,
    },
    FlagFixup {
        vendor: 0x3564,
        product: 0xfefc,
        entity: 1,
        selector: ct::ZOOM_ABSOLUTE,
        flags: FIXUP_ABS,
    },
];

/// Which entity a blacklisted control bit belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BlacklistOn {
    /// The processing unit's `bmControls`.
    Processing,
    /// The camera terminal's `bmControls`.
    Camera,
}

/// One `uvc_ctrl_prune_entity` row: control bit `index` is removed on
/// `vendor:product`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Blacklisted {
    /// `idVendor`.
    pub vendor: u16,
    /// `idProduct`.
    pub product: u16,
    /// The entity.
    pub on: BlacklistOn,
    /// The `bmControls` bit.
    pub index: u8,
}

/// `processing_blacklist[]` then `camera_blacklist[]`.
pub const BLACKLIST: &[Blacklisted] = &[
    Blacklisted {
        vendor: 0x13d3,
        product: 0x509b,
        on: BlacklistOn::Processing,
        index: 9,
    },
    Blacklisted {
        vendor: 0x1c4f,
        product: 0x3000,
        on: BlacklistOn::Processing,
        index: 6,
    },
    Blacklisted {
        vendor: 0x5986,
        product: 0x0241,
        on: BlacklistOn::Processing,
        index: 2,
    },
    Blacklisted {
        vendor: 0x06f8,
        product: 0x3005,
        on: BlacklistOn::Camera,
        index: 9,
    },
];

#[cfg(test)]
mod tests {
    use super::*;

    fn ids(vendor: u16, product: u16, bcd: u16, class: u8, protocol: u8) -> UsbIds {
        UsbIds {
            vendor,
            product,
            bcd_device: bcd,
            class,
            sub_class: 1,
            protocol,
        }
    }

    #[test]
    fn table() {
        assert_eq!(UVC_IDS.len(), 86);
        assert_eq!(
            UVC_IDS
                .iter()
                .filter(|r| r.matches == Match::Interface)
                .count(),
            2
        );
        // First row: HP Webcam HD 2300.
        assert_eq!(
            device_info(&ids(0x03f0, 0xe207, 0, CLASS_VIDEO, 0))
                .unwrap()
                .quirks,
            UvcQuirks::STREAM_NO_FID
        );
        // A generic UVC camera binds with no quirks; a vendor-class one does not.
        assert_eq!(
            device_info(&ids(0x1234, 0x5678, 0, CLASS_VIDEO, 0)),
            Some(DeviceInfo::NONE)
        );
        assert_eq!(
            device_info(&ids(0x1234, 0x5678, 0, CLASS_VENDOR_SPEC, 0)),
            None
        );
        assert_eq!(device_info(&ids(0x1234, 0x5678, 0, CLASS_VIDEO, 2)), None);
        // bcdDevice_hi.
        let p = device_info(&ids(0x19ab, 0x1000, 0x0126, CLASS_VIDEO, 0)).unwrap();
        assert_eq!(p.quirks, UvcQuirks::STATUS_INTERVAL);
        assert_eq!(
            device_info(&ids(0x19ab, 0x1000, 0x0127, CLASS_VIDEO, 0)),
            Some(DeviceInfo::NONE)
        );
        // Forced version and metadata.
        assert_eq!(
            device_info(&ids(0x0408, 0x4033, 0, CLASS_VIDEO, 1))
                .unwrap()
                .uvc_version,
            0x010a
        );
        assert_eq!(UVC_IDS.iter().filter(|r| r.info.meta_d4xx).count(), 11);
        // Every quirk bit Linux defines, with its number.
        assert_eq!(UvcQuirks::ALL.len(), 18);
        assert_eq!(UvcQuirks::FIX_BANDWIDTH.0, 0x80);
        assert_eq!(UvcQuirks::MSXU_META.0, 0x0004_0000);
        // A vendor-class Logitech row.
        assert!(UVC_IDS.iter().any(|r| r.class == CLASS_VENDOR_SPEC));
    }
}
