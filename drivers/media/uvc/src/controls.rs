//! Controls as data: Linux's `uvc_ctrls[]` (`uvc_ctrl.c`, every row) with
//! the `UVC_CTRL_FLAG_*` bits, `uvc_ctrl_get_flags`' merge of a `GET_INFO`
//! reply, and the control set a chain instantiates
//! (`uvc_ctrl_init_chain`: one control per set `bmControls` bit of the
//! camera terminal, processing unit and extension units, after
//! `uvc_ctrl_prune_entity`).
//!
//! The V4L2 mappings (`uvc_ctrl_mappings[]`) are not here: a control is
//! addressed by entity id and selector, and its value is the raw
//! little-endian bytes the device exchanges.

use hw::flags;

use crate::function::{EntityKind, VideoFunction};
use crate::quirks::{BLACKLIST, BlacklistOn, FLAG_FIXUPS};
use crate::wire::request::{cap, ct, pu};
use crate::wire::{Guid, guid};

flags! {
    /// `UVC_CTRL_FLAG_*` (`include/uapi/linux/uvcvideo.h`).
    pub struct ControlFlags(u32) {
        /// `SET_CUR` supported.
        SET_CUR = 0, "UVC_CTRL_FLAG_SET_CUR";
        /// `GET_CUR` supported.
        GET_CUR = 1, "UVC_CTRL_FLAG_GET_CUR";
        /// `GET_MIN` supported.
        GET_MIN = 2, "UVC_CTRL_FLAG_GET_MIN";
        /// `GET_MAX` supported.
        GET_MAX = 3, "UVC_CTRL_FLAG_GET_MAX";
        /// `GET_RES` supported.
        GET_RES = 4, "UVC_CTRL_FLAG_GET_RES";
        /// `GET_DEF` supported.
        GET_DEF = 5, "UVC_CTRL_FLAG_GET_DEF";
        /// Restore the value after resume.
        RESTORE = 6, "UVC_CTRL_FLAG_RESTORE";
        /// The device may change the value by itself.
        AUTO_UPDATE = 7, "UVC_CTRL_FLAG_AUTO_UPDATE";
        /// SET_CUR completes asynchronously (a status packet follows).
        ASYNCHRONOUS = 8, "UVC_CTRL_FLAG_ASYNCHRONOUS";
    }
}

impl ControlFlags {
    /// `UVC_CTRL_FLAG_GET_RANGE`: CUR, MIN, MAX, RES and DEF.
    pub const GET_RANGE: Self = Self(
        Self::GET_CUR.0 | Self::GET_MIN.0 | Self::GET_MAX.0 | Self::GET_RES.0 | Self::GET_DEF.0,
    );

    /// `uvc_ctrl_get_flags`: the table's flags with GET_CUR, SET_CUR,
    /// AUTO_UPDATE and ASYNCHRONOUS replaced by what `GET_INFO` says.
    #[must_use]
    pub const fn with_info(self, info: u8) -> Self {
        let kept = self.0
            & !(Self::GET_CUR.0 | Self::SET_CUR.0 | Self::AUTO_UPDATE.0 | Self::ASYNCHRONOUS.0);
        let mut f = kept;
        if info & cap::GET != 0 {
            f |= Self::GET_CUR.0;
        }
        if info & cap::SET != 0 {
            f |= Self::SET_CUR.0;
        }
        if info & cap::AUTOUPDATE != 0 {
            f |= Self::AUTO_UPDATE.0;
        }
        if info & cap::ASYNCHRONOUS != 0 {
            f |= Self::ASYNCHRONOUS.0;
        }
        Self(f)
    }
}

/// One `uvc_ctrls[]` row (`struct uvc_control_info`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ControlInfo {
    /// The entity GUID the row applies to.
    pub entity: Guid,
    /// The control selector.
    pub selector: u8,
    /// The `bmControls` bit.
    pub index: u8,
    /// Value size in bytes.
    pub size: u16,
    /// Default flags (before `GET_INFO`).
    pub flags: ControlFlags,
}

const fn f(bits: u32) -> ControlFlags {
    ControlFlags(bits)
}
const SET: u32 = ControlFlags::SET_CUR.0;
const CUR: u32 = ControlFlags::GET_CUR.0;
const MIN: u32 = ControlFlags::GET_MIN.0;
const MAX: u32 = ControlFlags::GET_MAX.0;
const RES: u32 = ControlFlags::GET_RES.0;
const DEF: u32 = ControlFlags::GET_DEF.0;
const RANGE: u32 = ControlFlags::GET_RANGE.0;
const RESTORE: u32 = ControlFlags::RESTORE.0;
const AUTO: u32 = ControlFlags::AUTO_UPDATE.0;

const fn row(entity: Guid, selector: u8, index: u8, size: u16, flags: u32) -> ControlInfo {
    ControlInfo {
        entity,
        selector,
        index,
        size,
        flags: f(flags),
    }
}

const P: Guid = guid::UVC_PROCESSING;
const C: Guid = guid::UVC_CAMERA;

/// `uvc_ctrls[]`: every standard control Linux knows, in its order.
pub const UVC_CTRLS: &[ControlInfo] = &[
    row(P, pu::BRIGHTNESS, 0, 2, SET | RANGE | RESTORE),
    row(P, pu::CONTRAST, 1, 2, SET | RANGE | RESTORE),
    row(P, pu::HUE, 2, 2, SET | RANGE | RESTORE | AUTO),
    row(P, pu::SATURATION, 3, 2, SET | RANGE | RESTORE),
    row(P, pu::SHARPNESS, 4, 2, SET | RANGE | RESTORE),
    row(P, pu::GAMMA, 5, 2, SET | RANGE | RESTORE),
    row(
        P,
        pu::WHITE_BALANCE_TEMPERATURE,
        6,
        2,
        SET | RANGE | RESTORE | AUTO,
    ),
    row(
        P,
        pu::WHITE_BALANCE_COMPONENT,
        7,
        4,
        SET | RANGE | RESTORE | AUTO,
    ),
    row(P, pu::BACKLIGHT_COMPENSATION, 8, 2, SET | RANGE | RESTORE),
    row(P, pu::GAIN, 9, 2, SET | RANGE | RESTORE),
    row(
        P,
        pu::POWER_LINE_FREQUENCY,
        10,
        1,
        SET | CUR | DEF | RESTORE,
    ),
    row(P, pu::HUE_AUTO, 11, 1, SET | CUR | DEF | RESTORE),
    row(
        P,
        pu::WHITE_BALANCE_TEMPERATURE_AUTO,
        12,
        1,
        SET | CUR | DEF | RESTORE,
    ),
    row(
        P,
        pu::WHITE_BALANCE_COMPONENT_AUTO,
        13,
        1,
        SET | CUR | DEF | RESTORE,
    ),
    row(P, pu::DIGITAL_MULTIPLIER, 14, 2, SET | RANGE | RESTORE),
    row(
        P,
        pu::DIGITAL_MULTIPLIER_LIMIT,
        15,
        2,
        SET | RANGE | RESTORE,
    ),
    row(P, pu::ANALOG_VIDEO_STANDARD, 16, 1, CUR),
    row(P, pu::ANALOG_LOCK_STATUS, 17, 1, CUR),
    row(C, ct::SCANNING_MODE, 0, 1, SET | CUR | RESTORE),
    row(C, ct::AE_MODE, 1, 1, SET | CUR | DEF | RES | RESTORE),
    row(C, ct::AE_PRIORITY, 2, 1, SET | CUR | RESTORE),
    row(
        C,
        ct::EXPOSURE_TIME_ABSOLUTE,
        3,
        4,
        SET | RANGE | RESTORE | AUTO,
    ),
    row(C, ct::EXPOSURE_TIME_RELATIVE, 4, 1, SET | RESTORE),
    row(C, ct::FOCUS_ABSOLUTE, 5, 2, SET | RANGE | RESTORE | AUTO),
    row(
        C,
        ct::FOCUS_RELATIVE,
        6,
        2,
        SET | MIN | MAX | RES | DEF | AUTO,
    ),
    row(C, ct::IRIS_ABSOLUTE, 7, 2, SET | RANGE | RESTORE | AUTO),
    row(C, ct::IRIS_RELATIVE, 8, 1, SET | AUTO),
    row(C, ct::ZOOM_ABSOLUTE, 9, 2, SET | RANGE | RESTORE | AUTO),
    row(
        C,
        ct::ZOOM_RELATIVE,
        10,
        3,
        SET | MIN | MAX | RES | DEF | AUTO,
    ),
    row(C, ct::PANTILT_ABSOLUTE, 11, 8, SET | RANGE | RESTORE | AUTO),
    row(C, ct::PANTILT_RELATIVE, 12, 4, SET | RANGE | AUTO),
    row(C, ct::ROLL_ABSOLUTE, 13, 2, SET | RANGE | RESTORE | AUTO),
    row(
        C,
        ct::ROLL_RELATIVE,
        14,
        2,
        SET | MIN | MAX | RES | DEF | AUTO,
    ),
    row(C, ct::FOCUS_AUTO, 17, 1, SET | CUR | DEF | RESTORE),
    row(C, ct::PRIVACY, 18, 1, SET | CUR | RESTORE | AUTO),
    row(guid::EXT_GPIO_CONTROLLER, ct::PRIVACY, 0, 1, CUR | AUTO),
    row(
        C,
        ct::REGION_OF_INTEREST,
        21,
        10,
        SET | CUR | MIN | MAX | DEF | AUTO,
    ),
    row(guid::CHROMEOS_XU, 4, 3, 1, SET | RANGE | RESTORE),
    row(
        guid::LOGITECH_MOTOR_CONTROL_V1,
        1,
        0,
        4,
        DEF | MAX | MIN | SET,
    ),
    row(
        guid::LOGITECH_MOTOR_CONTROL_V1,
        2,
        1,
        1,
        DEF | MAX | MIN | SET,
    ),
    row(
        guid::LOGITECH_MOTOR_CONTROL_V1,
        3,
        2,
        6,
        CUR | DEF | MAX | MIN | SET,
    ),
    row(
        guid::LOGITECH_PERIPHERAL,
        1,
        0,
        4,
        DEF | MAX | MIN | RES | SET,
    ),
    row(
        guid::LOGITECH_PERIPHERAL,
        2,
        1,
        1,
        DEF | MAX | MIN | RES | SET,
    ),
];

/// The `uvc_ctrls[]` row for bit `index` of an entity with GUID `entity`
/// (`uvc_ctrl_init_ctrl`'s match).
#[must_use]
pub fn info_for(entity: &Guid, index: u8) -> Option<&'static ControlInfo> {
    UVC_CTRLS
        .iter()
        .find(|i| &i.entity == entity && i.index == index)
}

/// Controls a chain keeps (Linux has no limit; a camera has about 40).
pub const MAX_CONTROLS: usize = 48;

/// One control of the chain (`struct uvc_control` + its info).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Control {
    /// The entity id (`wIndex` high byte).
    pub entity: u8,
    /// What the entity is.
    pub kind: EntityKind,
    /// Its `bmControls` bit.
    pub index: u8,
    /// Selector (`uvc_ctrls[]`'s; `index + 1` for an extension unit
    /// control, as `uvc_ctrl_fill_xu_info` assumes).
    pub selector: u8,
    /// Value size in bytes (an XU control's from `GET_LEN`, 0 until known).
    pub size: u16,
    /// Flags (the table's, merged with `GET_INFO`).
    pub flags: ControlFlags,
    /// Its info is known (`ctrl->initialized`): a standard control from the
    /// table, an XU control after `GET_LEN` and `GET_INFO`.
    pub initialized: bool,
}

/// The chain's controls (`entity->controls` of every chain entity).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Controls {
    list: [Control; MAX_CONTROLS],
    n: u8,
    /// Controls past [`MAX_CONTROLS`].
    pub overflow: u16,
}

const EMPTY: Control = Control {
    entity: 0,
    kind: EntityKind::Processing,
    index: 0,
    selector: 0,
    size: 0,
    flags: ControlFlags::NONE,
    initialized: false,
};

impl Controls {
    /// No controls.
    pub const EMPTY: Self = Self {
        list: [EMPTY; MAX_CONTROLS],
        n: 0,
        overflow: 0,
    };

    /// `uvc_ctrl_init_chain` (without I/O): for every chain entity with
    /// controls (camera terminal, processing unit, extension units), prune
    /// the device's blacklisted bits (`uvc_ctrl_prune_entity`, keyed on
    /// `vendor:product`) and add one control per set bit, with its
    /// `uvc_ctrls[]` info when the table has it.
    #[must_use]
    pub fn for_chain(f: &VideoFunction, vendor: u16, product: u16) -> Self {
        let mut c = Self::EMPTY;
        for e in f.chain_entities() {
            let mut bits = e.controls;
            let on = match e.kind {
                EntityKind::Processing => Some(BlacklistOn::Processing),
                EntityKind::Camera => Some(BlacklistOn::Camera),
                _ => None,
            };
            if let Some(on) = on {
                for b in BLACKLIST
                    .iter()
                    .filter(|b| b.vendor == vendor && b.product == product && b.on == on)
                {
                    bits.clear(usize::from(b.index));
                }
            }
            if !matches!(
                e.kind,
                EntityKind::Camera | EntityKind::Processing | EntityKind::Extension
            ) {
                continue;
            }
            for i in bits.iter() {
                let info = info_for(&e.guid, i);
                let ctrl = Control {
                    entity: e.id,
                    kind: e.kind,
                    index: i,
                    selector: info.map_or(i.wrapping_add(1), |x| x.selector),
                    size: info.map_or(0, |x| x.size),
                    flags: info.map_or(ControlFlags::NONE, |x| x.flags),
                    initialized: info.is_some(),
                };
                c.push(ctrl);
            }
        }
        c
    }

    fn push(&mut self, ctrl: Control) {
        if usize::from(self.n) < MAX_CONTROLS {
            self.list[usize::from(self.n)] = ctrl;
            self.n += 1;
        } else {
            self.overflow = self.overflow.saturating_add(1);
        }
    }

    /// The controls, in chain order.
    #[must_use]
    pub fn all(&self) -> &[Control] {
        &self.list[..usize::from(self.n)]
    }
    /// Mutable controls (the control path merges `GET_INFO`).
    pub(crate) fn all_mut(&mut self) -> &mut [Control] {
        &mut self.list[..usize::from(self.n)]
    }

    /// The control with `selector` on entity `entity`
    /// (`uvc_event_entity_find_ctrl` for status packets, and the lookup
    /// every request uses).
    #[must_use]
    pub fn find(&self, entity: u8, selector: u8) -> Option<usize> {
        self.all()
            .iter()
            .position(|c| c.entity == entity && c.selector == selector)
    }
}

/// The flags a control ends up with for `vendor:product` when the fix-up
/// table covers it (`uvc_ctrl_fixup_flags`): `GET_INFO` is then not asked.
#[must_use]
pub fn fixed_flags(vendor: u16, product: u16, entity: u8, selector: u8) -> Option<ControlFlags> {
    FLAG_FIXUPS
        .iter()
        .find(|x| {
            x.vendor == vendor
                && x.product == product
                && x.entity == entity
                && x.selector == selector
        })
        .map(|x| x.flags)
}

/// A control value: the raw bytes the device exchanges, at most
/// [`ControlValue::CAPACITY`].
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct ControlValue {
    bytes: [u8; ControlValue::CAPACITY],
    len: u8,
}

impl ControlValue {
    /// Largest value held (a standard control is at most 10 bytes; an
    /// extension unit control may be larger and is refused).
    pub const CAPACITY: usize = 32;

    /// A value from bytes (`None` past the capacity).
    #[must_use]
    pub fn from_bytes(b: &[u8]) -> Option<Self> {
        if b.len() > Self::CAPACITY {
            return None;
        }
        let mut v = Self {
            bytes: [0; Self::CAPACITY],
            len: b.len() as u8,
        };
        v.bytes[..b.len()].copy_from_slice(b);
        Some(v)
    }
    /// A little-endian integer of `size` bytes (truncated to 4).
    #[must_use]
    pub fn from_le(value: u32, size: usize) -> Self {
        let size = size.min(Self::CAPACITY);
        let mut v = Self {
            bytes: [0; Self::CAPACITY],
            len: size as u8,
        };
        let le = value.to_le_bytes();
        let n = size.min(4);
        v.bytes[..n].copy_from_slice(&le[..n]);
        v
    }
    /// The bytes.
    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }
    /// The first up to 4 bytes as an unsigned little-endian integer.
    #[must_use]
    pub fn as_u32(&self) -> u32 {
        let mut le = [0u8; 4];
        let n = usize::from(self.len).min(4);
        le[..n].copy_from_slice(&self.bytes[..n]);
        u32::from_le_bytes(le)
    }
    /// The value sign-extended from its size (1, 2 or 4 bytes).
    #[must_use]
    pub fn as_i32(&self) -> i32 {
        let b = self.bytes;
        match self.len {
            1 => i32::from(i8::from_le_bytes([b[0]])),
            2 => i32::from(i16::from_le_bytes([b[0], b[1]])),
            _ => i32::from_le_bytes(self.as_u32().to_le_bytes()),
        }
    }
}

impl core::fmt::Debug for ControlValue {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:02x?}", self.bytes())
    }
}

/// `GET_MIN`, `GET_MAX`, `GET_RES` and `GET_DEF` of a control
/// (`uvc_ctrl_populate_cache`); a request the control does not support
/// is `None`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Range {
    /// `GET_DEF`.
    pub def: Option<ControlValue>,
    /// `GET_MIN`.
    pub min: Option<ControlValue>,
    /// `GET_MAX`.
    pub max: Option<ControlValue>,
    /// `GET_RES` (zero for an XU control whose `GET_RES` failed).
    pub res: Option<ControlValue>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table() {
        assert_eq!(UVC_CTRLS.len(), 43);
        let b = info_for(&guid::UVC_PROCESSING, 0).unwrap();
        assert_eq!((b.selector, b.size), (pu::BRIGHTNESS, 2));
        assert_eq!(b.flags.0, 0x1 | 0x3e | 0x40);
        assert_eq!(
            info_for(&guid::UVC_CAMERA, 3).unwrap().selector,
            ct::EXPOSURE_TIME_ABSOLUTE
        );
        assert!(info_for(&guid::UVC_CAMERA, 15).is_none());
        // Every (entity, index) and (entity, selector) is unique.
        for (i, a) in UVC_CTRLS.iter().enumerate() {
            for b in &UVC_CTRLS[i + 1..] {
                assert!(
                    !(a.entity == b.entity && (a.index == b.index || a.selector == b.selector))
                );
            }
        }
    }

    #[test]
    fn info_merge() {
        let f = ControlFlags(SET | RANGE | RESTORE | AUTO);
        // GET only: SET_CUR and AUTO_UPDATE go, GET_CUR stays.
        assert_eq!(f.with_info(cap::GET).0, RANGE | RESTORE);
        assert_eq!(
            ControlFlags::NONE
                .with_info(cap::SET | cap::ASYNCHRONOUS | cap::AUTOUPDATE)
                .0,
            SET | AUTO | ControlFlags::ASYNCHRONOUS.0
        );
        assert_eq!(
            fixed_flags(0x046d, 0x08c2, 9, 1).map(|f| f.0),
            Some(MIN | MAX | DEF | SET | AUTO)
        );
        assert_eq!(fixed_flags(0x046d, 0x08c2, 9, 2), None);
    }

    #[test]
    fn values() {
        let v = ControlValue::from_le(0xfff0, 2);
        assert_eq!((v.as_u32(), v.as_i32()), (0xfff0, -16));
        assert_eq!(ControlValue::from_le(7, 1).bytes(), [7]);
        assert!(ControlValue::from_bytes(&[0; 33]).is_none());
    }
}
