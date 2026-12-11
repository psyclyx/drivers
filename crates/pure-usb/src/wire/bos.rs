//! The Binary Device Object Store (USB 3.2 9.6.2) and the device
//! capabilities a USB core reads from it (`usb_get_bos_descriptor` in
//! `drivers/usb/core/config.c`; `include/uapi/linux/usb/ch9.h`).

use pure_hw::ByteSource;

use super::ch9::descriptor;

/// Device capability types (`USB_CAP_TYPE_*`, `USB_SS_CAP_TYPE`, ...).
pub mod cap_type {
    /// Wireless USB (`USB_CAP_TYPE_WIRELESS_USB`).
    pub const WIRELESS_USB: u8 = 1;
    /// USB 2.0 Extension (`USB_CAP_TYPE_EXT`).
    pub const EXT: u8 = 2;
    /// SuperSpeed USB (`USB_SS_CAP_TYPE`).
    pub const SS: u8 = 3;
    /// Container ID (`CONTAINER_ID_TYPE`).
    pub const CONTAINER_ID: u8 = 4;
    /// SuperSpeedPlus (`USB_SSP_CAP_TYPE`).
    pub const SSP: u8 = 0xa;
    /// Precision Time Measurement (`USB_PTM_CAP_TYPE`).
    pub const PTM: u8 = 0xb;
}

/// Linux `bos_desc_len[]`: the minimum length of each capability type a
/// parser knows (0 = unchecked). A shorter one ends the walk.
#[must_use]
pub const fn min_len(cap_type: u8) -> u8 {
    match cap_type {
        cap_type::WIRELESS_USB => 11,
        cap_type::EXT => Usb2Extension::SIZE as u8,
        cap_type::SS => SsCapability::SIZE as u8,
        cap_type::SSP => 16, // USB_DT_USB_SSP_CAP_SIZE(1)
        cap_type::CONTAINER_ID => 20,
        cap_type::PTM => 3,
        _ => 0,
    }
}

/// The 5-byte BOS header (`struct usb_bos_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct BosDescriptor {
    /// wTotalLength of the whole set.
    pub total_length: u16,
    /// bNumDeviceCaps.
    pub num_device_caps: u8,
}

impl BosDescriptor {
    /// bLength (`USB_DT_BOS_SIZE`).
    pub const SIZE: usize = 5;

    /// Parse; `None` if shorter than 5 bytes, not a BOS, or `bLength < 5`
    /// (`usb_get_bos_descriptor`: "descriptor too short").
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.len() < Self::SIZE || b.u8_at(1) != descriptor::BOS || b.u8_at(0) < Self::SIZE as u8 {
            return None;
        }
        Some(Self {
            total_length: b.u16_at(2),
            num_device_caps: b.u8_at(4),
        })
    }
    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let l = self.total_length.to_le_bytes();
        [
            Self::SIZE as u8,
            descriptor::BOS,
            l[0],
            l[1],
            self.num_device_caps,
        ]
    }
}

/// USB 2.0 Extension capability (`struct usb_ext_cap_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Usb2Extension {
    /// bmAttributes.
    pub attributes: u32,
}

impl Usb2Extension {
    /// bLength (`USB_DT_USB_EXT_CAP_SIZE`).
    pub const SIZE: usize = 7;
    /// Supports LPM (`USB_LPM_SUPPORT`).
    pub const LPM_SUPPORT: u32 = 1 << 1;
    /// Supports BESL (`USB_BESL_SUPPORT`).
    pub const BESL_SUPPORT: u32 = 1 << 2;
    /// Baseline BESL valid (`USB_BESL_BASELINE_VALID`).
    pub const BESL_BASELINE_VALID: u32 = 1 << 3;
    /// Deep BESL valid (`USB_BESL_DEEP_VALID`).
    pub const BESL_DEEP_VALID: u32 = 1 << 4;

    /// Baseline BESL (bits 11:8) when valid (`USB_GET_BESL_BASELINE`).
    #[must_use]
    pub const fn besl_baseline(&self) -> Option<u8> {
        if self.attributes & Self::BESL_BASELINE_VALID != 0 {
            Some(((self.attributes >> 8) & 0xf) as u8)
        } else {
            None
        }
    }
    /// Deep BESL (bits 15:12) when valid (`USB_GET_BESL_DEEP`).
    #[must_use]
    pub const fn besl_deep(&self) -> Option<u8> {
        if self.attributes & Self::BESL_DEEP_VALID != 0 {
            Some(((self.attributes >> 12) & 0xf) as u8)
        } else {
            None
        }
    }
    /// `USB_LPM_SUPPORT`.
    #[inline]
    #[must_use]
    pub const fn lpm_support(&self) -> bool {
        self.attributes & Self::LPM_SUPPORT != 0
    }
    /// `USB_BESL_SUPPORT`.
    #[inline]
    #[must_use]
    pub const fn besl_support(&self) -> bool {
        self.attributes & Self::BESL_SUPPORT != 0
    }
    /// Encode the 7-byte capability.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let a = self.attributes.to_le_bytes();
        [
            Self::SIZE as u8,
            descriptor::DEVICE_CAPABILITY,
            cap_type::EXT,
            a[0],
            a[1],
            a[2],
            a[3],
        ]
    }
}

/// SuperSpeed USB Device Capability (`struct usb_ss_cap_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct SsCapability {
    /// bmAttributes (bit 1: LTM supported, `USB_LTM_SUPPORT`).
    pub attributes: u8,
    /// wSpeedsSupported (`USB_LOW/FULL/HIGH_SPEED_OPERATION`, `USB_5GBPS_OPERATION`).
    pub speeds_supported: u16,
    /// bFunctionalitySupport.
    pub functionality_support: u8,
    /// bU1devExitLat, microseconds.
    pub u1_dev_exit_lat: u8,
    /// bU2DevExitLat, microseconds.
    pub u2_dev_exit_lat: u16,
}

impl SsCapability {
    /// bLength (`USB_DT_USB_SS_CAP_SIZE`).
    pub const SIZE: usize = 10;
    /// `USB_LTM_SUPPORT`.
    pub const LTM_SUPPORT: u8 = 1 << 1;

    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let s = self.speeds_supported.to_le_bytes();
        let u2 = self.u2_dev_exit_lat.to_le_bytes();
        [
            Self::SIZE as u8,
            descriptor::DEVICE_CAPABILITY,
            cap_type::SS,
            self.attributes,
            s[0],
            s[1],
            self.functionality_support,
            self.u1_dev_exit_lat,
            u2[0],
            u2[1],
        ]
    }
}

/// One device capability in a BOS set.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DeviceCapability {
    /// USB 2.0 Extension.
    Usb2Extension(Usb2Extension),
    /// SuperSpeed USB.
    SuperSpeed(SsCapability),
    /// SuperSpeedPlus: the Sublink Speed Attribute Count (`ssac`) and the
    /// offset of the descriptor in the set for a reader that wants the
    /// attributes. Linux keeps it only when `bLength >= USB_DT_USB_SSP_CAP_SIZE(ssac)`.
    SuperSpeedPlus {
        /// `bmAttributes & USB_SSP_SUBLINK_SPEED_ATTRIBS`.
        ssac: u8,
        /// Offset of the descriptor.
        offset: usize,
    },
    /// Container ID: the 16-byte UUID.
    ContainerId([u8; 16]),
    /// Precision Time Measurement.
    Ptm,
    /// Something this crate does not decode: type and offset.
    Other {
        /// bDevCapabilityType.
        cap_type: u8,
        /// Offset in the set.
        offset: usize,
    },
}

/// What `usb_get_bos_descriptor` keeps of the set (`struct usb_host_bos`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BosSet {
    /// The header, with `num_device_caps` reduced to the capabilities that
    /// parsed and `total_length` to the bytes consumed.
    pub bos: BosDescriptor,
    /// The USB 2.0 Extension capability, if present.
    pub ext_cap: Option<Usb2Extension>,
    /// The SuperSpeed capability, if present.
    pub ss_cap: Option<SsCapability>,
    /// The SuperSpeedPlus capability's `ssac`, if present and long enough.
    pub ssp_cap: Option<u8>,
    /// The Container ID, if present.
    pub ss_id: Option<[u8; 16]>,
    /// A PTM capability was present.
    pub ptm_cap: bool,
}

impl BosSet {
    /// Parse a whole BOS set the way `usb_get_bos_descriptor` does: walk
    /// `bNumDeviceCaps` capabilities after the header; stop (and report
    /// fewer caps) at one that does not fit or is shorter than
    /// [`min_len`]; skip (but count) one whose type byte is not
    /// DEVICE_CAPABILITY. `None` if the header does not parse or
    /// `wTotalLength < bLength`; a `wTotalLength` beyond the bytes given is
    /// clamped to them (the caller checks the read length first, as
    /// `usb_get_bos_descriptor` does).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        let bos = BosDescriptor::parse(b)?;
        let length = usize::from(b.u8_at(0));
        let mut total_len = usize::from(bos.total_length);
        if total_len < length {
            return None;
        }
        total_len = total_len.min(b.len());
        // The header reports what was parsed: a short read is clamped.
        let mut set = Self {
            bos: BosDescriptor {
                total_length: total_len as u16,
                ..bos
            },
            ..Self::default()
        };
        let mut off = length;
        let mut remaining = total_len.saturating_sub(length);
        let mut kept = 0u8;
        for _ in 0..bos.num_device_caps {
            if remaining < 3 {
                break;
            }
            let cap_len = usize::from(b.u8_at(off));
            if remaining < cap_len {
                break;
            }
            let ty = b.u8_at(off + 2);
            if min_len(ty) != 0 && cap_len < usize::from(min_len(ty)) {
                break;
            }
            kept += 1;
            if b.u8_at(off + 1) == descriptor::DEVICE_CAPABILITY {
                match ty {
                    cap_type::EXT => {
                        set.ext_cap = Some(Usb2Extension {
                            attributes: b.u32_at(off + 3),
                        });
                    }
                    cap_type::SS => {
                        set.ss_cap = Some(SsCapability {
                            attributes: b.u8_at(off + 3),
                            speeds_supported: b.u16_at(off + 4),
                            functionality_support: b.u8_at(off + 6),
                            u1_dev_exit_lat: b.u8_at(off + 7),
                            u2_dev_exit_lat: b.u16_at(off + 8),
                        });
                    }
                    cap_type::SSP => {
                        let ssac = b.u8_at(off + 4) & 0x1f;
                        if cap_len >= 12 + (usize::from(ssac) + 1) * 4 {
                            set.ssp_cap = Some(ssac);
                        }
                    }
                    cap_type::CONTAINER_ID => {
                        set.ss_id = Some(b.array_at(off + 4));
                    }
                    cap_type::PTM => set.ptm_cap = true,
                    _ => {}
                }
            }
            if cap_len == 0 {
                break;
            }
            remaining -= cap_len;
            off += cap_len;
        }
        set.bos.num_device_caps = kept;
        set.bos.total_length = off.min(total_len) as u16;
        Some(set)
    }

    /// Iterate the capabilities of a set in memory (a test or model).
    #[must_use]
    pub fn capabilities(blob: &[u8]) -> Capabilities<'_> {
        let n = blob.get(4).copied().unwrap_or(0);
        let start = blob
            .first()
            .copied()
            .map_or(blob.len(), |l| usize::from(l).min(blob.len()));
        Capabilities {
            rest: &blob[start..],
            left: n,
            offset: start,
        }
    }
}

/// Iterator over the capabilities of a BOS set in memory.
#[derive(Debug, Clone)]
pub struct Capabilities<'a> {
    rest: &'a [u8],
    left: u8,
    offset: usize,
}

impl Iterator for Capabilities<'_> {
    type Item = DeviceCapability;

    fn next(&mut self) -> Option<Self::Item> {
        if self.left == 0 || self.rest.len() < 3 {
            return None;
        }
        let len = usize::from(self.rest[0]);
        if len < 3 || len > self.rest.len() {
            return None;
        }
        self.left -= 1;
        let d = &self.rest[..len];
        let offset = self.offset;
        self.rest = &self.rest[len..];
        self.offset += len;
        let ty = d[2];
        Some(match ty {
            cap_type::EXT if len >= 7 => DeviceCapability::Usb2Extension(Usb2Extension {
                attributes: u32::from_le_bytes([d[3], d[4], d[5], d[6]]),
            }),
            cap_type::SS if len >= 10 => DeviceCapability::SuperSpeed(SsCapability {
                attributes: d[3],
                speeds_supported: u16::from_le_bytes([d[4], d[5]]),
                functionality_support: d[6],
                u1_dev_exit_lat: d[7],
                u2_dev_exit_lat: u16::from_le_bytes([d[8], d[9]]),
            }),
            cap_type::SSP if len >= 5 => DeviceCapability::SuperSpeedPlus {
                ssac: d[4] & 0x1f,
                offset,
            },
            cap_type::CONTAINER_ID if len >= 20 => {
                let mut id = [0u8; 16];
                id.copy_from_slice(&d[4..20]);
                DeviceCapability::ContainerId(id)
            }
            cap_type::PTM => DeviceCapability::Ptm,
            _ => DeviceCapability::Other {
                cap_type: ty,
                offset,
            },
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    fn set(caps: &[&[u8]]) -> Vec<u8> {
        let total = 5 + caps.iter().copied().map(<[u8]>::len).sum::<usize>();
        let mut v = BosDescriptor {
            total_length: total as u16,
            num_device_caps: caps.len() as u8,
        }
        .to_bytes()
        .to_vec();
        for c in caps {
            v.extend_from_slice(c);
        }
        v
    }

    #[test]
    fn linux_rules() {
        let ext = Usb2Extension {
            attributes: Usb2Extension::LPM_SUPPORT
                | Usb2Extension::BESL_SUPPORT
                | (5 << 8)
                | Usb2Extension::BESL_BASELINE_VALID,
        };
        let ss = SsCapability {
            attributes: SsCapability::LTM_SUPPORT,
            speeds_supported: 0xe,
            functionality_support: 1,
            u1_dev_exit_lat: 10,
            u2_dev_exit_lat: 2047,
        };
        let blob = set(&[&ext.to_bytes(), &ss.to_bytes()]);
        let s = BosSet::parse(&blob[..]).unwrap();
        assert_eq!(s.ext_cap, Some(ext));
        assert_eq!(s.ss_cap, Some(ss));
        assert_eq!(s.bos.num_device_caps, 2);
        assert_eq!(usize::from(s.bos.total_length), blob.len());
        assert_eq!(ext.besl_baseline(), Some(5));
        assert_eq!(ext.besl_deep(), None);
        assert!(ext.lpm_support() && ext.besl_support());
        let caps: Vec<DeviceCapability> = BosSet::capabilities(&blob).collect();
        assert_eq!(caps.len(), 2);
        assert!(matches!(caps[1], DeviceCapability::SuperSpeed(c) if c == ss));

        // A too-short SS cap ends the walk before it (bos_desc_len check).
        let short = [8u8, 0x10, cap_type::SS, 0, 0, 0, 0, 0];
        let blob = set(&[&ext.to_bytes(), &short]);
        let s = BosSet::parse(&blob[..]).unwrap();
        assert_eq!(s.bos.num_device_caps, 1);
        assert_eq!(s.ss_cap, None);
        // A wrong descriptor type is skipped but counted.
        let wrong = [7u8, 0x11, cap_type::EXT, 2, 0, 0, 0];
        let blob = set(&[&wrong, &ss.to_bytes()]);
        let s = BosSet::parse(&blob[..]).unwrap();
        assert_eq!(s.bos.num_device_caps, 2);
        assert_eq!(s.ext_cap, None);
        assert!(s.ss_cap.is_some());
        // wTotalLength < bLength is rejected; a non-BOS type too.
        assert_eq!(BosSet::parse(&[5u8, 0x0f, 2, 0, 0]), None);
        assert_eq!(BosSet::parse(&[5u8, 0x01, 5, 0, 0]), None);
        // The QEMU-style minimal BOS: no capabilities.
        let s = BosSet::parse(&[5u8, 0x0f, 5, 0, 0]).unwrap();
        assert_eq!(s.bos.num_device_caps, 0);
        // Container id and PTM.
        let mut cid = [20u8, 0x10, cap_type::CONTAINER_ID, 0];
        let _ = &mut cid;
        let mut cidv = cid.to_vec();
        cidv.extend_from_slice(&[7u8; 16]);
        let ptm = [3u8, 0x10, cap_type::PTM];
        let ssp = [
            20u8,
            0x10,
            cap_type::SSP,
            0,
            1,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        ];
        let blob = set(&[&cidv, &ptm, &ssp]);
        let s = BosSet::parse(&blob[..]).unwrap();
        assert_eq!(s.ss_id, Some([7u8; 16]));
        assert!(s.ptm_cap);
        assert_eq!(s.ssp_cap, Some(1));
    }

    proptest! {
        /// Parsing never panics and never claims more capabilities than
        /// the header announced or more bytes than exist.
        #[test]
        fn total(blob in prop::collection::vec(any::<u8>(), 0..80)) {
            if let Some(s) = BosSet::parse(&blob[..]) {
                prop_assert!(s.bos.num_device_caps <= blob[4]);
                prop_assert!(usize::from(s.bos.total_length) <= blob.len());
            }
            let _ = BosSet::capabilities(&blob).count();
        }
    }
}
