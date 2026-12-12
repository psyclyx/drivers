//! The alive notification (`fw/api/alive.h`, decoded as
//! `iwl_alive_fn()` in `mvm/fw.c` does).
//!
//! The firmware sends `UCODE_ALIVE_NTFY` once it has initialised. Its
//! layout depends on the notification version the firmware file declares
//! (`CMD_VERSIONS`): version 6 and later is `struct iwl_alive_ntf_v7`
//! (two LMACs, the SKU id and the IMR area; version 8 appends the
//! platform id); older firmware sends `struct iwl_alive_ntf_v3`, which
//! Linux recognises by its exact size.

use core::fmt;

use crate::wire::tlv::FW_ADDR_CACHE_CONTROL;

/// `IWL_ALIVE_STATUS_OK`.
pub const IWL_ALIVE_STATUS_OK: u16 = 0xCAFE;
/// `IWL_ALIVE_STATUS_ERR`.
pub const IWL_ALIVE_STATUS_ERR: u16 = 0xDEAD;
/// `IWL_ALIVE_FLG_RFKILL`.
pub const IWL_ALIVE_FLG_RFKILL: u16 = 1 << 0;
/// `sizeof(struct iwl_lmac_alive)`.
pub const LMAC_ALIVE_SIZE: usize = 48;
/// `sizeof(struct iwl_umac_alive)`.
pub const UMAC_ALIVE_SIZE: usize = 16;
/// `sizeof(struct iwl_alive_ntf_v3)`.
pub const ALIVE_V3_SIZE: usize = 4 + LMAC_ALIVE_SIZE + UMAC_ALIVE_SIZE;
/// `sizeof(struct iwl_alive_ntf_v7)`.
pub const ALIVE_V7_SIZE: usize = 4 + 2 * LMAC_ALIVE_SIZE + UMAC_ALIVE_SIZE + 12 + 16;
/// `sizeof(struct iwl_alive_ntf)` (version 8).
pub const ALIVE_V8_SIZE: usize = ALIVE_V7_SIZE + 8;

/// `struct iwl_lmac_alive` (with its `struct iwl_lmac_debug_addrs`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LmacAlive {
    /// `ucode_major`.
    pub major: u32,
    /// `ucode_minor`.
    pub minor: u32,
    /// `ver_subtype`.
    pub ver_subtype: u8,
    /// `ver_type`.
    pub ver_type: u8,
    /// `dbg_ptrs.error_event_table_ptr`: SRAM address of the LMAC error log.
    pub error_event_table: u32,
    /// `dbg_ptrs.log_event_table_ptr`.
    pub log_event_table: u32,
    /// `dbg_ptrs.scd_base_ptr`.
    pub scd_base: u32,
}

/// `struct iwl_umac_alive`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct UmacAlive {
    /// `umac_major`.
    pub major: u32,
    /// `umac_minor`.
    pub minor: u32,
    /// `dbg_ptrs.error_info_addr` with `FW_ADDR_CACHE_CONTROL` masked off.
    pub error_info: u32,
}

/// What an alive notification says.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Alive {
    /// `status`: [`IWL_ALIVE_STATUS_OK`] when the firmware is good.
    pub status: u16,
    /// `flags`.
    pub flags: u16,
    /// `lmac_data[0]`.
    pub lmac: LmacAlive,
    /// `lmac_data[1]` (a CDB part; version 6 and later).
    pub lmac2: Option<LmacAlive>,
    /// `umac_data`.
    pub umac: UmacAlive,
    /// `sku_id.data` (version 6 and later).
    pub sku_id: [u32; 3],
    /// `imr.enabled`, `imr.size`, `imr.base_addr`.
    pub imr: (u32, u32, u64),
    /// `platform_id` (version 8).
    pub platform_id: Option<u64>,
}

impl Alive {
    /// `alive_data->valid`.
    #[must_use]
    pub const fn is_ok(&self) -> bool {
        self.status == IWL_ALIVE_STATUS_OK
    }
    /// The error tables to read on a firmware error: LMAC 1, LMAC 2, UMAC
    /// (zero addresses are absent).
    #[must_use]
    pub const fn error_tables(&self) -> ErrorTables {
        ErrorTables {
            lmac: [
                nonzero(self.lmac.error_event_table),
                match self.lmac2 {
                    Some(l) => nonzero(l.error_event_table),
                    None => None,
                },
            ],
            umac: nonzero(self.umac.error_info),
        }
    }
}

const fn nonzero(v: u32) -> Option<u32> {
    if v == 0 { None } else { Some(v) }
}

/// Where the firmware keeps its error logs (`trans->dbg.
/// lmac_error_event_table[]`, `umac_error_event_table`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ErrorTables {
    /// LMAC 1 and 2.
    pub lmac: [Option<u32>; 2],
    /// UMAC.
    pub umac: Option<u32>,
}

/// Why an alive notification could not be decoded (`iwl_alive_fn()`'s
/// `return false` paths and its `WARN`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BadAlive {
    /// The declared notification version.
    pub version: u8,
    /// The payload length.
    pub len: u32,
}

impl fmt::Display for BadAlive {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "unsupported alive notification (version {}, size {})",
            self.version, self.len
        )
    }
}

fn le32(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}
fn le16(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}
fn le64(b: &[u8], o: usize) -> u64 {
    u64::from(le32(b, o)) | (u64::from(le32(b, o + 4)) << 32)
}

fn lmac(b: &[u8], o: usize) -> LmacAlive {
    LmacAlive {
        major: le32(b, o),
        minor: le32(b, o + 4),
        ver_subtype: b[o + 8],
        ver_type: b[o + 9],
        error_event_table: le32(b, o + 16),
        log_event_table: le32(b, o + 20),
        scd_base: le32(b, o + 36),
    }
}

fn umac(b: &[u8], o: usize) -> UmacAlive {
    UmacAlive {
        major: le32(b, o),
        minor: le32(b, o + 4),
        error_info: le32(b, o + 8) & !FW_ADDR_CACHE_CONTROL,
    }
}

/// Decode an alive payload of a firmware declaring notification `version`
/// (`iwl_fw_lookup_notif_ver(LEGACY_GROUP, UCODE_ALIVE_NTFY, 0)`).
pub fn decode(payload: &[u8], version: u8) -> Result<Alive, BadAlive> {
    let bad = BadAlive {
        version,
        len: payload.len() as u32,
    };
    if version >= 6 {
        if payload.len() < ALIVE_V7_SIZE || (version >= 8 && payload.len() < ALIVE_V8_SIZE) {
            return Err(bad);
        }
        let b = payload;
        Ok(Alive {
            status: le16(b, 0),
            flags: le16(b, 2),
            lmac: lmac(b, 4),
            lmac2: Some(lmac(b, 4 + LMAC_ALIVE_SIZE)),
            umac: umac(b, 4 + 2 * LMAC_ALIVE_SIZE),
            sku_id: [le32(b, 116), le32(b, 120), le32(b, 124)],
            imr: (le32(b, 140), le32(b, 136), le64(b, 128)),
            platform_id: (version >= 8).then(|| le64(b, ALIVE_V7_SIZE)),
        })
    } else if payload.len() == ALIVE_V3_SIZE {
        let b = payload;
        Ok(Alive {
            status: le16(b, 0),
            flags: le16(b, 2),
            lmac: lmac(b, 4),
            lmac2: None,
            umac: umac(b, 4 + LMAC_ALIVE_SIZE),
            sku_id: [0; 3],
            imr: (0, 0, 0),
            platform_id: None,
        })
    } else {
        Err(bad)
    }
}

/// Encode an alive notification (for models): `struct iwl_alive_ntf`
/// (version 8) when `v8`, else `struct iwl_alive_ntf_v3`. Returns the
/// bytes and the length used.
#[must_use]
pub fn encode(a: &Alive, v8: bool) -> ([u8; ALIVE_V8_SIZE], usize) {
    let mut b = [0u8; ALIVE_V8_SIZE];
    let p32 = |b: &mut [u8], o: usize, v: u32| b[o..o + 4].copy_from_slice(&v.to_le_bytes());
    let pl = |b: &mut [u8], o: usize, l: &LmacAlive| {
        p32(b, o, l.major);
        p32(b, o + 4, l.minor);
        b[o + 8] = l.ver_subtype;
        b[o + 9] = l.ver_type;
        p32(b, o + 16, l.error_event_table);
        p32(b, o + 20, l.log_event_table);
        p32(b, o + 36, l.scd_base);
    };
    let pu = |b: &mut [u8], o: usize, u: &UmacAlive| {
        p32(b, o, u.major);
        p32(b, o + 4, u.minor);
        p32(b, o + 8, u.error_info);
    };
    b[0..2].copy_from_slice(&a.status.to_le_bytes());
    b[2..4].copy_from_slice(&a.flags.to_le_bytes());
    pl(&mut b, 4, &a.lmac);
    if v8 {
        pl(&mut b, 4 + LMAC_ALIVE_SIZE, &a.lmac2.unwrap_or_default());
        pu(&mut b, 4 + 2 * LMAC_ALIVE_SIZE, &a.umac);
        for (i, s) in a.sku_id.iter().enumerate() {
            p32(&mut b, 116 + 4 * i, *s);
        }
        b[128..136].copy_from_slice(&a.imr.2.to_le_bytes());
        p32(&mut b, 136, a.imr.1);
        p32(&mut b, 140, a.imr.0);
        b[144..152].copy_from_slice(&a.platform_id.unwrap_or(0).to_le_bytes());
        (b, ALIVE_V8_SIZE)
    } else {
        pu(&mut b, 4 + LMAC_ALIVE_SIZE, &a.umac);
        (b, ALIVE_V3_SIZE)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn sizes() {
        assert_eq!(ALIVE_V3_SIZE, 68);
        assert_eq!(ALIVE_V7_SIZE, 144);
        assert_eq!(ALIVE_V8_SIZE, 152);
    }

    fn arb_lmac() -> impl Strategy<Value = LmacAlive> {
        (
            any::<u32>(),
            any::<u32>(),
            any::<u8>(),
            any::<u8>(),
            any::<u32>(),
            any::<u32>(),
            any::<u32>(),
        )
            .prop_map(|(major, minor, ver_subtype, ver_type, e, l, s)| LmacAlive {
                major,
                minor,
                ver_subtype,
                ver_type,
                error_event_table: e,
                log_event_table: l,
                scd_base: s,
            })
    }

    proptest! {
        #[test]
        fn round_trips(status in any::<u16>(), flags in any::<u16>(), l1 in arb_lmac(), l2 in arb_lmac(),
                       um in any::<u32>(), un in any::<u32>(), ue in any::<u32>(), sku in any::<[u32; 3]>(),
                       imr in any::<(u32, u32, u64)>(), pid in any::<u64>(), v8 in any::<bool>()) {
            let a = Alive {
                status, flags, lmac: l1, lmac2: v8.then_some(l2),
                umac: UmacAlive { major: um, minor: un, error_info: ue & !FW_ADDR_CACHE_CONTROL },
                sku_id: if v8 { sku } else { [0; 3] }, imr: if v8 { imr } else { (0, 0, 0) },
                platform_id: v8.then_some(pid),
            };
            let (b, n) = encode(&a, v8);
            prop_assert_eq!(decode(&b[..n], if v8 { 8 } else { 0 }), Ok(a));
        }

        #[test]
        fn decode_is_total(b in prop::collection::vec(any::<u8>(), 0..200), v in any::<u8>()) {
            if let Ok(a) = decode(&b, v) {
                prop_assert!(b.len() >= ALIVE_V3_SIZE);
                prop_assert_eq!(a.umac.error_info & FW_ADDR_CACHE_CONTROL, 0);
            }
        }
    }
}
