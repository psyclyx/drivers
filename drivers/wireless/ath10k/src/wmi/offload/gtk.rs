//! Firmware group key refresh using caller-supplied session material.
//! linux: wmi_unified_pmo_tlv.c send_gtk_offload_cmd_tlv,
//! fill_fils_tlv_params and extract_gtk_rsp_event_tlv.
use super::{Command, PARAM, Result, cmd, tag};

/// Maximum concurrent vdev refresh owners per WMI INIT.
pub const GTK_PORTS: usize = 2;

/// Group key refresh. The caller owns the negotiated session material.
/// Keys are borrowed only through submission. No [`core::fmt::Debug`]
/// implementation exposes them. Clear scratch after direct encoding.
#[derive(Clone, Copy)]
pub enum Gtk<'a> {
    /// Enable with 16-byte KEK and KCK, plus the current replay counter.
    Enable {
        /// Encryption key.
        kek: &'a [u8; 16],
        /// Confirmation key.
        kck: &'a [u8; 16],
        /// Numeric replay counter in host order.
        replay: u64,
    },
    /// Fast Initial Link Setup with an extended encryption key.
    Fils {
        /// 16 to 64 bytes.
        kek: &'a [u8],
        /// Confirmation key.
        kck: &'a [u8; 16],
        /// Numeric replay counter in host order.
        replay: u64,
    },
    /// Stop firmware rekeying.
    Disable,
    /// Read refresh count and replay counter after wake.
    Status,
}

impl Gtk<'_> {
    pub(crate) const fn active(self) -> bool {
        matches!(self, Self::Enable { .. } | Self::Fils { .. })
    }
    pub(super) fn encode(self, out: &mut [u8], id: u32) -> Result<usize> {
        let extended = matches!(self, Self::Fils { .. });
        let flags: u32 = match self {
            Self::Disable => 2 << 24,
            Self::Status => 4 << 24,
            _ => 1 << 24,
        };
        if let Self::Fils { kek, .. } = self
            && !(16..=64).contains(&kek.len())
        {
            return Err(PARAM);
        }
        // Preflight all lengths before the first key byte is copied.
        if out.len() < if extended { 164 } else { 56 } {
            return Err(crate::Invalid::Space.into());
        }
        let mut w = Command::new(out, cmd::GTK_OFFLOAD)?;
        let fixed = w.reserve(tag::GTK_OFFLOAD_CMD, 48)?;
        fixed[..4].copy_from_slice(&id.to_le_bytes());
        fixed[4..8].copy_from_slice(&flags.to_le_bytes());
        let (kek, kck, replay) = match self {
            Self::Enable { kek, kck, replay } => (&kek[..], kck, replay),
            Self::Fils { kek, kck, replay } => (kek, kck, replay),
            Self::Disable | Self::Status => return Ok(w.finish()),
        };
        fixed[8..24].copy_from_slice(&kek[..16]);
        fixed[24..40].copy_from_slice(kck);
        fixed[40..].copy_from_slice(&replay.to_le_bytes());
        if extended {
            let mut array = w.array(104)?;
            let b = array.reserve(tag::GTK_OFFLOAD_EXTENDED_TLV_PARAM, 100)?;
            b[..4].copy_from_slice(&id.to_le_bytes());
            b[4..8].copy_from_slice(&flags.to_le_bytes());
            b[8..12].copy_from_slice(&(kek.len() as u32).to_le_bytes());
            b[12..12 + kek.len()].copy_from_slice(kek);
            b[76..92].copy_from_slice(kck);
            b[92..100].copy_from_slice(&replay.to_le_bytes());
        }
        Ok(w.finish())
    }
}

/// Refresh state. Key-bearing optional extensions in the received
/// event remain in the caller's workspace and should be cleared.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Refresh {
    /// Virtual device.
    pub vdev: u8,
    /// Firmware status flags.
    pub flags: u32,
    /// Successful refreshes since installation.
    pub count: u32,
    /// Numeric replay counter. Convert to big endian for EAPOL.
    pub replay: u64,
}
