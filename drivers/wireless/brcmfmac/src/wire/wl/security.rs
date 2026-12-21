//! Station security parameters and key envelopes.
//! linux: `wl_cfg80211.c` wl_set_auth_type, wl_set_wsec,
//! wl_set_key_mgmt, wl_cfg80211_set_wsec_info_algos and
//! wl_cfg80211_add_key. Layouts from `include/wlioctl.h`.
use crate::{Invalid, Result};
use eth::MacAddr;
use wlan::rsn::{MFPC, MFPR, Rsn, Suite, akm, cipher};

fn data_cipher(suite: Suite) -> Result<(u32, usize)> {
    match suite {
        cipher::CCMP => Ok((4, 16)),
        cipher::GCMP => Ok((14, 16)),
        cipher::CCMP_256 => Ok((15, 32)),
        cipher::GCMP_256 => Ok((16, 32)),
        _ => Err(Invalid::Security.into()),
    }
}
fn management_cipher(suite: Suite) -> Result<(u32, usize)> {
    match suite {
        cipher::BIP_CMAC => Ok((13, 16)),
        cipher::BIP_CMAC_256 => Ok((17, 32)),
        cipher::BIP_GMAC => Ok((18, 16)),
        cipher::BIP_GMAC_256 => Ok((19, 32)),
        _ => Err(Invalid::Security.into()),
    }
}
fn wpa_auth(suite: Suite) -> Result<u32> {
    Ok(match suite {
        akm::EAP => 0x40,
        akm::PSK => 0x80,
        akm::EAP_SHA256 => 0x1000,
        akm::PSK_SHA256 => 0x8000,
        akm::FT_EAP => 0x4040,
        akm::FT_PSK => 0x4080,
        akm::SAE => 0x40000,
        akm::FT_SAE => 0x44000,
        akm::OWE => 0x0010_0000,
        _ => return Err(Invalid::Security.into()),
    })
}

/// Derived firmware values for a station requesting an open network
/// or an explicit choice of RSN suites.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Settings {
    /// `auth` selector, open-system or SAE.
    pub auth: u32,
    /// `wpa_auth` selector including FT capability.
    pub wpa_auth: u32,
    /// `wsec` encryption bit mask.
    pub wsec: u32,
    /// `mfp` mode.
    pub mfp: u32,
    /// Enabled cryptographic algorithms.
    pub algos: u32,
    /// Explicit group management selector.
    pub bip: Option<Suite>,
}
impl Settings {
    /// Pass an entire association RSN IE, including the ID and length.
    /// An empty slice explicitly requests an open network. Reject
    /// ambiguous lists of alternatives and unsupported ciphers.
    pub fn association(ie: &[u8]) -> Result<Self> {
        if ie.is_empty() {
            return Ok(Self {
                auth: 0,
                wpa_auth: 0,
                wsec: 0,
                mfp: 0,
                algos: 0,
                bip: None,
            });
        }
        let [48, n, body @ ..] = ie else {
            return Err(Invalid::Security.into());
        };
        if usize::from(*n) != body.len() {
            return Err(Invalid::Security.into());
        }
        let rsn = Rsn::parse(body).map_err(|_| Invalid::Security)?;
        if rsn.pairwise().len() != 1 || rsn.akm().len() != 1 {
            return Err(Invalid::Security.into());
        }
        let pair = rsn.pairwise().next().ok_or(Invalid::Security)?;
        let suite = rsn.akm().next().ok_or(Invalid::Security)?;
        let mfp = if rsn.capabilities & MFPR != 0 {
            2
        } else {
            u32::from(rsn.capabilities & MFPC != 0)
        };
        let sae = matches!(suite, akm::SAE | akm::FT_SAE);
        if (sae || suite == akm::OWE || rsn.management.is_some()) && mfp == 0 {
            return Err(Invalid::Security.into());
        }
        if let Some(bip) = rsn.management {
            management_cipher(bip)?;
        }
        Ok(Self {
            auth: if sae { 3 } else { 0 },
            wpa_auth: wpa_auth(suite)?,
            wsec: 4,
            mfp,
            algos: (1 << data_cipher(pair)?.0) | (1 << data_cipher(rsn.group)?.0),
            bip: rsn.management,
        })
    }
    /// Algorithm XTLV for `wsec_info` v1. The mask also clears prior
    /// AES cipher choices during a network switch.
    pub fn wsec_info(self) -> [u8; 16] {
        let mut out = [0; 16];
        out[..8].copy_from_slice(&[1, 0, 0, 1, 6, 1, 8, 0]);
        out[8..12].copy_from_slice(&self.algos.to_le_bytes());
        let mask: u32 = (1 << 4) | (1 << 14) | (1 << 15) | (1 << 16);
        out[12..].copy_from_slice(&mask.to_le_bytes());
        out
    }
}

/// Credentials for the firmware supplicant. No formatted output is
/// implemented. Clear caller storage according to platform policy.
#[derive(Clone, Copy)]
pub enum Master<'a> {
    /// Pairwise master key.
    Pmk(&'a [u8; 32]),
    /// WPA2 passphrase.
    Passphrase(&'a [u8]),
    /// SAE password.
    Sae(&'a [u8]),
}
impl Master<'_> {
    /// Number of bytes in `wsec_pmk_t` without optional TLVs.
    pub const LEN: usize = 262;
    /// Fill the key structure. No key bytes are copied on error.
    pub fn encode(self, out: &mut [u8; Master::LEN]) -> Result<()> {
        let (flags, key): (u16, &[u8]) = match self {
            Self::Pmk(p) => (0, p),
            Self::Passphrase(p) if (8..=63).contains(&p.len()) => (1, p),
            Self::Sae(p) if (1..=256).contains(&p.len()) => (2, p),
            _ => return Err(Invalid::Security.into()),
        };
        out.fill(0);
        out[..2].copy_from_slice(&(key.len() as u16).to_le_bytes());
        out[2..4].copy_from_slice(&flags.to_le_bytes());
        out[4..4 + key.len()].copy_from_slice(key);
        Ok(())
    }
}

/// Temporal key installation and removal for an external supplicant.
/// Indices 0 through 3 are data keys, 4 through 7 are management keys.
#[derive(Clone, Copy)]
pub struct Key<'a> {
    /// Key index.
    pub index: u8,
    /// Unicast peer for pairwise keys. Group keys use `None`.
    pub peer: Option<MacAddr>,
    /// Installation parameters, or `None` to delete.
    pub install: Option<Install<'a>>,
}
/// Borrowed temporal key material.
#[derive(Clone, Copy)]
pub struct Install<'a> {
    /// Cipher suite.
    pub cipher: Suite,
    /// Key bytes matching the cipher length.
    pub bytes: &'a [u8],
    /// Initial receive sequence number, least significant byte first.
    pub sequence: Option<[u8; 6]>,
}
impl Key<'_> {
    /// Size of the `wl_wsec_key_t` structure.
    pub const LEN: usize = 164;
    /// Fill a key request. Drain any pending EAPOL TX before submitting.
    pub fn encode(self, out: &mut [u8; Key::LEN]) -> Result<()> {
        if self.index > 7 || self.peer.is_some_and(|p| !p.is_valid() || self.index > 3) {
            return Err(Invalid::Security.into());
        }
        out.fill(0);
        out[0] = self.index;
        if let Some(peer) = self.peer {
            out[156..162].copy_from_slice(&peer.0);
        }
        if let Some(install) = self.install {
            let (algorithm, len) = if self.index <= 3 {
                data_cipher(install.cipher)?
            } else {
                management_cipher(install.cipher)?
            };
            if len != install.bytes.len() {
                return Err(Invalid::Security.into());
            }
            out[4] = len as u8;
            out[8..8 + len].copy_from_slice(install.bytes);
            out[112..116].copy_from_slice(&algorithm.to_le_bytes());
            out[116] = 2;
            if let Some(seq) = install.sequence {
                out[132] = 1;
                out[140..144].copy_from_slice(&seq[2..]);
                out[144..146].copy_from_slice(&seq[..2]);
            }
        }
        Ok(())
    }
}
