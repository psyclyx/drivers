//! IEEE 802.11 robust security network element.
//! linux: `include/linux/ieee80211.h` WLAN_CIPHER_SUITE_*,
//! WLAN_AKM_SUITE_* and `net/wireless/util.c`.
use crate::{Error, Result};
use hw::ByteSource;

/// On-wire suite selector. The three-byte OUI is followed by the
/// type. The numeric representation uses network byte order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Suite(pub u32);
impl Suite {
    /// IEEE OUI selector.
    pub const fn ieee(code: u8) -> Self {
        Self(0x000f_ac00 | code as u32)
    }
}
/// Cipher suite constants.
pub mod cipher {
    use super::Suite;
    /// CCMP-128.
    pub const CCMP: Suite = Suite::ieee(4);
    /// Group management BIP-CMAC-128.
    pub const BIP_CMAC: Suite = Suite::ieee(6);
    /// GCMP-128.
    pub const GCMP: Suite = Suite::ieee(8);
    /// GCMP-256.
    pub const GCMP_256: Suite = Suite::ieee(9);
    /// CCMP-256.
    pub const CCMP_256: Suite = Suite::ieee(10);
    /// BIP-GMAC-128.
    pub const BIP_GMAC: Suite = Suite::ieee(11);
    /// BIP-GMAC-256.
    pub const BIP_GMAC_256: Suite = Suite::ieee(12);
    /// BIP-CMAC-256.
    pub const BIP_CMAC_256: Suite = Suite::ieee(13);
}
/// Authentication and key management selectors.
pub mod akm {
    use super::Suite;
    /// 802.1X.
    pub const EAP: Suite = Suite::ieee(1);
    /// Pre-shared key.
    pub const PSK: Suite = Suite::ieee(2);
    /// FT over 802.1X.
    pub const FT_EAP: Suite = Suite::ieee(3);
    /// FT over PSK.
    pub const FT_PSK: Suite = Suite::ieee(4);
    /// SHA-256 with 802.1X.
    pub const EAP_SHA256: Suite = Suite::ieee(5);
    /// SHA-256 with PSK.
    pub const PSK_SHA256: Suite = Suite::ieee(6);
    /// SAE.
    pub const SAE: Suite = Suite::ieee(8);
    /// FT over SAE.
    pub const FT_SAE: Suite = Suite::ieee(9);
    /// Opportunistic Wireless Encryption.
    pub const OWE: Suite = Suite::ieee(18);
}
/// Management frame protection required.
pub const MFPR: u16 = 1 << 6;
/// Management frame protection supported.
pub const MFPC: u16 = 1 << 7;

fn take<'a>(body: &mut &'a [u8], count: usize) -> Result<&'a [u8]> {
    let (part, rest) = body.split_at_checked(count).ok_or(Error::Short)?;
    *body = rest;
    Ok(part)
}
fn counted<'a>(body: &mut &'a [u8], size: usize, empty: bool) -> Result<&'a [u8]> {
    let count = take(body, 2)?.u16_at(0);
    if count == 0 && !empty {
        return Err(Error::Malformed);
    }
    take(body, usize::from(count) * size)
}
fn suite(bytes: &[u8]) -> Suite {
    Suite(u32::from_be_bytes(bytes.array_at(0)))
}

/// Borrowed, validated RSN body with explicit group cipher, pairwise
/// suite list and AKM list. Optional trailing fields may be omitted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rsn<'a> {
    /// Group data cipher.
    pub group: Suite,
    pairwise: &'a [u8],
    akm: &'a [u8],
    /// Capability flags, zero when absent.
    pub capabilities: u16,
    pmkids: &'a [u8],
    /// Group management cipher if present.
    pub management: Option<Suite>,
}
impl<'a> Rsn<'a> {
    /// Parse the body without the element ID and length.
    pub fn parse(mut bytes: &'a [u8]) -> Result<Self> {
        if take(&mut bytes, 2)?.u16_at(0) != 1 {
            return Err(Error::Unsupported);
        }
        let group = suite(take(&mut bytes, 4)?);
        let pairwise = counted(&mut bytes, 4, false)?;
        let akm = counted(&mut bytes, 4, false)?;
        let capabilities = if bytes.is_empty() {
            0
        } else {
            take(&mut bytes, 2)?.u16_at(0)
        };
        if capabilities & MFPR != 0 && capabilities & MFPC == 0 {
            return Err(Error::Malformed);
        }
        let pmkids = if bytes.is_empty() {
            &[][..]
        } else {
            counted(&mut bytes, 16, true)?
        };
        let management = if bytes.is_empty() {
            None
        } else {
            Some(suite(take(&mut bytes, 4)?))
        };
        if !bytes.is_empty() {
            return Err(Error::Malformed);
        }
        Ok(Self {
            group,
            pairwise,
            akm,
            capabilities,
            pmkids,
            management,
        })
    }
    /// Pairwise data ciphers.
    pub fn pairwise(&self) -> impl ExactSizeIterator<Item = Suite> + '_ {
        self.pairwise
            .as_chunks::<4>()
            .0
            .iter()
            .map(|item| suite(item))
    }
    /// Authentication and key management schemes.
    pub fn akm(&self) -> impl ExactSizeIterator<Item = Suite> + '_ {
        self.akm.as_chunks::<4>().0.iter().map(|item| suite(item))
    }
    /// PMKIDs, each exactly 16 bytes.
    pub fn pmkids(&self) -> impl ExactSizeIterator<Item = &'a [u8; 16]> + '_ {
        self.pmkids.as_chunks::<16>().0.iter()
    }
}

/// Encode an association request selecting one pairwise cipher and
/// one AKM. The optional management cipher follows a zero PMKID count.
pub fn write(
    group: Suite,
    pairwise: Suite,
    akm: Suite,
    capabilities: u16,
    management: Option<Suite>,
    out: &mut [u8],
) -> Result<usize> {
    if capabilities & MFPR != 0 && capabilities & MFPC == 0 {
        return Err(Error::Malformed);
    }
    let n = if management.is_some() { 26 } else { 20 };
    let bytes = out.get_mut(..n).ok_or(Error::Space)?;
    bytes[..2].copy_from_slice(&1u16.to_le_bytes());
    bytes[2..6].copy_from_slice(&group.0.to_be_bytes());
    bytes[6..8].copy_from_slice(&1u16.to_le_bytes());
    bytes[8..12].copy_from_slice(&pairwise.0.to_be_bytes());
    bytes[12..14].copy_from_slice(&1u16.to_le_bytes());
    bytes[14..18].copy_from_slice(&akm.0.to_be_bytes());
    bytes[18..20].copy_from_slice(&capabilities.to_le_bytes());
    if let Some(m) = management {
        bytes[20..22].fill(0);
        bytes[22..26].copy_from_slice(&m.0.to_be_bytes());
    }
    Ok(n)
}
