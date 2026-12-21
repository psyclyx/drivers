//! Header templates and processing contexts. linux:
//! ipahal_cp_proc_ctx_to_hw_buff_v3 and ipa_hw_hdr_proc_ctx_tlv.
use crate::{Error, Result};
use hw::BusAddr;
/// Context address granularity in routing rules.
pub const SIZE: usize = 32;
/// Layer 2 tunneling encapsulation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Add {
    /// Retain Ethernet header.
    pub retained: bool,
    /// IPv6 inner payload.
    pub input_v6: bool,
    /// IPv6 outer header.
    pub output_v6: bool,
    /// Outer processing pass.
    pub second: bool,
}

/// Layer 2 tunneling decapsulation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Remove {
    /// Header bytes removed.
    pub length: u8,
    /// Retain Ethernet header.
    pub retained: bool,
    /// Optional packet-size field offset.
    pub size: Option<u8>,
    /// Header byte order.
    pub little_endian: bool,
}

/// Ethernet rewrite with VLAN priority mapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ethernet {
    /// Input MAC header negative offset.
    pub input: u8,
    /// Output MAC header negative offset.
    pub output: u8,
    /// Derive the output priority from DSCP.
    pub priority: bool,
}

/// Header processing command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Processing {
    /// Template only.
    Insert,
    /// Rewrite 802.3 to 802.3.
    Ethernet802,
    /// Convert 802.3 to Ethernet II.
    ToEthernetIi,
    /// Convert Ethernet II to 802.3.
    To802,
    /// Rewrite Ethernet II to Ethernet II.
    EthernetIi,
    /// Add an L2TP header.
    L2tpAdd(Add),
    /// Remove an L2TP header.
    L2tpRemove(Remove),
    /// Encapsulate L2TP over UDP.
    L2tpUdpAdd(Add),
    /// Decapsulate L2TP over UDP.
    L2tpUdpRemove(Remove),
    /// Extended Ethernet II conversion.
    Extended(Ethernet),
    /// Apply DSCP mapping.
    Dscp,
}

impl Processing {
    const fn code(self) -> u16 {
        match self {
            Self::Insert => 0,
            Self::Ethernet802 => 6,
            Self::ToEthernetIi => 7,
            Self::To802 => 8,
            Self::EthernetIi => 9,
            Self::L2tpAdd(_) => 10,
            Self::L2tpRemove(_) => 11,
            Self::L2tpUdpAdd(_) => 12,
            Self::L2tpUdpRemove(_) => 13,
            Self::Extended(_) => 14,
            Self::Dscp => 16,
        }
    }
    fn word(self) -> Result<Option<u32>> {
        let word = match self {
            Self::L2tpAdd(a) | Self::L2tpUdpAdd(a) => {
                u32::from(a.retained)
                    | (u32::from(a.input_v6) << 1)
                    | (u32::from(a.output_v6) << 2)
                    | (u32::from(a.second) << 3)
            }
            Self::L2tpRemove(r) | Self::L2tpUdpRemove(r) => {
                let offset = r.size.unwrap_or_default();
                if offset >= 64 {
                    return Err(Error::Range);
                }
                u32::from(r.length)
                    | (u32::from(r.retained) << 8)
                    | (u32::from(r.size.is_some()) << 9)
                    | (u32::from(offset) << 10)
                    | (u32::from(r.little_endian) << 16)
            }
            Self::Extended(e) => {
                u32::from(e.input) | (u32::from(e.output) << 8) | (u32::from(e.priority) << 16)
            }
            _ => return Ok(None),
        };
        Ok(Some(word))
    }
}
/// Header descriptor and optional microcontroller operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Context {
    /// Template bus address.
    pub address: BusAddr,
    /// Template byte count.
    pub length: u16,
    /// Header processing.
    pub action: Processing,
}

impl Context {
    /// One context slot. All unused bytes including the terminator are zero.
    pub fn encode(self) -> Result<[u8; SIZE]> {
        if self.address.0.checked_add(u64::from(self.length)).is_none() {
            return Err(Error::Address);
        }
        let mut out = [0; SIZE];
        out[..2].copy_from_slice(&[1, 2]);
        out[2..4].copy_from_slice(&self.length.to_le_bytes());
        out[4..12].copy_from_slice(&self.address.0.to_le_bytes());
        let code = self.action.code();
        if code != 0 {
            out[12] = 3;
            out[14..16].copy_from_slice(&code.to_le_bytes());
            if let Some(value) = self.action.word()? {
                out[13] = 1;
                out[16..20].copy_from_slice(&value.to_le_bytes());
            }
        }
        Ok(out)
    }
}
/// Pack a header template at the next four-byte offset. The returned
/// offset fits a direct route's nine-bit header selector.
pub fn append(dst: &mut [u8], used: &mut usize, header: &[u8]) -> Result<u16> {
    let offset = used.checked_add(3).ok_or(Error::Capacity)? & !3;
    if header.is_empty()
        || offset / 4 >= 512
        || offset > dst.len()
        || header.len() > dst.len() - offset
    {
        return Err(Error::Capacity);
    }
    let end = offset + header.len();
    dst[*used..offset].fill(0);
    dst[offset..end].copy_from_slice(header);
    *used = end;
    Ok(offset as u16)
}
