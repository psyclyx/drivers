//! Firmware WDI2 control, diagnostics and IPA header templates.
//! linux: fw-api/fw/{htt.h,wdi_ipa.h}, qcacld-3.0/core/dp/htt/htt_h2t.c
//! and txrx/ol_txrx_ipa.h, QCA_WIFI_3_0 layout.

use super::{Doorbells, Resources};
use crate::{Fault, Invalid, Result};
use eth::frame::{ETH_HLEN, ETH_P_IP, ETH_P_IPV6, Header};
use hw::ByteSource;

/// Byte offset of the Ethernet header in an IPA transmit template.
pub const ETHERNET: usize = 14;
/// Fragment header, vdev tag and Ethernet II.
pub const TX_HEADER: usize = ETHERNET + ETH_HLEN;
/// Ethernet II on reception.
pub const RX_HEADER: usize = ETH_HLEN;

/// Header for IPA routing. The accelerator inserts the packet length
/// at byte zero, little endian, with a 14-byte length adjustment. The
/// destination may be replaced in the accelerator's header table.
pub fn tx_header(vdev: u8, eth: Header) -> Result<[u8; TX_HEADER]> {
    if u32::from(vdev) >= crate::wmi::init::INTERFACES
        || !eth.src.is_valid()
        || !matches!(eth.ethertype, ETH_P_IP | ETH_P_IPV6)
    {
        return Err(Invalid::Parameter.into());
    }
    let mut b = [0; TX_HEADER];
    b[10] = vdev;
    b[ETHERNET..].copy_from_slice(&eth.encode());
    Ok(b)
}

// linux: htt_h2t_ipa_uc_rsc_cfg_msg. RX2 uses the same completion
// writeback for the final two fields, separate from the RX read word.
pub(super) fn configure(r: Resources, bells: Doorbells) -> [u8; 88] {
    let mut b = [0; 88];
    b[..4].copy_from_slice(&(8 | ((r.tx.len / 8 - 1) << 16)).to_le_bytes());
    b[12..16].copy_from_slice(&(r.tx.len / 8).to_le_bytes());
    b[40..44].copy_from_slice(&(r.rx.len / 16).to_le_bytes());
    b[68..72].copy_from_slice(&(r.returns.len / 8).to_le_bytes());
    for (off, addr) in [
        (4, r.tx.addr),
        (16, bells.tx),
        (24, r.indices.addr),
        (32, r.rx.addr),
        (44, r.rx_read()),
        (52, bells.rx),
        (60, r.returns.addr),
        (72, r.rx_done()),
        (80, r.rx_done()),
    ] {
        b[off..off + 8].copy_from_slice(&addr.0.to_le_bytes());
    }
    b
}

/// Operations with one corresponding HTT response. The firmware does
/// not supply sequence numbers. Serialize all operations on a target.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request {
    /// Stop consuming transmit buffers.
    SuspendTx,
    /// Enable the transmit completion path.
    ResumeTx,
    /// Stop producing ready receive descriptors.
    SuspendRx,
    /// Enable ready and return queues.
    ResumeRx,
    /// Sample ring and packet statistics.
    Stats,
    /// Sample IPv4 and IPv6 sharing counters and optionally clear them.
    Sharing(bool),
    /// Set a total byte threshold. Zero disables monitoring.
    Quota(u64),
}
impl Request {
    /// HTT_WDI_IPA_OPCODE value.
    pub const fn opcode(self) -> u16 {
        match self {
            Self::SuspendTx => 0,
            Self::ResumeTx => 1,
            Self::SuspendRx => 2,
            Self::ResumeRx => 3,
            Self::Stats => 4,
            Self::Sharing(_) => 5,
            Self::Quota(_) => 6,
        }
    }
    /// Encode the HTT message excluding its HTC envelope.
    #[must_use]
    pub fn encode(self, b: &mut [u8; 16]) -> usize {
        b[..4].copy_from_slice(&(9 | (u32::from(self.opcode()) << 16)).to_le_bytes());
        match self {
            Self::Sharing(clear) => {
                b[4..8].copy_from_slice(&u32::from(clear).to_le_bytes());
                8
            }
            Self::Quota(bytes) => {
                b[4..8].copy_from_slice(&u32::from(bytes != 0).to_le_bytes());
                b[8..].copy_from_slice(&bytes.to_le_bytes());
                16
            }
            _ => 4,
        }
    }
}

/// Packet and octet totals for one direction and IP version.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Count {
    /// Packets since the last reset.
    pub packets: u64,
    /// Octets since the last reset.
    pub bytes: u64,
}

/// WDI sharing counters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sharing {
    /// Receive IPv4.
    pub rx4: Count,
    /// Receive IPv6.
    pub rx6: Count,
    /// Transmit IPv4.
    pub tx4: Count,
    /// Transmit IPv6.
    pub tx6: Count,
}

/// WDI ring statistics. Preserve all diagnostic fields, including
/// truncated addresses and cached doorbells, as little-endian words
/// converted to host order. No field conveys DMA ownership to the CPU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stats {
    /// Words in wlan_wdi_ipa_dbg_stats_t order.
    pub words: [u32; 23],
}
impl Stats {
    /// TX enqueued and completed packet counts.
    pub const fn tx(&self) -> (u32, u32) {
        (self.words[5], self.words[6])
    }
    /// RX indications and buffer refills.
    pub const fn rx(&self) -> (u32, u32) {
        (self.words[17], self.words[18])
    }
    /// RX drops due to insufficient ring space and missing buffers.
    pub const fn drops(&self) -> (u32, u32) {
        (self.words[19], self.words[20])
    }
    /// Firmware suspend status, TX then RX.
    pub const fn suspended(&self) -> (bool, bool) {
        (self.words[7] != 0, self.words[21] != 0)
    }
}

/// Acknowledgement, counters or unsolicited quota indication.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Response {
    /// TX or RX suspension or resumption.
    Ack(Request),
    /// Ring statistics.
    Stats(Stats),
    /// Per-protocol counters.
    Sharing(Sharing),
    /// Threshold accepted or rejected, and accumulated octets.
    Quota(bool, u64),
    /// Unsolicited aggregate octet count on reaching the threshold.
    Reached(u64),
}
impl Response {
    /// Opcode in the HTT response header.
    pub const fn opcode(&self) -> u16 {
        match self {
            Self::Ack(req) => req.opcode(),
            Self::Stats(_) => 4,
            Self::Sharing(_) => 5,
            Self::Quota(..) => 6,
            Self::Reached(_) => 7,
        }
    }
    /// Validate the complete outer and operation-specific payload lengths.
    /// linux: htt_t2h.c, htt_wdi_ipa_op_response_t.
    pub fn parse(b: &[u8]) -> Result<Self> {
        let malformed = Fault::Htt(0x14);
        if b.len() < 8 || b[0] != 0x14 || usize::from(b.u16_at(4)) != b.len() - 8 {
            return Err(malformed.into());
        }
        let payload = &b[8..];
        let count = |off| Count {
            packets: payload.u64_at(off),
            bytes: payload.u64_at(off + 8),
        };
        Ok(match (b.u16_at(2), payload.len()) {
            (0, 0) => Self::Ack(Request::SuspendTx),
            (1, 0) => Self::Ack(Request::ResumeTx),
            (2, 0) => Self::Ack(Request::SuspendRx),
            (3, 0) => Self::Ack(Request::ResumeRx),
            (4, 92) => Self::Stats(Stats {
                words: core::array::from_fn(|i| payload.u32_at(i * 4)),
            }),
            (5, 64) => Self::Sharing(Sharing {
                rx4: count(0),
                rx6: count(16),
                tx4: count(32),
                tx6: count(48),
            }),
            (6, 12) if payload[0] <= 1 => Self::Quota(payload[0] != 0, payload.u64_at(4)),
            (7, 8) => Self::Reached(payload.u64_at(0)),
            _ => return Err(malformed.into()),
        })
    }
}
