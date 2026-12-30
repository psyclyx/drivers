//! WMI management transport for firmware reporting MGMT_TX_WMI.
//!
//! linux: ath10k_wmi_tlv_op_gen_mgmt_tx_send,
//! ath10k_wmi_tlv_op_pull_mgmt_rx_ev, ath10k_wmi_tlv_op_pull_mgmt_tx_compl_ev
//! and ath10k_wmi_tlv_op_pull_mgmt_tx_bundle_compl_ev.
use super::{
    Command, Message, PARAM, checked_vdev,
    ids::{cmd, tag},
    malformed,
};
use crate::{Result, ce::valid_range, error::PROTOCOL};
use hw::{ByteSource, Segment};
use qca_fw::wmi::{
    Tlvs,
    tag::{ARRAY_BYTE, ARRAY_UINT32},
};
use wlan::frame::Frame;

/// Maximum concurrent WMI management descriptors.
pub const DESCRIPTORS: u32 = 50;

/// A mapped MLME request. The host supplies the 802.11 frame without
/// FCS, with any required cipher trailer space, and a synchronized
/// mapping of the same bytes. Pin through completion or remote reset.
#[derive(Debug, Clone, Copy)]
pub struct Packet<'a> {
    /// Source interface.
    pub vdev: u8,
    /// Mapped packet.
    pub mapping: Segment,
    /// Bytes covered by the mapping, excluding any alignment padding.
    pub frame: &'a [u8],
}
impl Packet<'_> {
    /// Encode MGMT_TX_SEND with the original packet address and a padded
    /// prefix of up to 64 bytes.
    pub fn encode(self, out: &mut [u8], id: u32) -> Result<usize> {
        let control = Frame::parse(self.frame).map_err(|_| PARAM)?.control();
        let n = self.frame.len();
        if !(control.kind() == 0 || control.kind() == 2 && matches!(control.subtype(), 4 | 12))
            || id >= DESCRIPTORS
            || n > u16::MAX as usize
            || n > self.mapping.len as usize
            || !valid_range(self.mapping.addr, n)
        {
            return Err(PARAM);
        }
        let addr = self.mapping.addr.0;
        let len = n.min(64);
        let mut w = Command::new(out, cmd::MGMT_TX_SEND)?;
        w.words(
            tag::MGMT_TX_CMD,
            &[
                checked_vdev(self.vdev)?,
                id,
                0,
                addr as u32,
                (addr >> 32) as u32,
                n as u32,
                len.next_multiple_of(4) as u32,
            ],
        )?;
        w.bytes(ARRAY_BYTE, &self.frame[..len])?;
        Ok(w.finish())
    }
}

/// Management receive with the padding removed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Received<'a> {
    /// Channel number.
    pub channel: u32,
    /// Signal-to-noise ratio.
    pub snr: i32,
    /// Rate reported by the target.
    pub rate: u32,
    /// WMI PHY mode.
    pub mode: u32,
    /// Hardware reception flags, including possible errors.
    pub status: u32,
    /// Signal strengths for up to four chains.
    pub rssi: [i32; 4],
    /// Received MAC bytes.
    pub bytes: &'a [u8],
}
impl<'a> Received<'a> {
    pub(super) fn parse(msg: Message<'a>) -> Result<Self> {
        let v = msg.value(tag::MGMT_RX_HDR, 40)?;
        let n = v.u32_at(16) as usize;
        Ok(Self {
            channel: v.u32_at(0),
            snr: v.u32_at(4).cast_signed(),
            rate: v.u32_at(8),
            mode: v.u32_at(12),
            status: v.u32_at(20),
            rssi: core::array::from_fn(|i| v.u32_at(24 + 4 * i).cast_signed()),
            bytes: &msg.value(ARRAY_BYTE, n)?[..n],
        })
    }
    /// Deliver only frames with successful CRC, decryption, MIC and
    /// key-cache status, and a complete management header.
    pub fn frame(self) -> Result<Frame<'a>> {
        if self.status & 0x39 != 0 {
            return Err(crate::Fault::Packet(crate::Flaw::Management(self.status)).into());
        }
        let f = Frame::parse(self.bytes).map_err(|_| PROTOCOL)?;
        if f.control().kind() != 0 {
            return Err(PROTOCOL);
        }
        Ok(f)
    }
}

/// One management TX completion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// Descriptor now released by the target.
    pub id: u32,
    /// Firmware status.
    pub status: u32,
    /// Air transmission identifier if present.
    pub ppdu: Option<u32>,
    /// Reported ACK signal strength, when negotiated.
    pub rssi: Option<i32>,
}
impl Completion {
    pub(super) fn parse(msg: Message<'_>) -> Result<Self> {
        let v = msg.value(tag::MGMT_TX_COMPL_EVENT, 16)?;
        Ok(Self {
            id: v.u32_at(0),
            status: v.u32_at(4),
            ppdu: Some(v.u32_at(12)),
            rssi: (v.len() >= 20).then(|| v.u32_at(16).cast_signed()),
        })
    }
}

/// A group of completion reports. Each array has an independently
/// checked length, including any optional PPDU and RSSI arrays.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Batch<'a> {
    count: usize,
    arrays: [&'a [u8]; 4],
}
impl<'a> Batch<'a> {
    pub(super) fn parse(msg: Message<'a>) -> Result<Self> {
        let n = msg.value(tag::MGMT_TX_COMPL_BUNDLE_EVENT, 4)?.u32_at(0);
        if n == 0 || n > DESCRIPTORS {
            return Err(PROTOCOL);
        }
        let count = n as usize;
        let mut out = Self {
            count,
            arrays: [&[]; 4],
        };
        let mut i = 0;
        for item in Tlvs::new(msg.body) {
            let v = item.map_err(malformed)?;
            if v.tag != ARRAY_UINT32 || i == 4 {
                continue;
            }
            if v.value.len() != count * 4 && (i < 2 || !v.value.is_empty()) {
                return Err(PROTOCOL);
            }
            out.arrays[i] = v.value;
            i += 1;
        }
        if i < 2 {
            return Err(PROTOCOL);
        }
        Ok(out)
    }
    /// Completions in firmware order.
    pub fn records(self) -> impl ExactSizeIterator<Item = Completion> + 'a {
        let [ids, status, ppdu, rssi] = self.arrays;
        (0..self.count).map(move |i| Completion {
            id: ids.u32_at(i * 4),
            status: status.u32_at(i * 4),
            ppdu: (!ppdu.is_empty()).then(|| ppdu.u32_at(i * 4)),
            rssi: (!rssi.is_empty()).then(|| rssi.u32_at(i * 4).cast_signed()),
        })
    }
}
