//! Diagnostic event subscriptions and packet telemetry.
//! linux: wmi-tlv.c ath10k_wmi_tlv_event_diag_data and
//! ath10k_wmi_tlv_op_gen_pktlog_enable, qcacld-3.0/uapi/linux/pktlog_ac_fmt.h,
//! wmi_unified_tlv.c WMI_DIAG_EVENT_LOG_CONFIG_CMDID.
use super::{
    Command, Message, PARAM,
    ids::{cmd, tag},
    single,
};
use crate::{Result, error::PROTOCOL};
use hw::ByteSource;
use qca_fw::wmi::tag::{ARRAY_BYTE, ARRAY_UINT32};

hw::flags! {
    /// Packet log event selection.
    pub struct Filter(u32){
        /// RX.
        RX=0,"WMI_PKTLOG_EVENT_RX";
        /// TX.
        TX=1,"WMI_PKTLOG_EVENT_TX";
        /// Rate selection.
        CHOOSE=2,"WMI_PKTLOG_EVENT_RCF";
        /// Rate control feedback.
        UPDATE=3,"WMI_PKTLOG_EVENT_RCU";
        /// Smart antenna.
        ANTENNA=5,"WMI_PKTLOG_EVENT_SMART_ANTENNA";
        /// Firmware-defined events.
        SOFTWARE=6,"WMI_PKTLOG_EVENT_SW";
        /// PHY statistics.
        PHY=7,"WMI_PKTLOG_EVENT_PHY";
        /// Beamforming feedback.
        FEEDBACK=8,"WMI_PKTLOG_EVENT_CBF";
        /// Hybrid TX monitoring.
        HYBRID=9,"WMI_PKTLOG_EVENT_HYBRID_TX";
    }
}
/// Select packet telemetry on one radio.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PacketLog {
    /// Target radio ID.
    pub radio: u32,
    /// An empty mask disables telemetry.
    pub filter: Filter,
}
impl PacketLog {
    /// Enable selected packet records or disable the log.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        if self.filter.0 & !0x3ef != 0 {
            return Err(PARAM);
        }
        if self.filter.is_empty() {
            single(
                out,
                cmd::PDEV_PKTLOG_DISABLE,
                tag::PDEV_PKTLOG_DISABLE_CMD,
                &[self.radio],
            )
        } else {
            single(
                out,
                cmd::PDEV_PKTLOG_ENABLE,
                tag::PDEV_PKTLOG_ENABLE_CMD,
                &[self.radio, self.filter.0, 0],
            )
        }
    }
}
/// Select the negotiated target packet header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Layout {
    /// Original 12-byte ath10k packet header.
    Legacy,
    /// 16-byte header with an extra type-specific word.
    Specific,
    /// 16-byte header with separate MAC and type bytes.
    Helium,
}
/// Payload of one HTC packet-log message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packet<'a> {
    /// Target flags.
    pub flags: u16,
    /// Number of missed reports.
    pub missed: u16,
    /// Target-defined log type.
    pub kind: u16,
    /// Optional MAC instance.
    pub radio: Option<u8>,
    /// Firmware timestamp.
    pub timestamp: u32,
    /// Optional type-specific metadata.
    pub specific: Option<u32>,
    /// Unpadded packet payload.
    pub payload: &'a [u8],
}
impl<'a> Packet<'a> {
    /// Decode one [`crate::Rx::Log`] frame. Accept up to three bytes
    /// of alignment padding.
    pub fn parse(bytes: &'a [u8], layout: Layout) -> Result<Self> {
        let helium = layout == Layout::Helium;
        let extended = layout != Layout::Legacy;
        let data = bytes
            .get(if extended { 16.. } else { 12.. })
            .ok_or(PROTOCOL)?;
        let len = usize::from(bytes.u16_at(6));
        if data.len() < len || data.len() > len.next_multiple_of(4) {
            return Err(PROTOCOL);
        }
        Ok(Self {
            flags: bytes.u16_at(0),
            missed: bytes.u16_at(2),
            kind: if helium {
                u16::from(bytes[4])
            } else {
                bytes.u16_at(4)
            },
            radio: helium.then_some(bytes[5]),
            timestamp: bytes.u32_at(8),
            specific: extended.then(|| bytes.u32_at(12)),
            payload: &data[..len],
        })
    }
}
/// Diagnostic topic identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Topic {
    /// Firmware numeric identifier.
    pub id: u16,
    /// True for a log, false for an event.
    pub log: bool,
}
/// One advertised diagnostic capability.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capability {
    /// Identity used when configuring the topic.
    pub topic: Topic,
    /// High-frequency topic.
    pub frequent: bool,
    /// Extended framework topic.
    pub extended: bool,
}
/// Advertised topics for subscription.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Topics<'a>(&'a [u8]);
impl<'a> Topics<'a> {
    pub(super) fn parse(m: Message<'a>) -> Result<Self> {
        let n = m.value(tag::DIAG_EVENT_LOG_SUPPORTED_EVENT, 4)?.u32_at(0);
        let bytes = m.value(ARRAY_UINT32, 0)?;
        if n.checked_mul(4) != Some(bytes.len() as u32) {
            return Err(PROTOCOL);
        }
        Ok(Self(bytes))
    }
    /// Available topics in advertisement order.
    pub fn records(self) -> impl ExactSizeIterator<Item = Capability> + 'a {
        self.0.as_chunks::<4>().0.iter().map(|v| {
            let flags = v[2];
            Capability {
                topic: Topic {
                    id: v.u16_at(0),
                    log: flags & 1 != 0,
                },
                frequent: flags & 2 != 0,
                extended: flags & 4 != 0,
            }
        })
    }
}
/// Change subscriptions using the supported event list. Each topic
/// has an independent enable bit.
pub fn subscribe(out: &mut [u8], changes: &[(Topic, bool)]) -> Result<usize> {
    if changes.is_empty() || changes.len() > usize::from(u16::MAX) / 4 {
        return Err(PARAM);
    }
    let mut w = Command::new(out, cmd::DIAG_EVENT_LOG_CONFIG)?;
    w.words(tag::DIAG_EVENT_LOG_CONFIG_CMD, &[changes.len() as u32])?;
    let dst = w.reserve(ARRAY_UINT32, changes.len() * 4)?;
    for (chunk, &(topic, enable)) in dst.as_chunks_mut::<4>().0.iter_mut().zip(changes) {
        let val = u32::from(topic.id) | (u32::from(topic.log) << 16) | (u32::from(enable) << 17);
        chunk.copy_from_slice(&val.to_le_bytes());
    }
    Ok(w.finish())
}

/// One debug event, log or trace in a diagnostic container.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Item<'a> {
    /// 0 for events, 1 for logs, 2 for debug messages.
    pub kind: u8,
    /// Firmware timestamp.
    pub timestamp: u32,
    /// Diagnostic code.
    pub code: u32,
    /// Unpadded bytes.
    pub payload: &'a [u8],
}
fn take<'a>(b: &mut &'a [u8]) -> Result<Item<'a>> {
    let raw = *b;
    if raw.len() < 12 {
        return Err(PROTOCOL);
    }
    let n = usize::from(raw.u16_at(2));
    *b = raw.get(12 + n.next_multiple_of(4)..).ok_or(PROTOCOL)?;
    Ok(Item {
        kind: raw[0],
        timestamp: raw.u32_at(4),
        code: raw.u32_at(8),
        payload: &raw[12..12 + n],
    })
}
/// Diagnostic items. The whole sequence is checked before delivery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Container<'a>(&'a [u8]);
impl<'a> Container<'a> {
    pub(super) fn parse(m: Message<'a>) -> Result<Self> {
        let n = m.value(tag::DIAG_DATA_CONTAINER_EVENT, 4)?.u32_at(0);
        let bytes = m.value(ARRAY_BYTE, 0)?;
        let mut data = bytes;
        for _ in 0..n {
            take(&mut data)?;
        }
        if !data.is_empty() {
            return Err(PROTOCOL);
        }
        Ok(Self(bytes))
    }
    /// Diagnostic items in wire order.
    pub fn records(mut self) -> impl Iterator<Item = Item<'a>> + 'a {
        core::iter::from_fn(move || take(&mut self.0).ok())
    }
}
