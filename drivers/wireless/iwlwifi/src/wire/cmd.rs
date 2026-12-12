//! Host command and RX packet headers (`fw/api/cmdhdr.h`, `iwl-trans.h`).
//!
//! A host command goes out as `struct iwl_cmd_header_wide` (8 bytes) plus
//! its payload; everything the firmware sends back (a command response, a
//! notification, a received frame) arrives in an RX buffer as
//! `struct iwl_rx_packet`: a `len_n_flags` word and the narrow
//! `struct iwl_cmd_header` (4 bytes), then the payload.

/// `SEQ_RX_FRAME`: set in a packet's sequence when the firmware
/// originated it (a notification or a frame), clear on a command response.
pub const SEQ_RX_FRAME: u16 = 0x8000;
/// `FH_RSCSR_FRAME_SIZE_MSK`.
pub const FH_RSCSR_FRAME_SIZE_MSK: u32 = 0x0000_3FFF;
/// `FH_RSCSR_FRAME_INVALID`: the end marker of the packets in an RB.
pub const FH_RSCSR_FRAME_INVALID: u32 = 0x5555_0000;
/// `FH_RSCSR_FRAME_ALIGN`: packets in an RB start 64-byte aligned.
pub const FH_RSCSR_FRAME_ALIGN: usize = 0x40;
/// `FH_RSCSR_RXQ_POS`.
pub const FH_RSCSR_RXQ_POS: u32 = 16;
/// `FH_RSCSR_RXQ_MASK`.
pub const FH_RSCSR_RXQ_MASK: u32 = 0x003F_0000;
/// Size of `struct iwl_cmd_header`.
pub const CMD_HEADER_LEN: usize = 4;
/// Size of `struct iwl_cmd_header_wide`.
pub const CMD_HEADER_WIDE_LEN: usize = 8;
/// Size of `struct iwl_rx_packet` up to `data`.
pub const RX_PACKET_HEADER_LEN: usize = 8;
/// `DEF_CMD_PAYLOAD_SIZE`.
pub const DEF_CMD_PAYLOAD_SIZE: usize = 320;
/// `TFD_MAX_PAYLOAD_SIZE`: `sizeof(struct iwl_device_cmd)`, the largest
/// command copied into the command buffer.
pub const TFD_MAX_PAYLOAD_SIZE: usize = CMD_HEADER_LEN + DEF_CMD_PAYLOAD_SIZE;
/// `IWL_MAX_CMD_PAYLOAD_SIZE`: the largest copied payload behind a wide
/// header.
pub const IWL_MAX_CMD_PAYLOAD_SIZE: usize = TFD_MAX_PAYLOAD_SIZE - CMD_HEADER_WIDE_LEN;
/// `IWL_FIRST_TB_SIZE`: bytes of every command in the first TB, which the
/// flow handler writes back.
pub const IWL_FIRST_TB_SIZE: usize = 20;

/// `enum iwl_mvm_command_groups` (the members the transport names).
pub mod group {
    /// `LEGACY_GROUP`.
    pub const LEGACY: u8 = 0x0;
    /// `LONG_GROUP`.
    pub const LONG: u8 = 0x1;
    /// `SYSTEM_GROUP`.
    pub const SYSTEM: u8 = 0x2;
    /// `MAC_CONF_GROUP`.
    pub const MAC_CONF: u8 = 0x3;
    /// `PHY_OPS_GROUP`.
    pub const PHY_OPS: u8 = 0x4;
    /// `DATA_PATH_GROUP`.
    pub const DATA_PATH: u8 = 0x5;
    /// `REGULATORY_AND_NVM_GROUP`.
    pub const REGULATORY_AND_NVM: u8 = 0xc;
    /// `DEBUG_GROUP`.
    pub const DEBUG: u8 = 0xf;
}

/// Command and notification opcodes the transport and its model use.
pub mod op {
    /// `UCODE_ALIVE_NTFY` (legacy group).
    pub const UCODE_ALIVE_NTFY: u8 = 0x1;
    /// `REPLY_ERROR` (legacy group): the firmware refused a command.
    pub const REPLY_ERROR: u8 = 0x2;
    /// `ECHO_CMD` (legacy group): the firmware answers with the same bytes.
    pub const ECHO_CMD: u8 = 0x3;
    /// `TX_CMD` (legacy group): a frame, and its TX response notification.
    pub const TX_CMD: u8 = 0x1c;
    /// `SCD_QUEUE_CFG` (legacy group): TX queue allocation, version 0.
    pub const SCD_QUEUE_CFG: u8 = 0x1d;
    /// `REPLY_RX_MPDU_CMD` (legacy group): a received frame.
    pub const REPLY_RX_MPDU_CMD: u8 = 0xc1;
    /// `SCD_QUEUE_CONFIG_CMD` (data-path group): TX queue allocation,
    /// versions 3 and 4.
    pub const SCD_QUEUE_CONFIG_CMD: u8 = 0x17;
}

/// A command id as Linux writes it: `opcode | group << 8 | version << 16`
/// (`iwl_cmd_id()`, `WIDE_ID()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CmdId {
    /// `iwl_cmd_opcode()`.
    pub opcode: u8,
    /// `iwl_cmd_groupid()`.
    pub group: u8,
    /// `iwl_cmd_version()`.
    pub version: u8,
}

impl CmdId {
    /// `WIDE_ID(group, opcode)`, version 0.
    #[must_use]
    pub const fn wide(group: u8, opcode: u8) -> Self {
        Self {
            opcode,
            group,
            version: 0,
        }
    }
    /// A legacy-group command.
    #[must_use]
    pub const fn legacy(opcode: u8) -> Self {
        Self::wide(group::LEGACY, opcode)
    }
    /// With a version.
    #[must_use]
    pub const fn with_version(self, version: u8) -> Self {
        Self { version, ..self }
    }
    /// The packed form.
    #[must_use]
    pub const fn raw(self) -> u32 {
        self.opcode as u32 | (self.group as u32) << 8 | (self.version as u32) << 16
    }
    /// Split a packed id.
    #[must_use]
    pub const fn from_raw(id: u32) -> Self {
        Self {
            opcode: id as u8,
            group: (id >> 8) as u8,
            version: (id >> 16) as u8,
        }
    }
}

/// A command's sequence number: the queue and the TFD index the response
/// names (`QUEUE_TO_SEQ`, `INDEX_TO_SEQ`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Seq(pub u16);

impl Seq {
    /// `QUEUE_TO_SEQ(queue) | INDEX_TO_SEQ(index)`.
    #[must_use]
    pub const fn new(queue: u8, index: u32) -> Self {
        Self((((queue & 0x1f) as u16) << 8) | (index & 0xff) as u16)
    }
    /// `SEQ_TO_QUEUE`.
    #[must_use]
    pub const fn queue(self) -> u8 {
        ((self.0 >> 8) & 0x1f) as u8
    }
    /// `SEQ_TO_INDEX`.
    #[must_use]
    pub const fn index(self) -> u8 {
        self.0 as u8
    }
    /// Did the firmware originate the packet (`SEQ_RX_FRAME`)?
    #[must_use]
    pub const fn is_rx_frame(self) -> bool {
        self.0 & SEQ_RX_FRAME != 0
    }
}

/// `struct iwl_cmd_header_wide` for `id` with `payload_len` bytes and
/// sequence `seq`.
#[must_use]
pub const fn wide_header(id: CmdId, seq: Seq, payload_len: u16) -> [u8; CMD_HEADER_WIDE_LEN] {
    let s = seq.0.to_le_bytes();
    let l = payload_len.to_le_bytes();
    [id.opcode, id.group, s[0], s[1], l[0], l[1], 0, id.version]
}

/// `struct iwl_cmd_header`: the narrow header TX commands and RX packets
/// carry.
#[must_use]
pub const fn narrow_header(opcode: u8, group: u8, seq: Seq) -> [u8; CMD_HEADER_LEN] {
    let s = seq.0.to_le_bytes();
    [opcode, group, s[0], s[1]]
}

/// The header of one `struct iwl_rx_packet`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PacketHeader {
    /// `len_n_flags`.
    pub len_n_flags: u32,
    /// `hdr.cmd`.
    pub opcode: u8,
    /// `hdr.group_id`.
    pub group: u8,
    /// `hdr.sequence`.
    pub seq: Seq,
}

impl PacketHeader {
    /// Decode the first 8 bytes of a packet.
    #[must_use]
    pub const fn decode(b: [u8; RX_PACKET_HEADER_LEN]) -> Self {
        Self {
            len_n_flags: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            opcode: b[4],
            group: b[5],
            seq: Seq(u16::from_le_bytes([b[6], b[7]])),
        }
    }
    /// Encode (for models).
    #[must_use]
    pub const fn encode(&self) -> [u8; RX_PACKET_HEADER_LEN] {
        let l = self.len_n_flags.to_le_bytes();
        let s = self.seq.0.to_le_bytes();
        [l[0], l[1], l[2], l[3], self.opcode, self.group, s[0], s[1]]
    }
    /// `iwl_rx_packet_len()`: header (4) plus payload bytes.
    #[allow(clippy::len_without_is_empty)]
    #[must_use]
    pub const fn len(&self) -> u32 {
        self.len_n_flags & FH_RSCSR_FRAME_SIZE_MSK
    }
    /// `iwl_rx_packet_payload_len()`, saturating.
    #[must_use]
    pub const fn payload_len(&self) -> u32 {
        self.len().saturating_sub(CMD_HEADER_LEN as u32)
    }
    /// Is this the end marker (`FH_RSCSR_FRAME_INVALID`)?
    #[must_use]
    pub const fn is_end(&self) -> bool {
        self.len_n_flags == FH_RSCSR_FRAME_INVALID
    }
    /// The RX queue the flow handler says it put the packet on.
    #[must_use]
    pub const fn rxq(&self) -> u32 {
        (self.len_n_flags & FH_RSCSR_RXQ_MASK) >> FH_RSCSR_RXQ_POS
    }
    /// The command id (version 0).
    #[must_use]
    pub const fn id(&self) -> CmdId {
        CmdId::wide(self.group, self.opcode)
    }
    /// Is this a response to a command the host sent on `cmd_queue`
    /// (`iwl_pcie_rx_handle_rb()`'s `reclaim`)?
    #[must_use]
    pub const fn is_response_on(&self, cmd_queue: u8) -> bool {
        !self.seq.is_rx_frame() && self.seq.queue() == cmd_queue
    }
}

/// Where the next packet in an RB starts after one of `len` (header +
/// payload, as [`PacketHeader::len`]) at `offset`: the status word counts
/// too, and packets are 64-byte aligned (`iwl_pcie_rx_handle_rb()`).
#[must_use]
pub const fn next_packet_offset(offset: usize, len: u32) -> usize {
    let total = len as usize + 4;
    offset + ((total + FH_RSCSR_FRAME_ALIGN - 1) & !(FH_RSCSR_FRAME_ALIGN - 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layouts() {
        assert_eq!(TFD_MAX_PAYLOAD_SIZE, 324);
        assert_eq!(IWL_MAX_CMD_PAYLOAD_SIZE, 316);
        let h = wide_header(CmdId::wide(5, 0x17).with_version(3), Seq::new(0, 31), 36);
        assert_eq!(h, [0x17, 5, 31, 0, 36, 0, 0, 3]);
        assert_eq!(
            CmdId::from_raw(0x0003_0517),
            CmdId::wide(5, 0x17).with_version(3)
        );
        assert_eq!(next_packet_offset(0, 4), 64);
        assert_eq!(next_packet_offset(64, 60), 128);
        assert_eq!(next_packet_offset(64, 61), 192);
    }

    proptest! {
        #[test]
        fn seq_round_trips(q in 0u8..32, i in any::<u32>(), rx in any::<bool>()) {
            let s = Seq::new(q, i);
            prop_assert_eq!(s.queue(), q);
            prop_assert_eq!(s.index(), i as u8);
            prop_assert!(!s.is_rx_frame());
            let s = Seq(s.0 | if rx { SEQ_RX_FRAME } else { 0 });
            prop_assert_eq!(s.is_rx_frame(), rx);
            prop_assert_eq!(s.queue(), q);
        }

        #[test]
        fn packet_header_round_trips(l in any::<u32>(), op in any::<u8>(), g in any::<u8>(), s in any::<u16>()) {
            let h = PacketHeader { len_n_flags: l, opcode: op, group: g, seq: Seq(s) };
            prop_assert_eq!(PacketHeader::decode(h.encode()), h);
            prop_assert!(h.len() < 0x4000);
            prop_assert!(h.payload_len() <= h.len());
        }

        #[test]
        fn cmd_id_round_trips(op in any::<u8>(), g in any::<u8>(), v in any::<u8>()) {
            let id = CmdId { opcode: op, group: g, version: v };
            prop_assert_eq!(CmdId::from_raw(id.raw()), id);
        }
    }
}
