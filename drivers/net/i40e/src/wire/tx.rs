//! LAN transmit descriptors (Linux `i40e_type.h`: `struct i40e_tx_desc`,
//! `struct i40e_tx_context_desc`, `enum i40e_tx_desc_cmd_bits`,
//! `enum i40e_tx_ctx_desc_cmd_bits`; `i40e_txrx_common.h` `build_ctob()`).
//!
//! Both are 16 bytes; the low four bits of the second quadword are the
//! descriptor type. The same layout is the ice and iavf "base" Tx
//! descriptor.
//!
//! ```text
//! data:    qw0 buffer address
//!          qw1 DTYPE[3:0]=0 CMD[13:4] OFFSET[33:16] BUF_SZ[47:34] L2TAG1[63:48]
//! context: qw0 tunneling_params[31:0] l2tag2[47:32]
//!          qw1 DTYPE[3:0]=1 CMD[10:4] TSO_LEN[47:30] MSS[63:50]
//! ```

/// Bytes per descriptor.
pub const DESC_SIZE: usize = 16;
/// `log2(DESC_SIZE)`.
pub const DESC_SHIFT: u8 = 4;

/// `I40E_TX_DESC_DTYPE_DATA`.
pub const DTYPE_DATA: u64 = 0x0;
/// `I40E_TX_DESC_DTYPE_CONTEXT`.
pub const DTYPE_CONTEXT: u64 = 0x1;
/// `I40E_TX_DESC_DTYPE_DESC_DONE`: what the device writes over a
/// completed descriptor when head write-back is off.
pub const DTYPE_DESC_DONE: u64 = 0xF;

/// `I40E_TXD_QW1_CMD_SHIFT`.
pub const QW1_CMD_SHIFT: u32 = 4;
/// `I40E_TXD_QW1_OFFSET_SHIFT`.
pub const QW1_OFFSET_SHIFT: u32 = 16;
/// `I40E_TXD_QW1_TX_BUF_SZ_SHIFT`.
pub const QW1_TX_BUF_SZ_SHIFT: u32 = 34;
/// `I40E_TXD_QW1_L2TAG1_SHIFT`.
pub const QW1_L2TAG1_SHIFT: u32 = 48;
/// `I40E_TXD_CTX_QW1_CMD_SHIFT`.
pub const CTX_QW1_CMD_SHIFT: u32 = 4;
/// `I40E_TXD_CTX_QW1_TSO_LEN_SHIFT`.
pub const CTX_QW1_TSO_LEN_SHIFT: u32 = 30;
/// `I40E_TXD_CTX_QW1_MSS_SHIFT`.
pub const CTX_QW1_MSS_SHIFT: u32 = 50;

/// `enum i40e_tx_desc_cmd_bits`.
pub mod cmd {
    /// End of packet.
    pub const EOP: u16 = 0x0001;
    /// Report status.
    pub const RS: u16 = 0x0002;
    /// Insert CRC.
    pub const ICRC: u16 = 0x0004;
    /// Insert `L2TAG1`.
    pub const IL2TAG1: u16 = 0x0008;
    /// Dummy.
    pub const DUMMY: u16 = 0x0010;
    /// IP type: IPv6.
    pub const IIPT_IPV6: u16 = 0x0020;
    /// IP type: IPv4 without checksum.
    pub const IIPT_IPV4: u16 = 0x0040;
    /// IP type: IPv4 with checksum insertion.
    pub const IIPT_IPV4_CSUM: u16 = 0x0060;
    /// L4 type: TCP.
    pub const L4T_EOFT_TCP: u16 = 0x0100;
    /// L4 type: SCTP.
    pub const L4T_EOFT_SCTP: u16 = 0x0200;
    /// L4 type: UDP.
    pub const L4T_EOFT_UDP: u16 = 0x0300;
}

/// `enum i40e_tx_ctx_desc_cmd_bits`.
pub mod ctx_cmd {
    /// TCP segmentation.
    pub const TSO: u16 = 0x01;
    /// Timestamp.
    pub const TSYN: u16 = 0x02;
    /// Insert `L2TAG2`.
    pub const IL2TAG2: u16 = 0x04;
}

/// `enum i40e_tx_desc_length_fields`: the `OFFSET` field from header
/// lengths in bytes (MAC in 2-byte words, IP and L4 in 4-byte words), as
/// `i40e_tx_enable_csum()` builds it.
#[inline]
#[must_use]
pub const fn offset(maclen: u32, iplen: u32, l4len: u32) -> u32 {
    ((maclen / 2) & 0x7F) | (((iplen / 4) & 0x7F) << 7) | (((l4len / 4) & 0xF) << 14)
}

/// A data descriptor (`struct i40e_tx_desc`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxData {
    /// `buffer_addr`.
    pub addr: u64,
    /// `CMD` (10 bits).
    pub cmd: u16,
    /// `OFFSET` (18 bits).
    pub offset: u32,
    /// `TX_BUF_SZ` (14 bits).
    pub size: u16,
    /// `L2TAG1`.
    pub l2tag1: u16,
}

impl TxData {
    /// `build_ctob()`: the second quadword.
    #[inline]
    #[must_use]
    pub const fn qw1(&self) -> u64 {
        DTYPE_DATA
            | ((self.cmd as u64 & 0x3FF) << QW1_CMD_SHIFT)
            | ((self.offset as u64 & 0x3_FFFF) << QW1_OFFSET_SHIFT)
            | ((self.size as u64 & 0x3FFF) << QW1_TX_BUF_SZ_SHIFT)
            | ((self.l2tag1 as u64) << QW1_L2TAG1_SHIFT)
    }

    /// Encode.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        b[0..8].copy_from_slice(&self.addr.to_le_bytes());
        b[8..16].copy_from_slice(&self.qw1().to_le_bytes());
        b
    }

    /// Decode a data descriptor (`None` if the type is not data).
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Option<Self> {
        let q0 = u64::from_le_bytes(b[0..8].try_into().unwrap_or([0; 8]));
        let q1 = u64::from_le_bytes(b[8..16].try_into().unwrap_or([0; 8]));
        (q1 & 0xF == DTYPE_DATA).then_some(Self {
            addr: q0,
            cmd: ((q1 >> QW1_CMD_SHIFT) & 0x3FF) as u16,
            offset: ((q1 >> QW1_OFFSET_SHIFT) & 0x3_FFFF) as u32,
            size: ((q1 >> QW1_TX_BUF_SZ_SHIFT) & 0x3FFF) as u16,
            l2tag1: (q1 >> QW1_L2TAG1_SHIFT) as u16,
        })
    }
}

/// A context descriptor (`struct i40e_tx_context_desc`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxContext {
    /// `tunneling_params`.
    pub tunneling: u32,
    /// `l2tag2`.
    pub l2tag2: u16,
    /// `CMD` (`ctx_cmd`).
    pub cmd: u16,
    /// `TSO_LEN` (18 bits): the payload bytes to segment.
    pub tso_len: u32,
    /// `MSS` (14 bits).
    pub mss: u16,
}

impl TxContext {
    /// `i40e_tso()`'s `cd_type_cmd_tso_mss` (without the type).
    #[inline]
    #[must_use]
    pub const fn qw1(&self) -> u64 {
        DTYPE_CONTEXT
            | ((self.cmd as u64 & 0x7F) << CTX_QW1_CMD_SHIFT)
            | ((self.tso_len as u64 & 0x3_FFFF) << CTX_QW1_TSO_LEN_SHIFT)
            | ((self.mss as u64 & 0x3FFF) << CTX_QW1_MSS_SHIFT)
    }

    /// Encode.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        b[0..4].copy_from_slice(&self.tunneling.to_le_bytes());
        b[4..6].copy_from_slice(&self.l2tag2.to_le_bytes());
        b[8..16].copy_from_slice(&self.qw1().to_le_bytes());
        b
    }

    /// Decode (`None` if the type is not context).
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Option<Self> {
        let q1 = u64::from_le_bytes(b[8..16].try_into().unwrap_or([0; 8]));
        (q1 & 0xF == DTYPE_CONTEXT).then_some(Self {
            tunneling: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            l2tag2: u16::from_le_bytes([b[4], b[5]]),
            cmd: ((q1 >> CTX_QW1_CMD_SHIFT) & 0x7F) as u16,
            tso_len: ((q1 >> CTX_QW1_TSO_LEN_SHIFT) & 0x3_FFFF) as u32,
            mss: ((q1 >> CTX_QW1_MSS_SHIFT) & 0x3FFF) as u16,
        })
    }
}

/// The descriptor type of `b`.
#[inline]
#[must_use]
pub fn dtype(b: &[u8; DESC_SIZE]) -> u64 {
    u64::from(b[8] & 0xF)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn build_ctob_layout() {
        let d = TxData {
            addr: 0x1234_5678,
            cmd: cmd::EOP | cmd::RS | cmd::ICRC | cmd::IL2TAG1,
            offset: offset(14, 20, 20),
            size: 1514,
            l2tag1: 0x0064,
        };
        let q1 = d.qw1();
        assert_eq!(q1 & 0xF, DTYPE_DATA);
        assert_eq!((q1 >> 4) & 0x3FF, 0xF);
        assert_eq!((q1 >> 16) & 0x7F, 7);
        assert_eq!((q1 >> 23) & 0x7F, 5);
        assert_eq!((q1 >> 30) & 0xF, 5);
        assert_eq!((q1 >> 34) & 0x3FFF, 1514);
        assert_eq!(q1 >> 48, 0x64);
        assert_eq!(TxData::decode(&d.encode()), Some(d));
        assert_eq!(TxContext::decode(&d.encode()), None);
    }

    proptest! {
        #[test]
        fn data_descriptors_round_trip(
            addr in any::<u64>(), c in 0u16..0x400, off in 0u32..0x4_0000,
            size in 0u16..0x4000, tag in any::<u16>()
        ) {
            let d = TxData { addr, cmd: c, offset: off, size, l2tag1: tag };
            prop_assert_eq!(TxData::decode(&d.encode()), Some(d));
        }

        #[test]
        fn context_descriptors_round_trip(
            t in any::<u32>(), l2 in any::<u16>(), c in 0u16..0x80,
            len in 0u32..0x4_0000, mss in 0u16..0x4000
        ) {
            let d = TxContext { tunneling: t, l2tag2: l2, cmd: c, tso_len: len, mss };
            prop_assert_eq!(TxContext::decode(&d.encode()), Some(d));
            prop_assert_eq!(dtype(&d.encode()), DTYPE_CONTEXT);
        }
    }
}
