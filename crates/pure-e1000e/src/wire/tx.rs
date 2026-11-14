//! Transmit descriptors (82574L datasheet §7.2; Linux `hw.h`
//! `struct e1000_tx_desc` / `e1000_context_desc` / `e1000_data_desc`,
//! `netdev.c` `e1000_tso()`, `e1000_tx_csum()`, `e1000_tx_queue()`).
//!
//! Three 16-byte layouts share one ring:
//!
//! * [`LegacyTxDesc`]: buffer address, length, checksum offset/start, command
//!   and status. `DEXT` clear.
//! * [`ContextDesc`]: offload context (checksum start/offset/end for IP and
//!   TCP/UDP, MSS, header length, TSO payload length). `DEXT` set,
//!   `DTYP` 0.
//! * [`DataDesc`]: buffer address, length, packet options, command and
//!   status. `DEXT` set, `DTYP` 1. Follows a context descriptor.
//!
//! The command byte ([`TxCmd`]) sits in bits 31:24 of the second dword in
//! all three; the status byte ([`TxStatus`]) in bits 7:0 of the third.

use pure_hw::bitfield;

use super::{DESC_SIZE, le16, le32, le64, put16, put32, put64};

bitfield! {
    /// Transmit command byte (`E1000_TXD_CMD_*` >> 24), common to legacy and
    /// data descriptors; for context descriptors `EOP`/`IFCS`/`IC` are
    /// reinterpreted as `TCP`/`IP`/`TSE`.
    pub struct TxCmd(u8) {
        /// End of packet (`E1000_TXD_CMD_EOP`); context: TCP packet (`TCP`).
        EOP: [0],
        /// Insert FCS (`IFCS`); context: IP packet (`IP`).
        IFCS: [1],
        /// Insert checksum (`IC`, legacy); context: TCP segmentation enable (`TSE`).
        IC: [2],
        /// Report status (`RS`).
        RS: [3],
        /// Report packet sent (`RPS`, reserved on PCIe parts).
        RPS: [4],
        /// Descriptor extension (`DEXT`): 0 legacy, 1 context/data.
        DEXT: [5],
        /// VLAN packet enable (`VLE`).
        VLE: [6],
        /// Interrupt delay enable (`IDE`).
        IDE: [7],
    }
}

impl TxCmd {
    /// Context-descriptor alias of bit 0: TCP packet (`E1000_TXD_CMD_TCP`).
    pub const TCP: pure_hw::Field<u8> = Self::EOP;
    /// Context-descriptor alias of bit 1: IP packet (`E1000_TXD_CMD_IP`).
    pub const IP: pure_hw::Field<u8> = Self::IFCS;
    /// Context-descriptor alias of bit 2: TCP segmentation enable (`E1000_TXD_CMD_TSE`).
    pub const TSE: pure_hw::Field<u8> = Self::IC;
}

bitfield! {
    /// Transmit status byte (`E1000_TXD_STAT_*`).
    pub struct TxStatus(u8) {
        /// Descriptor done (`DD`).
        DD: [0],
        /// Excess collisions (`EC`).
        EC: [1],
        /// Late collision (`LC`).
        LC: [2],
        /// Transmit underrun (`TU`).
        TU: [3],
    }
}

/// `E1000_TXD_POPTS_IXSM`: insert IP checksum (data descriptor POPTS).
pub const POPTS_IXSM: u8 = 0x01;
/// `E1000_TXD_POPTS_TXSM`: insert TCP/UDP checksum.
pub const POPTS_TXSM: u8 = 0x02;
/// `E1000_TXD_EXTCMD_TSTAMP`: IEEE 1588 timestamp (data descriptor upper
/// dword bit 4, i.e. the status byte position).
pub const EXTCMD_TSTAMP: u32 = 0x0000_0010;
/// `E1000_TXD_DTYP_D`: data descriptor type, in the second dword.
pub const DTYP_D: u32 = 0x0010_0000;
/// Largest length one descriptor can carry (16-bit field; the driver
/// further limits it to `tx_fifo_limit`).
pub const MAX_DESC_LEN: u32 = 0xFFFF;
/// Largest TSO payload length (20-bit `PAYLEN` in the context descriptor).
pub const MAX_PAYLEN: u32 = 0x000F_FFFF;

/// Legacy transmit descriptor (`struct e1000_tx_desc`, `DEXT` = 0).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LegacyTxDesc {
    /// Buffer address.
    pub addr: u64,
    /// Data length.
    pub length: u16,
    /// Checksum offset (`cso`), with `IC`.
    pub cso: u8,
    /// Command.
    pub cmd: TxCmd,
    /// Status (written back by hardware).
    pub status: TxStatus,
    /// Checksum start (`css`).
    pub css: u8,
    /// VLAN tag / priority (`special`), with `VLE`.
    pub special: u16,
}

impl LegacyTxDesc {
    /// Encode to 16 bytes.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        put64(&mut b, 0, self.addr);
        put16(&mut b, 8, self.length);
        b[10] = self.cso;
        b[11] = self.cmd.0;
        b[12] = self.status.0;
        b[13] = self.css;
        put16(&mut b, 14, self.special);
        b
    }
    /// Decode from 16 bytes (any bytes decode; `DEXT` is not checked).
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Self {
        Self {
            addr: le64(b, 0),
            length: le16(b, 8),
            cso: b[10],
            cmd: TxCmd(b[11]),
            status: TxStatus(b[12]),
            css: b[13],
            special: le16(b, 14),
        }
    }
}

/// Offload context descriptor (`struct e1000_context_desc`).
///
/// Linux fills one per offloaded packet from `skb` header offsets:
/// `e1000_tso()` for TSO (`IP`/`TCP`/`TSE` set, MSS and `hdr_len` filled)
/// and `e1000_tx_csum()` for plain checksum insertion (`ip_config` zero,
/// only `tucss`/`tucso`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ContextDesc {
    /// IP checksum start (`ipcss`).
    pub ipcss: u8,
    /// IP checksum offset (`ipcso`).
    pub ipcso: u8,
    /// IP checksum end (`ipcse`), 0 = end of packet.
    pub ipcse: u16,
    /// TCP/UDP checksum start (`tucss`).
    pub tucss: u8,
    /// TCP/UDP checksum offset (`tucso`).
    pub tucso: u8,
    /// TCP/UDP checksum end (`tucse`), 0 = end of packet.
    pub tucse: u16,
    /// TSO payload length (`PAYLEN`, 20 bits): total bytes minus headers.
    pub paylen: u32,
    /// Command (`DEXT` must be set; `TSE`/`IP`/`TCP` for TSO).
    pub cmd: TxCmd,
    /// Status (written back with `RS`).
    pub status: TxStatus,
    /// Header length (`hdr_len`) for TSO.
    pub hdr_len: u8,
    /// Maximum segment size for TSO.
    pub mss: u16,
}

impl ContextDesc {
    /// The context Linux `e1000_tx_csum()` writes: checksum insertion at
    /// `css + csum_offset` starting from `css`, `TCP` set when the
    /// transport protocol is TCP. `ip_config` and `tcp_seg_setup` zero.
    #[inline]
    #[must_use]
    pub fn checksum(css: u8, csum_offset: u8, is_tcp: bool) -> Self {
        Self {
            tucss: css,
            tucso: css.wrapping_add(csum_offset),
            tucse: 0,
            cmd: TxCmd(0)
                .with(TxCmd::DEXT, 1)
                .with(TxCmd::TCP, u8::from(is_tcp)),
            ..Self::default()
        }
    }

    /// The context Linux `e1000_tso()` writes.
    ///
    /// * `ipcss`: network header offset; `ipcso`: offset of the IPv4
    ///   checksum field; `ipcse`: transport offset minus one for IPv4, 0
    ///   for IPv6 (`ipv4 = false`).
    /// * `tucss`: transport header offset; `tucso`: offset of the TCP
    ///   checksum field.
    /// * `hdr_len`: total header bytes (`skb_tcp_all_headers`), `mss` the
    ///   segment size, `paylen` the packet length minus `hdr_len`.
    ///
    /// Returns `None` if `paylen` does not fit the 20-bit field.
    #[inline]
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn tso(
        ipv4: bool,
        ipcss: u8,
        ipcso: u8,
        ipcse: u16,
        tucss: u8,
        tucso: u8,
        hdr_len: u8,
        mss: u16,
        paylen: u32,
    ) -> Option<Self> {
        if paylen > MAX_PAYLEN {
            return None;
        }
        Some(Self {
            ipcss,
            ipcso,
            ipcse: if ipv4 { ipcse } else { 0 },
            tucss,
            tucso,
            tucse: 0,
            paylen,
            cmd: TxCmd(0)
                .with(TxCmd::DEXT, 1)
                .with(TxCmd::TSE, 1)
                .with(TxCmd::TCP, 1)
                .with(TxCmd::IP, u8::from(ipv4)),
            status: TxStatus(0),
            hdr_len,
            mss,
        })
    }

    /// Is this a TSO context (`TSE` set)?
    #[inline]
    #[must_use]
    pub fn is_tso(&self) -> bool {
        self.cmd.is_set(TxCmd::TSE)
    }

    /// Encode to 16 bytes. `paylen` is truncated to 20 bits.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        b[0] = self.ipcss;
        b[1] = self.ipcso;
        put16(&mut b, 2, self.ipcse);
        b[4] = self.tucss;
        b[5] = self.tucso;
        put16(&mut b, 6, self.tucse);
        // cmd_and_length: PAYLEN[19:0], DTYP[23:20] = 0 (context), CMD[31:24]
        put32(
            &mut b,
            8,
            (self.paylen & MAX_PAYLEN) | (u32::from(self.cmd.0) << 24),
        );
        b[12] = self.status.0;
        b[13] = self.hdr_len;
        put16(&mut b, 14, self.mss);
        b
    }
    /// Decode from 16 bytes.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Self {
        let cl = le32(b, 8);
        Self {
            ipcss: b[0],
            ipcso: b[1],
            ipcse: le16(b, 2),
            tucss: b[4],
            tucso: b[5],
            tucse: le16(b, 6),
            paylen: cl & MAX_PAYLEN,
            cmd: TxCmd((cl >> 24) as u8),
            status: TxStatus(b[12]),
            hdr_len: b[13],
            mss: le16(b, 14),
        }
    }
}

/// Offload data descriptor (`struct e1000_data_desc`, `DEXT` = 1, `DTYP` = 1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DataDesc {
    /// Buffer address.
    pub addr: u64,
    /// Data length.
    pub length: u16,
    /// Command (`DEXT` must be set).
    pub cmd: TxCmd,
    /// Status (written back).
    pub status: TxStatus,
    /// Packet options (`POPTS_IXSM`, `POPTS_TXSM`).
    pub popts: u8,
    /// VLAN tag, with `VLE`.
    pub special: u16,
}

impl DataDesc {
    /// Encode to 16 bytes.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        put64(&mut b, 0, self.addr);
        put32(
            &mut b,
            8,
            u32::from(self.length) | DTYP_D | (u32::from(self.cmd.0) << 24),
        );
        b[12] = self.status.0;
        b[13] = self.popts;
        put16(&mut b, 14, self.special);
        b
    }
    /// Decode from 16 bytes.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Self {
        Self {
            addr: le64(b, 0),
            length: le16(b, 8),
            cmd: TxCmd(b[11]),
            status: TxStatus(b[12]),
            popts: b[13],
            special: le16(b, 14),
        }
    }
}

/// Which of the three layouts a 16-byte transmit descriptor is, from its
/// `DEXT` bit and `DTYP` field (how the hardware, and the model, tell them
/// apart).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxDescKind {
    /// `DEXT` = 0.
    Legacy,
    /// `DEXT` = 1, `DTYP` = 0.
    Context,
    /// `DEXT` = 1, `DTYP` = 1.
    Data,
    /// `DEXT` = 1, `DTYP` other.
    Unknown(u8),
}

/// Classify a transmit descriptor.
#[inline]
#[must_use]
pub fn tx_desc_kind(b: &[u8; DESC_SIZE]) -> TxDescKind {
    let cmd = TxCmd(b[11]);
    if !cmd.is_set(TxCmd::DEXT) {
        return TxDescKind::Legacy;
    }
    match (b[10] >> 4) & 0xF {
        0 => TxDescKind::Context,
        1 => TxDescKind::Data,
        other => TxDescKind::Unknown(other),
    }
}

/// Offset of the status byte within any transmit descriptor (the one byte
/// a reclaim loop reads; Linux `tx_desc->upper.data & E1000_TXD_STAT_DD`).
pub const STATUS_OFFSET: usize = 12;
/// Offset of the command byte.
pub const CMD_OFFSET: usize = 11;

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_constants() {
        // E1000_TXD_CMD_EOP = 0x01000000 in dword terms: byte 11 bit 0.
        let d = LegacyTxDesc {
            cmd: TxCmd(0)
                .with(TxCmd::EOP, 1)
                .with(TxCmd::IFCS, 1)
                .with(TxCmd::RS, 1),
            ..Default::default()
        }
        .encode();
        assert_eq!(le32(&d, 8), 0x0B00_0000);
        assert_eq!(tx_desc_kind(&d), TxDescKind::Legacy);
        let c = ContextDesc::checksum(14, 16, true).encode();
        assert_eq!(le32(&c, 8), 0x2100_0000); // DEXT | TCP
        assert_eq!(tx_desc_kind(&c), TxDescKind::Context);
        let dd = DataDesc {
            length: 60,
            cmd: TxCmd(0).with(TxCmd::DEXT, 1).with(TxCmd::EOP, 1),
            popts: POPTS_TXSM,
            ..Default::default()
        }
        .encode();
        assert_eq!(le32(&dd, 8), 0x2110_003C);
        assert_eq!(tx_desc_kind(&dd), TxDescKind::Data);
        assert_eq!(dd[13], 2);
    }

    #[test]
    fn tso_context_matches_e1000_tso() {
        // IPv4 TCP, 14-byte eth, 20-byte ip, 20-byte tcp, 1448 mss, 10000 payload.
        let c = ContextDesc::tso(true, 14, 14 + 10, 33, 34, 34 + 16, 54, 1448, 10000).unwrap();
        let b = c.encode();
        assert_eq!(b[0], 14);
        assert_eq!(b[1], 24);
        assert_eq!(le16(&b, 2), 33);
        assert_eq!(b[4], 34);
        assert_eq!(b[5], 50);
        assert_eq!(le16(&b, 6), 0);
        // cmd_and_length = DEXT|TSE|TCP|IP | paylen
        assert_eq!(le32(&b, 8), 0x2700_2710);
        assert_eq!(b[13], 54);
        assert_eq!(le16(&b, 14), 1448);
        assert!(c.is_tso());
        // IPv6: ipcse forced to 0, IP bit clear.
        let c6 = ContextDesc::tso(false, 14, 0, 77, 54, 70, 74, 1440, 100).unwrap();
        assert_eq!(c6.ipcse, 0);
        assert!(!c6.cmd.is_set(TxCmd::IP));
        assert!(ContextDesc::tso(true, 0, 0, 0, 0, 0, 0, 0, MAX_PAYLEN + 1).is_none());
    }

    proptest! {
        #[test]
        fn legacy_roundtrip(addr: u64, length: u16, cso: u8, cmd: u8, status: u8, css: u8, special: u16) {
            let d = LegacyTxDesc { addr, length, cso, cmd: TxCmd(cmd), status: TxStatus(status), css, special };
            prop_assert_eq!(LegacyTxDesc::decode(&d.encode()), d);
        }
        #[test]
        fn context_roundtrip(ipcss: u8, ipcso: u8, ipcse: u16, tucss: u8, tucso: u8, tucse: u16,
                             paylen in 0u32..=MAX_PAYLEN, cmd: u8, status: u8, hdr_len: u8, mss: u16) {
            let d = ContextDesc { ipcss, ipcso, ipcse, tucss, tucso, tucse, paylen, cmd: TxCmd(cmd),
                                  status: TxStatus(status), hdr_len, mss };
            prop_assert_eq!(ContextDesc::decode(&d.encode()), d);
        }
        #[test]
        fn data_roundtrip(addr: u64, length: u16, cmd: u8, status: u8, popts: u8, special: u16) {
            let d = DataDesc { addr, length, cmd: TxCmd(cmd), status: TxStatus(status), popts, special };
            let b = d.encode();
            prop_assert_eq!(DataDesc::decode(&b), d);
            prop_assert_eq!(b[10] & 0xF0, 0x10, "DTYP is 1");
        }
    }
}
