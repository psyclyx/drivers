//! LAN queue contexts: the packed bit strings the device reads from the
//! Host Memory Cache when a queue is enabled (Linux `i40e_lan_hmc.c`:
//! `i40e_hmc_txq_ce_info[]`, `i40e_hmc_rxq_ce_info[]`,
//! `i40e_write_byte/word/dword/qword()`, `i40e_set_hmc_context()`;
//! `struct i40e_hmc_obj_txq`/`_rxq` in `i40e_lan_hmc.h`).
//!
//! A context is a little-endian bit string; each field has a least
//! significant bit and a width. Linux writes each field with a store of
//! the C type that holds it, masked and shifted; [`libie::ctx::set_bits`]
//! writes the same bits byte by byte, so the result does not depend on the
//! field's C type or the machine's endianness. The tables are Linux's,
//! row for row.

use libie::ctx::Field;

/// Bytes of a Tx queue context Linux clears and writes
/// (`I40E_HMC_OBJ_SIZE_TXQ`).
pub const TXQ_CTX_LEN: usize = 128;
/// Bytes of an Rx queue context (`I40E_HMC_OBJ_SIZE_RXQ`).
pub const RXQ_CTX_LEN: usize = 32;

const fn f(name: &'static str, width: u32, lsb: u32) -> Field {
    Field::new(name, width, lsb)
}

/// `i40e_hmc_txq_ce_info[]`.
pub const TXQ_FIELDS: [Field; 18] = [
    f("head", 13, 0),
    f("new_context", 1, 30),
    f("base", 57, 32),
    f("fc_ena", 1, 89),
    f("timesync_ena", 1, 90),
    f("fd_ena", 1, 91),
    f("alt_vlan_ena", 1, 92),
    f("cpuid", 8, 96),
    // line 1
    f("thead_wb", 13, 128),
    f("head_wb_ena", 1, 32 + 128),
    f("qlen", 13, 33 + 128),
    f("tphrdesc_ena", 1, 46 + 128),
    f("tphrpacket_ena", 1, 47 + 128),
    f("tphwdesc_ena", 1, 48 + 128),
    f("head_wb_addr", 64, 64 + 128),
    // line 7
    f("crc", 32, 7 * 128),
    f("rdylist", 10, 84 + 7 * 128),
    f("rdylist_act", 1, 94 + 7 * 128),
];

/// `i40e_hmc_rxq_ce_info[]`.
pub const RXQ_FIELDS: [Field; 21] = [
    f("head", 13, 0),
    f("cpuid", 8, 13),
    f("base", 57, 32),
    f("qlen", 13, 89),
    f("dbuff", 7, 102),
    f("hbuff", 5, 109),
    f("dtype", 2, 114),
    f("dsize", 1, 116),
    f("crcstrip", 1, 117),
    f("fc_ena", 1, 118),
    f("l2tsel", 1, 119),
    f("hsplit_0", 4, 120),
    f("hsplit_1", 2, 124),
    f("showiv", 1, 127),
    f("rxmax", 14, 174),
    f("tphrdesc_ena", 1, 193),
    f("tphwdesc_ena", 1, 194),
    f("tphdata_ena", 1, 195),
    f("tphhead_ena", 1, 196),
    f("lrxqthresh", 3, 198),
    f("prefena", 1, 201),
];

/// A LAN Tx queue context (`struct i40e_hmc_obj_txq`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxqContext {
    /// `head`.
    pub head: u16,
    /// `new_context`.
    pub new_context: bool,
    /// `base`: ring address in 128-byte units.
    pub base: u64,
    /// `fc_ena`.
    pub fc_ena: bool,
    /// `timesync_ena`.
    pub timesync_ena: bool,
    /// `fd_ena`.
    pub fd_ena: bool,
    /// `alt_vlan_ena`.
    pub alt_vlan_ena: bool,
    /// `cpuid`.
    pub cpuid: u8,
    /// `thead_wb`.
    pub thead_wb: u16,
    /// `head_wb_ena`.
    pub head_wb_ena: bool,
    /// `qlen`: descriptors.
    pub qlen: u16,
    /// `tphrdesc_ena`.
    pub tphrdesc_ena: bool,
    /// `tphrpacket_ena`.
    pub tphrpacket_ena: bool,
    /// `tphwdesc_ena`.
    pub tphwdesc_ena: bool,
    /// `head_wb_addr`.
    pub head_wb_addr: u64,
    /// `crc`.
    pub crc: u32,
    /// `rdylist`: the VSI's queue set handle for the queue's TC.
    pub rdylist: u16,
    /// `rdylist_act`.
    pub rdylist_act: bool,
}

impl TxqContext {
    fn values(&self) -> [u64; 18] {
        [
            u64::from(self.head),
            u64::from(self.new_context),
            self.base,
            u64::from(self.fc_ena),
            u64::from(self.timesync_ena),
            u64::from(self.fd_ena),
            u64::from(self.alt_vlan_ena),
            u64::from(self.cpuid),
            u64::from(self.thead_wb),
            u64::from(self.head_wb_ena),
            u64::from(self.qlen),
            u64::from(self.tphrdesc_ena),
            u64::from(self.tphrpacket_ena),
            u64::from(self.tphwdesc_ena),
            self.head_wb_addr,
            u64::from(self.crc),
            u64::from(self.rdylist),
            u64::from(self.rdylist_act),
        ]
    }

    /// `i40e_set_lan_tx_queue_context()` over a cleared context: every
    /// field masked to its width and placed.
    #[must_use]
    pub fn encode(&self) -> [u8; TXQ_CTX_LEN] {
        let mut b = [0u8; TXQ_CTX_LEN];
        for (fd, v) in TXQ_FIELDS.iter().zip(self.values()) {
            fd.set(&mut b, v);
        }
        b
    }

    /// Read a context back (models, tests).
    #[must_use]
    pub fn decode(b: &[u8]) -> Self {
        let g = |i: usize| {
            let fd = TXQ_FIELDS[i];
            fd.get(b)
        };
        Self {
            head: g(0) as u16,
            new_context: g(1) != 0,
            base: g(2),
            fc_ena: g(3) != 0,
            timesync_ena: g(4) != 0,
            fd_ena: g(5) != 0,
            alt_vlan_ena: g(6) != 0,
            cpuid: g(7) as u8,
            thead_wb: g(8) as u16,
            head_wb_ena: g(9) != 0,
            qlen: g(10) as u16,
            tphrdesc_ena: g(11) != 0,
            tphrpacket_ena: g(12) != 0,
            tphwdesc_ena: g(13) != 0,
            head_wb_addr: g(14),
            crc: g(15) as u32,
            rdylist: g(16) as u16,
            rdylist_act: g(17) != 0,
        }
    }

    /// This context with every field cut to its width (what
    /// `decode(encode(x))` gives).
    #[must_use]
    pub fn masked(&self) -> Self {
        Self::decode(&self.encode())
    }
}

/// A LAN Rx queue context (`struct i40e_hmc_obj_rxq`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxqContext {
    /// `head`.
    pub head: u16,
    /// `cpuid`.
    pub cpuid: u8,
    /// `base`: ring address in 128-byte units.
    pub base: u64,
    /// `qlen`.
    pub qlen: u16,
    /// `dbuff`: data buffer size in 128-byte units
    /// (`I40E_RXQ_CTX_DBUFF_SHIFT`).
    pub dbuff: u8,
    /// `hbuff`: header buffer size in 64-byte units.
    pub hbuff: u8,
    /// `dtype`: 0, one buffer.
    pub dtype: u8,
    /// `dsize`: 0 for 16-byte descriptors, 1 for 32.
    pub dsize: bool,
    /// `crcstrip`.
    pub crcstrip: bool,
    /// `fc_ena`.
    pub fc_ena: bool,
    /// `l2tsel`: the stripped tag goes to `l2tag1`.
    pub l2tsel: bool,
    /// `hsplit_0`.
    pub hsplit_0: u8,
    /// `hsplit_1`.
    pub hsplit_1: u8,
    /// `showiv`.
    pub showiv: bool,
    /// `rxmax`: largest frame.
    pub rxmax: u16,
    /// `tphrdesc_ena`.
    pub tphrdesc_ena: bool,
    /// `tphwdesc_ena`.
    pub tphwdesc_ena: bool,
    /// `tphdata_ena`.
    pub tphdata_ena: bool,
    /// `tphhead_ena`.
    pub tphhead_ena: bool,
    /// `lrxqthresh`.
    pub lrxqthresh: u8,
    /// `prefena` ("must be set to 1 at init").
    pub prefena: bool,
}

impl RxqContext {
    fn values(&self) -> [u64; 21] {
        [
            u64::from(self.head),
            u64::from(self.cpuid),
            self.base,
            u64::from(self.qlen),
            u64::from(self.dbuff),
            u64::from(self.hbuff),
            u64::from(self.dtype),
            u64::from(self.dsize),
            u64::from(self.crcstrip),
            u64::from(self.fc_ena),
            u64::from(self.l2tsel),
            u64::from(self.hsplit_0),
            u64::from(self.hsplit_1),
            u64::from(self.showiv),
            u64::from(self.rxmax),
            u64::from(self.tphrdesc_ena),
            u64::from(self.tphwdesc_ena),
            u64::from(self.tphdata_ena),
            u64::from(self.tphhead_ena),
            u64::from(self.lrxqthresh),
            u64::from(self.prefena),
        ]
    }

    /// `i40e_set_lan_rx_queue_context()` over a cleared context.
    #[must_use]
    pub fn encode(&self) -> [u8; RXQ_CTX_LEN] {
        let mut b = [0u8; RXQ_CTX_LEN];
        for (fd, v) in RXQ_FIELDS.iter().zip(self.values()) {
            fd.set(&mut b, v);
        }
        b
    }

    /// Read a context back (models, tests).
    #[must_use]
    pub fn decode(b: &[u8]) -> Self {
        let g = |i: usize| {
            let fd = RXQ_FIELDS[i];
            fd.get(b)
        };
        Self {
            head: g(0) as u16,
            cpuid: g(1) as u8,
            base: g(2),
            qlen: g(3) as u16,
            dbuff: g(4) as u8,
            hbuff: g(5) as u8,
            dtype: g(6) as u8,
            dsize: g(7) != 0,
            crcstrip: g(8) != 0,
            fc_ena: g(9) != 0,
            l2tsel: g(10) != 0,
            hsplit_0: g(11) as u8,
            hsplit_1: g(12) as u8,
            showiv: g(13) != 0,
            rxmax: g(14) as u16,
            tphrdesc_ena: g(15) != 0,
            tphwdesc_ena: g(16) != 0,
            tphdata_ena: g(17) != 0,
            tphhead_ena: g(18) != 0,
            lrxqthresh: g(19) as u8,
            prefena: g(20) != 0,
        }
    }

    /// Every field cut to its width.
    #[must_use]
    pub fn masked(&self) -> Self {
        Self::decode(&self.encode())
    }
}

/// `I40E_RXQ_CTX_DBUFF_SHIFT`.
pub const RXQ_CTX_DBUFF_SHIFT: u32 = 7;

#[cfg(test)]
mod tests {
    use super::*;
    use libie::ctx::{field_mask, get_bits, table_is_disjoint};
    use proptest::prelude::*;

    #[test]
    fn linux_tables_are_disjoint_and_fit() {
        assert!(table_is_disjoint(&TXQ_FIELDS, TXQ_CTX_LEN));
        assert!(table_is_disjoint(&RXQ_FIELDS, RXQ_CTX_LEN));
    }

    #[test]
    fn a_linux_tx_context_lands_where_i40e_configure_tx_ring_puts_it() {
        let c = TxqContext {
            new_context: true,
            base: 0x1_0000_0000 / 128,
            qlen: 512,
            head_wb_ena: true,
            head_wb_addr: 0x1_0000_0000 + 512 * 16,
            rdylist: 0x123,
            ..TxqContext::default()
        };
        let b = c.encode();
        // new_context: bit 30.
        assert_eq!(b[3] & 0x40, 0x40);
        // base at bit 32: bytes 4..12.
        assert_eq!(
            u64::from_le_bytes(b[4..12].try_into().unwrap()),
            0x0200_0000
        );
        // head_wb_ena bit 160, qlen bits 161..174.
        assert_eq!(b[20] & 1, 1);
        assert_eq!(
            u32::from_le_bytes(b[20..24].try_into().unwrap()) >> 1 & 0x1FFF,
            512
        );
        // head_wb_addr: bytes 24..32.
        assert_eq!(
            u64::from_le_bytes(b[24..32].try_into().unwrap()),
            0x1_0000_0000 + 8192
        );
        // rdylist bits 980..990.
        assert_eq!(get_bits(&b, 980, 10), 0x123);
        assert_eq!(TxqContext::decode(&b), c);
    }

    proptest! {
        #[test]
        fn rx_contexts_round_trip(
            head in any::<u16>(), base in any::<u64>(), qlen in any::<u16>(),
            dbuff in any::<u8>(), rxmax in any::<u16>(), lrx in any::<u8>(),
            flags in any::<u8>()
        ) {
            let c = RxqContext {
                head, base, qlen, dbuff, rxmax, lrxqthresh: lrx,
                crcstrip: flags & 1 != 0, l2tsel: flags & 2 != 0,
                prefena: flags & 4 != 0, dsize: flags & 8 != 0,
                ..RxqContext::default()
            };
            let m = c.masked();
            prop_assert_eq!(m.head, head & 0x1FFF);
            prop_assert_eq!(m.base, base & field_mask(57));
            prop_assert_eq!(m.rxmax, rxmax & 0x3FFF);
            prop_assert_eq!(m.lrxqthresh, lrx & 7);
            prop_assert_eq!((m.crcstrip, m.l2tsel, m.prefena, m.dsize),
                (c.crcstrip, c.l2tsel, c.prefena, c.dsize));
            prop_assert_eq!(RxqContext::decode(&m.encode()), m);
        }

        #[test]
        fn tx_contexts_round_trip(
            base in any::<u64>(), wb in any::<u64>(), qlen in any::<u16>(),
            rdylist in any::<u16>(), crc in any::<u32>(), cpuid in any::<u8>()
        ) {
            let c = TxqContext {
                base, head_wb_addr: wb, qlen, rdylist, crc, cpuid,
                new_context: true, head_wb_ena: true,
                ..TxqContext::default()
            };
            let m = c.masked();
            prop_assert_eq!((m.base, m.head_wb_addr), (base & field_mask(57), wb));
            prop_assert_eq!((m.qlen, m.rdylist, m.crc, m.cpuid),
                (qlen & 0x1FFF, rdylist & 0x3FF, crc, cpuid));
        }
    }
}
