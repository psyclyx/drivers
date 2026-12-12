//! Doorbell values (`bnxt.h`: `DB_KEY_*`, `DB_IDX_VALID`, `DB_IRQ_DIS`,
//! `DBR_*`, `DB_RING_IDX()`, `DB_EPOCH()`, `DB_TOGGLE()`; `bnxt.c`
//! `bnxt_set_db()`, `bnxt_set_db_mask()`, `bnxt_db_nq()`,
//! `bnxt_db_nq_arm()`, `bnxt_db_cq()`, `BNXT_DB_CQ_ARM()`).
//!
//! Chips before P5 take a 32-bit store at `BAR1 + logical_id * 0x80`: a
//! key in the top nibble and the ring index in the low 24 bits. P5 and P7
//! take one 64-bit store at `BAR1 + db_offset` for every ring: the ring's
//! firmware id (`xid`) in bits 32..51, a type in the top nibble, the
//! index in the low 24 bits. P7 adds a valid bit and an epoch: the bit
//! of the raw (unwrapped) index that flips each time the producer or
//! consumer wraps, moved to bit 24, so the chip can tell a full ring from
//! an empty one; a CQ arm on P7 also echoes the toggle its last
//! notification carried. Every value here is a pure function of the ring
//! and the index, proved in `proofs.rs`.

/// `DB_IDX_MASK`, `DBR_INDEX_MASK`: the index field.
pub const IDX_MASK: u32 = 0x00ff_ffff;
/// `DB_IDX_VALID`.
pub const DB_IDX_VALID: u32 = 1 << 26;
/// `DB_IRQ_DIS`.
pub const DB_IRQ_DIS: u32 = 1 << 27;
/// `DB_KEY_TX`.
pub const DB_KEY_TX: u32 = 0x0 << 28;
/// `DB_KEY_RX`.
pub const DB_KEY_RX: u32 = 0x1 << 28;
/// `DB_KEY_CP`.
pub const DB_KEY_CP: u32 = 0x2 << 28;

/// `DBR_EPOCH_SFT`.
pub const DBR_EPOCH_SFT: u32 = 24;
/// `DBR_TOGGLE_SFT`.
pub const DBR_TOGGLE_SFT: u32 = 25;
/// `DBR_XID_SFT`.
pub const DBR_XID_SFT: u32 = 32;
/// `DBR_XID_MASK` (after the shift: 20 bits).
pub const DBR_XID_MASK: u64 = 0xf_ffff;
/// `DBR_PATH_L2`.
pub const DBR_PATH_L2: u64 = 1 << 56;
/// `DBR_VALID` (P7).
pub const DBR_VALID: u64 = 1 << 58;
/// `DBR_TYPE_SQ`.
pub const DBR_TYPE_SQ: u64 = 0x0 << 60;
/// `DBR_TYPE_SRQ`.
pub const DBR_TYPE_SRQ: u64 = 0x2 << 60;
/// `DBR_TYPE_CQ`.
pub const DBR_TYPE_CQ: u64 = 0x4 << 60;
/// `DBR_TYPE_CQ_ARMALL`.
pub const DBR_TYPE_CQ_ARMALL: u64 = 0x6 << 60;
/// `DBR_TYPE_NQ`.
pub const DBR_TYPE_NQ: u64 = 0xa << 60;
/// `DBR_TYPE_NQ_ARM`.
pub const DBR_TYPE_NQ_ARM: u64 = 0xb << 60;
/// `DBR_TYPE_NQ_MASK`: what P7 writes for an NQ update (`BNXT_DB_NQ_P7`).
pub const DBR_TYPE_NQ_MASK: u64 = 0xe << 60;

/// Stride of the per-ring doorbells before P5 (`map_idx * 0x80`).
pub const LEGACY_STRIDE: usize = 0x80;
/// `DB_PF_OFFSET_P5`: a P5 PF's doorbell.
pub const DB_PF_OFFSET_P5: usize = 0x10000;
/// `DB_VF_OFFSET_P5`.
pub const DB_VF_OFFSET_P5: usize = 0x4000;

/// The doorbell format of a chip generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DbFormat {
    /// 32-bit, per ring (`BNXT_FLAG_CHIP_P5_PLUS` clear). `double`:
    /// every store is made twice (`BNXT_FLAG_DOUBLE_DB`, chips before P4).
    Legacy {
        /// Write each value twice.
        double: bool,
    },
    /// 64-bit, shared (`BNXT_FLAG_CHIP_P5_PLUS`).
    P5,
    /// 64-bit with `DBR_VALID`, epoch and toggle (`BNXT_FLAG_CHIP_P7`).
    P7,
}

impl DbFormat {
    /// 64-bit stores?
    #[must_use]
    pub const fn is_wide(self) -> bool {
        !matches!(self, Self::Legacy { .. })
    }
}

/// What a ring is, for its doorbell key (`bnxt_set_db()`'s ring types).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DbRing {
    /// A TX ring.
    Tx,
    /// An RX or aggregation ring.
    Rx,
    /// A completion ring.
    Cq,
    /// A notification queue (P5 and later).
    Nq,
}

/// What a doorbell store says.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DbOp {
    /// New producer index (TX, RX, AGG).
    Produce,
    /// Consumer index, interrupts or notifications stay off
    /// (`BNXT_DB_CQ`, `DBR_TYPE_CQ`, `BNXT_DB_NQ_P5/P7`).
    Update,
    /// Consumer index and re-arm (`BNXT_DB_CQ_ARM`,
    /// `DBR_TYPE_CQ_ARMALL` with the toggle on P7, `BNXT_DB_NQ_ARM_P5`).
    Arm {
        /// The toggle the CQ's last notification carried (P7 only).
        toggle: u8,
    },
}

/// One ring's doorbell: where it is and how its values are built (Linux
/// `struct bnxt_db_info`). Plain data, `Copy`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Doorbell {
    /// Byte offset in BAR1.
    pub offset: usize,
    /// Format.
    pub format: DbFormat,
    /// The ring.
    pub ring: DbRing,
    /// Firmware ring id (`xid`), P5 and later.
    pub xid: u16,
    /// `log2` of the ring's entries.
    pub log_size: u8,
}

/// A value to store: 32 or 64 bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DbValue {
    /// `writel()`.
    Narrow(u32),
    /// `writeq()`.
    Wide(u64),
}

impl Doorbell {
    /// The doorbell of ring `xid` (`logical_id`, its MSI-X / doorbell
    /// index before P5) on a chip with `format`, whose P5+ doorbell is at
    /// `db_offset` (`bnxt_set_db()`).
    #[must_use]
    pub const fn new(
        format: DbFormat,
        ring: DbRing,
        logical_id: u16,
        xid: u16,
        log_size: u8,
        db_offset: usize,
    ) -> Self {
        let offset = match format {
            DbFormat::Legacy { .. } => logical_id as usize * LEGACY_STRIDE,
            _ => db_offset,
        };
        Self {
            offset,
            format,
            ring,
            xid,
            log_size,
        }
    }

    /// The value for raw (unwrapped) index `raw` and operation `op`.
    #[inline(always)]
    #[must_use]
    pub const fn value(&self, raw: u32, op: DbOp) -> DbValue {
        encode(self.format, self.ring, self.xid, self.log_size, raw, op)
    }
}

/// `DB_RING_IDX()`: the index masked to the ring, plus on P7 the epoch:
/// bit `log_size` of the raw index moved to bit 24 (`DB_EPOCH()`, with
/// `db_epoch_mask = ring_mask + 1` and `db_epoch_shift = DBR_EPOCH_SFT -
/// ilog2(db_epoch_mask)`).
#[inline(always)]
#[must_use]
pub const fn ring_idx(format: DbFormat, log_size: u8, raw: u32) -> u32 {
    let mask = if log_size >= 24 {
        IDX_MASK
    } else {
        (1u32 << log_size) - 1
    };
    let idx = raw & mask;
    match format {
        DbFormat::P7 if log_size <= 24 => {
            let epoch = (raw >> log_size) & 1;
            idx | (epoch << DBR_EPOCH_SFT)
        }
        _ => idx,
    }
}

/// The doorbell value (pure).
#[inline(always)]
#[must_use]
pub const fn encode(
    format: DbFormat,
    ring: DbRing,
    xid: u16,
    log_size: u8,
    raw: u32,
    op: DbOp,
) -> DbValue {
    let idx = ring_idx(format, log_size, raw);
    match format {
        DbFormat::Legacy { .. } => {
            let key = match (ring, op) {
                (DbRing::Tx, _) => DB_KEY_TX,
                (DbRing::Rx, _) => DB_KEY_RX,
                // CQs and the pre-P5 "NQ" (a completion ring) share CP keys.
                (_, DbOp::Arm { .. }) => DB_KEY_CP | DB_IDX_VALID,
                _ => DB_KEY_CP | DB_IDX_VALID | DB_IRQ_DIS,
            };
            DbValue::Narrow(key | idx)
        }
        DbFormat::P5 | DbFormat::P7 => {
            let p7 = matches!(format, DbFormat::P7);
            let ty = match (ring, op) {
                (DbRing::Tx, _) => DBR_TYPE_SQ,
                (DbRing::Rx, _) => DBR_TYPE_SRQ,
                (DbRing::Cq, DbOp::Arm { .. }) => DBR_TYPE_CQ_ARMALL,
                (DbRing::Cq, _) => DBR_TYPE_CQ,
                (DbRing::Nq, DbOp::Arm { .. }) => DBR_TYPE_NQ_ARM,
                (DbRing::Nq, _) => {
                    if p7 {
                        DBR_TYPE_NQ_MASK
                    } else {
                        DBR_TYPE_NQ
                    }
                }
            };
            let toggle = match (ring, op) {
                (DbRing::Cq, DbOp::Arm { toggle }) if p7 => ((toggle & 3) as u64) << DBR_TOGGLE_SFT,
                _ => 0,
            };
            let mut v = DBR_PATH_L2 | ty | ((xid as u64 & DBR_XID_MASK) << DBR_XID_SFT);
            if p7 {
                v |= DBR_VALID;
            }
            DbValue::Wide(v | toggle | idx as u64)
        }
    }
}

/// A decoded 64-bit doorbell (for a model).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WideDb {
    /// `DBR_TYPE_*` (the top nibble).
    pub ty: u8,
    /// `xid`.
    pub xid: u16,
    /// Index field (low 24 bits).
    pub idx: u32,
    /// Epoch bit.
    pub epoch: bool,
    /// Toggle.
    pub toggle: u8,
    /// `DBR_VALID`.
    pub valid: bool,
    /// `DBR_PATH_L2`.
    pub l2: bool,
}

impl WideDb {
    /// Decode.
    #[must_use]
    pub const fn decode(v: u64) -> Self {
        Self {
            ty: (v >> 60) as u8,
            xid: ((v >> DBR_XID_SFT) & DBR_XID_MASK) as u16,
            idx: v as u32 & IDX_MASK,
            epoch: (v >> DBR_EPOCH_SFT) & 1 != 0,
            toggle: ((v >> DBR_TOGGLE_SFT) & 3) as u8,
            valid: v & DBR_VALID != 0,
            l2: v & DBR_PATH_L2 != 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn legacy_values_match_bnxt_db_write_and_cp_flags() {
        let tx = Doorbell::new(DbFormat::Legacy { double: false }, DbRing::Tx, 3, 7, 8, 0);
        assert_eq!(tx.offset, 3 * 0x80);
        assert_eq!(tx.value(0x105, DbOp::Produce), DbValue::Narrow(0x05));
        let cq = Doorbell::new(DbFormat::Legacy { double: false }, DbRing::Cq, 1, 7, 10, 0);
        // DB_CP_FLAGS / DB_CP_REARM_FLAGS
        assert_eq!(cq.value(5, DbOp::Update), DbValue::Narrow(0x2c00_0005));
        assert_eq!(
            cq.value(5, DbOp::Arm { toggle: 0 }),
            DbValue::Narrow(0x2400_0005)
        );
        let rx = Doorbell::new(DbFormat::Legacy { double: false }, DbRing::Rx, 2, 7, 9, 0);
        assert_eq!(rx.value(9, DbOp::Produce), DbValue::Narrow(0x1000_0009));
    }

    #[test]
    fn p5_and_p7_values() {
        let tx = Doorbell::new(DbFormat::P5, DbRing::Tx, 3, 0x1234, 8, 0x10000);
        assert_eq!(tx.offset, 0x10000);
        assert_eq!(
            tx.value(0x105, DbOp::Produce),
            DbValue::Wide(DBR_PATH_L2 | (0x1234u64 << 32) | 0x05)
        );
        let nq = Doorbell::new(DbFormat::P7, DbRing::Nq, 0, 2, 6, 0x10000);
        assert_eq!(
            nq.value(64 + 3, DbOp::Update),
            DbValue::Wide(
                DBR_PATH_L2 | DBR_VALID | DBR_TYPE_NQ_MASK | (2u64 << 32) | (1 << 24) | 3
            )
        );
        let cq = Doorbell::new(DbFormat::P7, DbRing::Cq, 0, 9, 4, 0x10000);
        assert_eq!(
            cq.value(5, DbOp::Arm { toggle: 2 }),
            DbValue::Wide(
                DBR_PATH_L2 | DBR_VALID | DBR_TYPE_CQ_ARMALL | (9u64 << 32) | (2 << 25) | 5
            )
        );
    }

    proptest! {
        #[test]
        fn wide_values_decode_back(p7: bool, ring in 0u8..4, xid in 0u16..=0xffff, log in 1u8..=16,
                                   raw: u32, arm: bool, tg in 0u8..4) {
            let format = if p7 { DbFormat::P7 } else { DbFormat::P5 };
            let ring = [DbRing::Tx, DbRing::Rx, DbRing::Cq, DbRing::Nq][ring as usize];
            let op = if arm { DbOp::Arm { toggle: tg } } else { DbOp::Update };
            let DbValue::Wide(v) = encode(format, ring, xid, log, raw, op) else {
                return Err(TestCaseError::fail("narrow on P5"));
            };
            let d = WideDb::decode(v);
            prop_assert_eq!(d.xid, xid);
            prop_assert_eq!(d.idx & !(1 << 24) & IDX_MASK, raw & ((1 << log) - 1));
            prop_assert!(d.l2);
            prop_assert_eq!(d.valid, p7);
            prop_assert_eq!(d.epoch, p7 && (raw >> log) & 1 == 1);
        }
    }
}
