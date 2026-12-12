//! The TX queues and their registers (Linux `main.h` `enum
//! rtw_tx_queue_type`, `pci.h` `RTK_PCI_TXBD_*`, `pci.c`
//! `rtw_pci_tx_queue_idx_addr[]`, `max_num_of_tx_queue()`,
//! `rtw_pci_get_tx_qsel()`, the `IMR_*DOK` bits `rtw_pci_interrupt_threadfn()`
//! dispatches on; `tx.c` `ac_to_hwq[]`).

use crate::regs;
use crate::wire::txdesc::qsel;

/// `enum rtw_tx_queue_type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(u8)]
pub enum TxQueue {
    /// `RTW_TX_QUEUE_BK`.
    Bk = 0,
    /// `RTW_TX_QUEUE_BE`.
    Be = 1,
    /// `RTW_TX_QUEUE_VI`.
    Vi = 2,
    /// `RTW_TX_QUEUE_VO`.
    Vo = 3,
    /// `RTW_TX_QUEUE_BCN`: the reserved page; one descriptor, no index.
    Bcn = 4,
    /// `RTW_TX_QUEUE_MGMT`.
    Mgmt = 5,
    /// `RTW_TX_QUEUE_HI0`.
    Hi0 = 6,
    /// `RTW_TX_QUEUE_H2C` (3081 parts).
    H2c = 7,
}

/// `RTK_MAX_TX_QUEUE_NUM`.
pub const TX_QUEUES: usize = 8;

/// The interrupt word and bit that say a queue's descriptors were consumed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DokBit {
    /// `irq_status[3]` (`HISR3`) rather than `irq_status[0]`.
    pub isr3: bool,
    /// The bit.
    pub mask: u32,
}

impl TxQueue {
    /// Every queue, in Linux's order.
    pub const ALL: [Self; TX_QUEUES] = [
        Self::Bk,
        Self::Be,
        Self::Vi,
        Self::Vo,
        Self::Bcn,
        Self::Mgmt,
        Self::Hi0,
        Self::H2c,
    ];

    /// `ac_to_hwq[]`: the queue of mac80211 access category `ac`
    /// (`IEEE80211_AC_VO` = 0 .. `_BK` = 3; anything else is BE, as Linux warns and does).
    #[must_use]
    pub const fn for_ac(ac: u8) -> Self {
        match ac {
            0 => Self::Vo,
            1 => Self::Vi,
            3 => Self::Bk,
            _ => Self::Be,
        }
    }

    /// `RTK_PCI_TXBD_DESA_*`: the descriptor base register.
    #[must_use]
    pub const fn desa(self) -> usize {
        match self {
            Self::Bk => regs::TXBD_DESA_BKQ.offset,
            Self::Be => regs::TXBD_DESA_BEQ.offset,
            Self::Vi => regs::TXBD_DESA_VIQ.offset,
            Self::Vo => regs::TXBD_DESA_VOQ.offset,
            Self::Bcn => regs::TXBD_DESA_BCNQ.offset,
            Self::Mgmt => regs::TXBD_DESA_MGMTQ.offset,
            Self::Hi0 => regs::TXBD_DESA_HI0Q.offset,
            Self::H2c => regs::TXBD_DESA_H2CQ.offset,
        }
    }

    /// `RTK_PCI_TXBD_NUM_*` (the beacon queue has none).
    #[must_use]
    pub const fn num(self) -> Option<usize> {
        Some(match self {
            Self::Bk => regs::TXBD_NUM_BKQ.offset,
            Self::Be => regs::TXBD_NUM_BEQ.offset,
            Self::Vi => regs::TXBD_NUM_VIQ.offset,
            Self::Vo => regs::TXBD_NUM_VOQ.offset,
            Self::Bcn => return None,
            Self::Mgmt => regs::TXBD_NUM_MGMTQ.offset,
            Self::Hi0 => regs::TXBD_NUM_HI0Q.offset,
            Self::H2c => regs::TXBD_NUM_H2CQ.offset,
        })
    }

    /// `rtw_pci_tx_queue_idx_addr[]` (the beacon queue has none).
    #[must_use]
    pub const fn idx(self) -> Option<usize> {
        Some(match self {
            Self::Bk => regs::TXBD_IDX_BKQ.offset,
            Self::Be => regs::TXBD_IDX_BEQ.offset,
            Self::Vi => regs::TXBD_IDX_VIQ.offset,
            Self::Vo => regs::TXBD_IDX_VOQ.offset,
            Self::Bcn => return None,
            Self::Mgmt => regs::TXBD_IDX_MGMTQ.offset,
            Self::Hi0 => regs::TXBD_IDX_HI0Q.offset,
            Self::H2c => regs::TXBD_IDX_H2CQ.offset,
        })
    }

    /// `max_num_of_tx_queue()`: Linux's ring length.
    #[must_use]
    pub const fn linux_len(self) -> u16 {
        match self {
            Self::Be => 256,
            Self::Bcn => 1,
            _ => 128,
        }
    }

    /// `rtw_pci_get_tx_qsel()`: the queue select a queue forces (`None`:
    /// the frame's TID, `skb->priority`).
    #[must_use]
    pub const fn qsel(self) -> Option<u8> {
        match self {
            Self::Bcn => Some(qsel::BEACON),
            Self::H2c => Some(qsel::H2C),
            Self::Mgmt => Some(qsel::MGMT),
            Self::Hi0 => Some(qsel::HIGH),
            _ => None,
        }
    }

    /// The `IMR_*DOK` bit (`None` for the beacon queue, which has no interrupt).
    #[must_use]
    pub const fn dok(self) -> Option<DokBit> {
        use crate::irq::bits::{
            IMR_BEDOK, IMR_BKDOK, IMR_H2CDOK, IMR_HIGHDOK, IMR_MGNTDOK, IMR_VIDOK, IMR_VODOK,
        };
        let (isr3, mask) = match self {
            Self::Bk => (false, IMR_BKDOK),
            Self::Be => (false, IMR_BEDOK),
            Self::Vi => (false, IMR_VIDOK),
            Self::Vo => (false, IMR_VODOK),
            Self::Bcn => return None,
            Self::Mgmt => (false, IMR_MGNTDOK),
            Self::Hi0 => (false, IMR_HIGHDOK),
            Self::H2c => (true, IMR_H2CDOK),
        };
        Some(DokBit { isr3, mask })
    }

    /// `__rtw_pci_flush_queues()` skips these: the beacon, H2C and high queues.
    #[must_use]
    pub const fn flushable(self) -> bool {
        !matches!(self, Self::Bcn | Self::H2c | Self::Hi0)
    }

    /// The queue's bit in a mask of queues (`BIT(queue)`).
    #[must_use]
    pub const fn bit(self) -> u8 {
        1 << self as u8
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn registers_are_linux() {
        assert_eq!(TxQueue::Be.idx(), Some(0x3a8));
        assert_eq!(TxQueue::H2c.desa(), 0x1320);
        assert_eq!(TxQueue::Mgmt.num(), Some(0x380));
        assert_eq!(TxQueue::Bcn.idx(), None);
        assert_eq!(TxQueue::for_ac(0), TxQueue::Vo);
        assert_eq!(TxQueue::for_ac(9), TxQueue::Be);
        assert_eq!(TxQueue::Be.linux_len(), 256);
        for q in TxQueue::ALL {
            assert_eq!(q.dok().is_none(), q == TxQueue::Bcn);
        }
    }
}
