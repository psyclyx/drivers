//! The calibration results (`iwl-phy-db.c`): the initialization image
//! measures the radio and hands the results over in
//! `CALIB_RES_NOTIF_PHY_DB`; the runtime image wants them back in
//! `PHY_DB_CMD`, before its own calibration, in a fixed order.
//!
//! [`PhyDb`] keeps them in one piece of the caller's DMA memory, so that
//! each goes back without another copy.

use hw::{BusAddr, DmaBuffer, Segment};

use super::cmd::half;
use crate::wire::cmd::IWL_FIRST_TB_SIZE;

/// `IWL_PHY_DB_CFG`.
const CFG: u16 = 1;
/// `IWL_PHY_DB_CALIB_NCH`.
const CALIB_NCH: u16 = 2;
/// `IWL_PHY_DB_CALIB_CHG_PAPD`.
const CALIB_CHG_PAPD: u16 = 4;
/// `IWL_PHY_DB_CALIB_CHG_TXP`.
const CALIB_CHG_TXP: u16 = 5;

/// Channel groups of a kind. Linux sizes its lists by the first group it
/// hears; no firmware has had more than nine (`IWL_NUM_PAPD_CH_GROUPS`,
/// `IWL_NUM_TXP_CH_GROUPS`).
const GROUPS: usize = 16;

/// How much of a result travels in the command itself: the first buffer of
/// a command has to be full.
const COPIED: usize = IWL_FIRST_TB_SIZE - 4 - HEAD;
/// `sizeof(struct iwl_phy_db_cmd)`: `type`, `length`.
const HEAD: usize = 4;

/// Why a result was not kept.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Refused {
    /// Shorter than it says.
    Short,
    /// Of a type Linux does not know either ("Unknown section").
    Type(u16),
    /// A channel group beyond the table.
    Group(u16),
    /// The memory is full.
    Full,
}

/// A result: where it is and how long (0: none).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Entry {
    at: u32,
    len: u16,
    /// What of it goes into the command itself.
    first: [u8; COPIED],
}

/// The results of one calibration.
#[derive(Debug)]
pub struct PhyDb<D> {
    mem: D,
    used: usize,
    cfg: Entry,
    nch: Entry,
    papd: [Entry; GROUPS],
    txp: [Entry; GROUPS],
}

/// One `PHY_DB_CMD`: the bytes that go in the command, and the rest.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Command {
    /// `struct iwl_phy_db_cmd` and the data's first bytes.
    pub head: [u8; HEAD + COPIED],
    /// How many of them count.
    pub head_len: usize,
    /// The remaining data.
    pub rest: Option<Segment>,
}

impl<D: DmaBuffer> PhyDb<D> {
    /// How much memory the results of any device known need.
    pub const BYTES: usize = 64 * 1024;

    /// An empty store in `mem`.
    pub fn new(mem: D) -> Self {
        Self {
            mem,
            used: 0,
            cfg: Entry::default(),
            nch: Entry::default(),
            papd: [Entry::default(); GROUPS],
            txp: [Entry::default(); GROUPS],
        }
    }

    /// Forget everything.
    pub fn clear(&mut self) {
        self.used = 0;
        self.cfg = Entry::default();
        self.nch = Entry::default();
        self.papd = [Entry::default(); GROUPS];
        self.txp = [Entry::default(); GROUPS];
    }

    /// `iwl_phy_db_set_section()`: keep the result in the notification
    /// `b`. One that comes again replaces the first.
    pub fn set(&mut self, b: &[u8]) -> Result<(), Refused> {
        let (Some(ty), Some(len)) = (half(b, 0), half(b, 2)) else {
            return Err(Refused::Short);
        };
        let data = b.get(HEAD..HEAD + usize::from(len)).ok_or(Refused::Short)?;
        let slot = match ty {
            CFG => &mut self.cfg,
            CALIB_NCH => &mut self.nch,
            CALIB_CHG_PAPD | CALIB_CHG_TXP => {
                let g = half(data, 0).ok_or(Refused::Short)?;
                let list = if ty == CALIB_CHG_PAPD {
                    &mut self.papd
                } else {
                    &mut self.txp
                };
                list.get_mut(usize::from(g)).ok_or(Refused::Group(g))?
            }
            t => return Err(Refused::Type(t)),
        };
        // In its old place when it fits there.
        let (at, next) = if data.len() <= usize::from(slot.len) {
            (slot.at as usize, self.used)
        } else {
            (self.used, self.used + data.len().next_multiple_of(4))
        };
        if at + data.len() > self.mem.len() {
            return Err(Refused::Full);
        }
        self.mem.write_bytes(at, data);
        self.mem.sync_for_device(at, data.len());
        let mut first = [0; COPIED];
        for (d, s) in first.iter_mut().zip(data) {
            *d = *s;
        }
        *slot = Entry {
            at: at as u32,
            len,
            first,
        };
        self.used = next;
        Ok(())
    }

    /// How many results there are.
    #[must_use]
    pub fn len(&self) -> usize {
        (0..Self::SLOTS)
            .filter(|i| self.slot(*i).1.len != 0)
            .count()
    }
    /// Is there none?
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    const SLOTS: usize = 2 + 2 * GROUPS;

    /// Slot `i` in the order of `iwl_send_phy_db_data()`.
    fn slot(&self, i: usize) -> (u16, Entry) {
        match i {
            0 => (CFG, self.cfg),
            1 => (CALIB_NCH, self.nch),
            i if i < 2 + GROUPS => (CALIB_CHG_PAPD, self.papd[i - 2]),
            i => (
                CALIB_CHG_TXP,
                self.txp.get(i - 2 - GROUPS).copied().unwrap_or_default(),
            ),
        }
    }

    /// The first command from slot `from` on and the slot after it, in the
    /// order of `iwl_send_phy_db_data()`; `None` once all are through.
    #[must_use]
    pub fn command(&self, from: usize) -> Option<(Command, usize)> {
        let i = (from..Self::SLOTS).find(|i| self.slot(*i).1.len != 0)?;
        let (ty, e) = self.slot(i);
        let (at, len) = (e.at as usize, usize::from(e.len));
        let n = len.min(COPIED);
        let mut head = [0u8; HEAD + COPIED];
        head[..2].copy_from_slice(&ty.to_le_bytes());
        head[2..4].copy_from_slice(&e.len.to_le_bytes());
        head[HEAD..].copy_from_slice(&e.first);
        let rest = (len > n).then(|| {
            Segment::new(
                BusAddr(self.mem.bus_addr().0 + (at + n) as u64),
                (len - n) as u32,
            )
        });
        Some((
            Command {
                head,
                head_len: HEAD + n,
                rest,
            },
            i + 1,
        ))
    }
}
