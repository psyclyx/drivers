//! The unit as its bus master sees it, for a device model that embeds a
//! [`Model`] and translates its own traffic through it. Needs the bus
//! and nothing else of a simulation.
use super::{Abort, Model};
use hw::BusAddr;
use iommu::Access;
use sim::Bus;
use smmu_v2::{
    Query, Resume, Route,
    regs::{CFCFG, CONTEXTIDR, FSR, HUPCF, SCTLR, SS, TCR, TTBR0},
};

/// One access of the master.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Transaction {
    /// Stream, address and direction.
    pub query: Query,
    /// What FSYNR1 reports about the requester if this faults. The
    /// encoding is the master's.
    pub client: u32,
}

impl From<Query> for Transaction {
    fn from(query: Query) -> Self {
        Self { query, client: 0 }
    }
}

/// Why a transaction got no address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// Terminated by its own fault.
    Fault(Abort),
    /// Terminated because an earlier fault is outstanding.
    UnderFault,
    /// Neither terminated nor completed. Ask [`Model::released`] what
    /// became of it.
    Held(Held),
    /// The unit is in local halt and accepts nothing.
    Halted,
}

/// A transaction waiting in the unit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Held {
    bank: u8,
    /// Resumes issued before the fault, for the faulting transaction.
    /// None for one queued behind it.
    faulted: Option<usize>,
}

/// A transfer ended early.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Interrupted {
    /// Bytes completed before.
    pub done: usize,
    /// What happened to the rest.
    pub why: Refusal,
}

impl Model {
    /// Where a stream goes at the moment.
    #[must_use]
    pub fn route(&self, sid: u16) -> Route {
        self.find(sid)
    }

    /// Table base and tag of a bank as currently programmed.
    #[must_use]
    pub fn table(&self, bank: u8) -> (u64, u32) {
        let page = self.caps.bank(bank);
        (
            self.pair(page + TTBR0.offset),
            self.reg(page + CONTEXTIDR.offset),
        )
    }

    /// The master itself switches the table base of its bank. Like the
    /// Adreno microcode it enables the walks of both halves with that,
    /// whatever the driver had set. This
    /// invalidates nothing. Entries of both tables stay in the TLB, told
    /// apart by their ASIDs alone.
    ///
    /// # Panics
    /// The bank does not exist.
    pub fn switch_table(&mut self, bank: u8, ttbr0: u64, contextidr: u32) {
        assert!(bank < self.caps.banks, "no context bank {bank}");
        let page = self.caps.bank(bank);
        self.put(page + TTBR0.offset, ttbr0);
        self.set(page + CONTEXTIDR.offset, contextidr);
        let tcr = self.reg(page + TCR.offset);
        self.set(page + TCR.offset, tcr & !(1 << 7 | 1 << 23));
    }

    fn sctlr(&self, bank: u8) -> u32 {
        self.reg(self.caps.bank(bank) + SCTLR.offset)
    }

    fn outstanding(&self, bank: u8) -> bool {
        self.reg(self.caps.bank(bank) + FSR.offset) != 0
    }

    /// Translate one access. Uses cached entries first, and an entry
    /// stays valid until it is invalidated whatever memory says by then.
    /// The physical address is good up to the end of its 4 KiB page.
    pub fn transact(&mut self, bus: &Bus, t: Transaction) -> Result<u64, Refusal> {
        if self.halted() {
            return Err(Refusal::Halted);
        }
        let q = t.query;
        let bank = match self.find(q.sid) {
            Route::Bypass => return Ok(q.iova),
            Route::Translate(bank) if bank < self.caps.banks => bank,
            _ => {
                self.unmatched(q.sid);
                return Err(Refusal::Fault(Abort::Stream));
            }
        };
        let control = self.sctlr(bank);
        let behind = Held {
            bank,
            faulted: None,
        };
        if control & 1 != 0 && control & HUPCF == 0 && self.outstanding(bank) {
            return Err(if control & CFCFG != 0 {
                Refusal::Held(behind)
            } else {
                Refusal::UnderFault
            });
        }
        let fault = match self.lookup(bus, bank, q) {
            Ok(pa) => return Ok(pa),
            Err(fault) => fault,
        };
        let already = self.outstanding(bank);
        self.latch(bank, t, fault);
        Err(if control & CFCFG == 0 {
            Refusal::Fault(fault)
        } else if already {
            Refusal::Held(behind)
        } else {
            Refusal::Held(Held {
                bank,
                faulted: Some(self.resumed.len()),
            })
        })
    }

    /// The fate of a held transaction. None while it is still held. On
    /// [`Resume::Retry`] issue it again, on [`Resume::Terminate`] treat it
    /// as aborted.
    #[must_use]
    pub fn outcome(&self, held: Held) -> Option<Resume> {
        let Some(seen) = held.faulted else {
            let free = !self.outstanding(held.bank) || self.sctlr(held.bank) & CFCFG == 0;
            return free.then_some(Resume::Retry);
        };
        let mine = |r: &&(u8, bool)| r.0 == held.bank;
        match self.resumed.iter().skip(seen).find(mine) {
            Some((_, false)) => Some(Resume::Retry),
            Some((_, true)) => Some(Resume::Terminate),
            // Power went away under it.
            None if self.stalled & (1 << held.bank) == 0 => Some(Resume::Terminate),
            None => None,
        }
    }

    /// Move data between the master and memory, one page at a time.
    pub fn transfer(
        &mut self,
        bus: &mut Bus,
        mut t: Transaction,
        data: &mut [u8],
    ) -> Result<(), Interrupted> {
        let mut done = 0;
        while done < data.len() {
            let n = (data.len() - done).min(4096 - (t.query.iova as usize & 4095));
            let pa = self
                .transact(bus, t)
                .map_err(|why| Interrupted { done, why })?;
            let part = &mut data[done..done + n];
            match t.query.access {
                Access::Read => bus.read(BusAddr(pa), part),
                Access::Write => bus.write(BusAddr(pa), part),
            }
            t.query.iova = t.query.iova.wrapping_add(n as u64);
            done += n;
        }
        Ok(())
    }

    /// Is a transaction of this bank stalled?
    #[must_use]
    pub fn stalling(&self, bank: u8) -> bool {
        self.reg(self.caps.bank(bank) + FSR.offset) & SS != 0
    }
}
