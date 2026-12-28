//! Sleep records, DDR modes and the votes behind them.
//! linux: drivers/soc/qcom/qcom_stats.c, rpmh_v4_data.
use crate::{
    Error, Fault, Result, Unsupported,
    error::fault,
    regs::{DDR_ENTRY, DDR_MAGIC, DDR_MODES, MAGIC, SLEEP},
};
use hw::{Diag, Mmio, Sleep};
use rpmh::aoss::Aoss;
use rpmh_stats::Record;

/// Most modes the format has. linux: DDR_STATS_MAX_NUM_MODES.
pub const MODES: usize = 20;
/// Clients of the DDR. linux: MAX_DRV.
pub const CLIENTS: usize = 28;
/// Clients inside the always-on processor. linux: MAX_INT_DRV.
pub const INTERNAL: usize = 14;
/// Attempts to read a record that does not change meanwhile.
const TRIES: usize = 4;

/// Depth of a system sleep. Its place is that of the record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Depth {
    /// Always-on subsystem.
    Aosd,
    /// CX rail collapsed.
    Cxsd,
    /// DDR in self-refresh.
    Ddr,
}
/// What a DDR mode is. linux: print_ddr_stats.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Kind {
    /// Low-power mode with this number.
    Sleep(u8),
    /// Running.
    Frequency {
        /// Clock in MHz.
        mhz: u16,
        /// Index of the clock plan.
        plan: u8,
    },
    /// Neither, as the device says it.
    #[default]
    Other,
}
/// Time spent in one DDR mode.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Residency {
    /// The mode.
    pub kind: Kind,
    /// Entries. A frequency without any has not been used.
    pub count: u32,
    /// Ticks of the architectural counter.
    pub ticks: u64,
}
pub(crate) const fn kind(name: u32) -> Kind {
    match name >> 8 & 0xff {
        0 => Kind::Sleep(name as u8),
        1 => Kind::Frequency {
            mhz: (name >> 16) as u16,
            plan: name as u8 & 0x1f,
        },
        _ => Kind::Other,
    }
}
/// Bandwidth vote of a client, in units of the firmware.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Vote {
    /// This SoC has no such client.
    #[default]
    Absent,
    /// The firmware does not know it.
    Unknown,
    /// The vote.
    Bandwidth {
        /// Average.
        average: u16,
        /// Peak.
        peak: u16,
    },
}
pub(crate) const fn vote(v: u32) -> Vote {
    match v {
        0xdead_dead => Vote::Absent,
        0xffff_dead => Vote::Unknown,
        _ => Vote::Bandwidth {
            average: (v >> 14 & 0x3fff) as u16,
            peak: (v & 0x3fff) as u16,
        },
    }
}
/// Levels of the CX rail that are asked for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CxVotes {
    /// By client.
    pub clients: [u8; CLIENTS],
    /// By client inside the always-on processor.
    pub internal: [u8; INTERNAL],
    /// The outcome.
    pub result: u8,
}
/// Latest changes of a clock. linux: struct ddr_stats_change_his_info.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Changes {
    /// History word, as the device has it.
    pub history: u32,
    /// Times of the last two.
    pub at: [u64; 2],
}

/// The statistics.
pub struct Stats<M> {
    m: M,
}
impl<M: Mmio> Stats<M> {
    /// Attach without an access. There is nothing to start.
    pub const fn new(m: M) -> Self {
        Self { m }
    }
    fn record(&self, depth: Depth) -> [u32; 8] {
        let first = 8 * depth as usize;
        core::array::from_fn(|i| self.m.read(SLEEP.at(first + i, 4)))
    }
    /// Sleep record of the whole system. [`Record::version`] holds the
    /// four letters of its name. Two equal reads count as one record,
    /// where Linux reads once.
    pub fn sleep(&self, depth: Depth) -> Result<Record> {
        let mut old = self.record(depth);
        for _ in 0..TRIES {
            let v = self.record(depth);
            // The name has no byte of all ones.
            if v[0] == u32::MAX {
                return Err(Error::Gone);
            }
            if v == old {
                let long = |i: usize| u64::from(v[i + 1]) << 32 | u64::from(v[i]);
                return Ok(Record {
                    version: v[0],
                    count: v[1],
                    last_entered: long(2),
                    last_exited: long(4),
                    accumulated: long(6),
                });
            }
            old = v;
        }
        Err(Error::Device(Fault::Changing))
    }
    fn check(&self) -> Result<()> {
        match self.m.read(DDR_MAGIC) {
            MAGIC => Ok(()),
            u32::MAX => Err(Error::Gone),
            v => Err(Unsupported::Magic(v).into()),
        }
    }
    fn modes(&self) -> Result<usize> {
        self.check()?;
        match self.m.read(DDR_MODES) {
            u32::MAX => Err(Error::Gone),
            n if n as usize <= MODES => Ok(n as usize),
            n => Err(Unsupported::Modes(n).into()),
        }
    }
    /// Time in each DDR mode since boot. Times of frequencies are those of
    /// the last [`Self::sync`]. linux: qcom_stats_fill_ddr_stats.
    pub fn residency<'a>(&self, out: &'a mut [Residency; MODES]) -> Result<&'a [Residency]> {
        let n = self.modes()?;
        let word = |i| self.m.read(DDR_ENTRY.at(i, 4));
        for (i, r) in out.iter_mut().enumerate().take(n) {
            *r = Residency {
                kind: kind(word(4 * i)),
                count: word(4 * i + 1),
                ticks: u64::from(word(4 * i + 3)) << 32 | u64::from(word(4 * i + 2)),
            };
        }
        self.check()?;
        Ok(&out[..n])
    }
    /// Let the firmware bring the times of the frequencies up to date.
    /// linux: qcom_stats_ddr_freqsync_msg.
    pub async fn sync<H: Sleep + Diag + ?Sized, A: Aoss + ?Sized>(
        &mut self,
        h: &H,
        aoss: &mut A,
    ) -> Result<()> {
        aoss.send(h, b"{class: ddr, action: freqsync}")
            .await
            .map_err(fault)
    }
    // The answers share one place, hence `&mut self` in the callers.
    // linux: qcom_stats_get_ddr_stats_data_addr.
    async fn ask<const N: usize, H: Sleep + Diag + ?Sized, A: Aoss + ?Sized>(
        &mut self,
        h: &H,
        aoss: &mut A,
        what: &[u8],
    ) -> Result<[u32; N]> {
        aoss.send(h, what).await.map_err(fault)?;
        let first = 4 * self.modes()?;
        let v = core::array::from_fn(|i| self.m.read(DDR_ENTRY.at(first + i, 4)));
        self.check()?;
        Ok(v)
    }
    /// Bandwidth votes of all clients. linux: ddr_stats_get_ss_vote_info.
    pub async fn ddr_votes<H: Sleep + Diag + ?Sized, A: Aoss + ?Sized>(
        &mut self,
        h: &H,
        aoss: &mut A,
    ) -> Result<[Vote; CLIENTS]> {
        let v = self.ask(h, aoss, b"{class: ddr, res: drvs_ddr_votes}");
        Ok(v.await?.map(vote))
    }
    /// Votes for the CX rail. linux: cx_stats_get_ss_vote_info.
    pub async fn cx_votes<H: Sleep + Diag + ?Sized, A: Aoss + ?Sized>(
        &mut self,
        h: &H,
        aoss: &mut A,
    ) -> Result<CxVotes> {
        let v: [u32; 12] = self
            .ask(h, aoss, b"{class: misc_debug, res: cx_vote}")
            .await?;
        // Each group starts in a new word.
        let byte = |first: usize, i: usize| v[first + i / 4].to_le_bytes()[i % 4];
        Ok(CxVotes {
            clients: core::array::from_fn(|i| byte(0, i)),
            internal: core::array::from_fn(|i| byte(7, i)),
            result: byte(11, 0),
        })
    }
    /// Latest changes of the memory controller and of the system hub.
    /// linux: ddr_stats_get_change_his.
    pub async fn ddr_changes<H: Sleep + Diag + ?Sized, A: Aoss + ?Sized>(
        &mut self,
        h: &H,
        aoss: &mut A,
    ) -> Result<[Changes; 2]> {
        let v: [u32; 10] = self
            .ask(h, aoss, b"{class: misc_debug, res: ddr_his}")
            .await?;
        // Upper halves of both times, then the lower ones.
        Ok([0, 1].map(|i| {
            let time = |k: usize| u64::from(v[2 + 4 * i + k]) << 32 | u64::from(v[4 + 4 * i + k]);
            Changes {
                history: v[i],
                at: [time(0), time(1)],
            }
        }))
    }
}
