//! Memory bandwidth votes that must not wait, for a governor that runs in
//! the scheduler. linux: vendor drivers/soc/qcom/dcvs/dcvs_fp.c.
//!
//! Two bus clock managers, DDR and the system cache, share the one TCS of
//! [`FastPath`]. How much each needs is up to the governor.
use crate::{Command, FastPath, Rpmh, Set, bcm::Vote};
use cmd_db::{Db, aux::Bcm};
use hw::{ByteSource, Diag, Sleep};

/// One bus clock manager with its conversion factors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Node {
    addr: u32,
    /// Thousands of the unit in the command database.
    unit: u32,
    width: u16,
}
impl Node {
    /// `None` without an address, or for a unit below 1000, by which Linux
    /// would divide by zero.
    #[must_use]
    pub const fn new(addr: u32, factors: &Bcm) -> Option<Self> {
        let unit = factors.unit / 1000;
        if addr == 0 || unit == 0 {
            return None;
        }
        Some(Self {
            addr,
            unit,
            width: factors.width,
        })
    }
    /// Look a manager up by name: `MC4` for DDR and `SH5` for the cache on
    /// the SM8850. linux: `populate_bcm_data`.
    pub fn find<B: ByteSource>(db: &Db<B>, name: &str) -> Option<Self> {
        let e = db.get(name)?;
        Self::new(e.addr, &Bcm::read(db, &e)?)
    }
    /// The vote for a clock in kHz. It saturates, where Linux drops bits.
    #[must_use]
    pub const fn vote(&self, khz: u32) -> Vote {
        Vote {
            x: 0,
            y: khz as u64 * self.width as u64 / self.unit as u64,
        }
    }
    const fn command(&self, vote: Vote) -> Command {
        Command::new(self.addr, vote.arbitrated())
    }
}

/// The votes of the governor. There can be only one on an RSC.
#[derive(Debug)]
pub struct Memory {
    nodes: [Node; 2],
    khz: [u32; 2],
}
impl Memory {
    /// Prepare the fast path, and vote for nothing in sleep and for the
    /// least on wake-up. Nothing is requested until [`Memory::set`].
    /// linux: `qcom_dcvs_fp_probe`.
    pub async fn start<H, R>(
        h: &H,
        rsc: &mut R,
        ddr: Node,
        cache: Node,
    ) -> Result<Self, <R as Rpmh>::Error>
    where
        H: Sleep + Diag + ?Sized,
        R: Rpmh + FastPath<Error = <R as Rpmh>::Error> + ?Sized,
    {
        let nodes = [ddr, cache];
        let same = |y| nodes.map(|n| n.command(Vote { x: 0, y }));
        rsc.arm(&same(0))?;
        rsc.write(h, Set::Sleep, &same(0)).await?;
        rsc.write(h, Set::Wake, &same(1)).await?;
        Ok(Self { nodes, khz: [0; 2] })
    }
    /// Request a clock in kHz for DDR and for the cache, and do not wait
    /// for the answer. `None` keeps the last vote, which is zero at first.
    /// It fails if the last request is still being sent, and changes
    /// nothing then. linux: `ddrllcc_fp_commit`.
    pub async fn set<H, R>(
        &mut self,
        h: &H,
        rsc: &mut R,
        ddr: Option<u32>,
        cache: Option<u32>,
    ) -> Result<(), R::Error>
    where
        H: Sleep + Diag + ?Sized,
        R: FastPath + ?Sized,
    {
        let mask = u16::from(ddr.is_some()) | u16::from(cache.is_some()) << 1;
        if mask == 0 {
            return Ok(());
        }
        let khz = [ddr.unwrap_or(self.khz[0]), cache.unwrap_or(self.khz[1])];
        let [a, b] = &self.nodes;
        let values = [a.vote(khz[0]), b.vote(khz[1])].map(Vote::arbitrated);
        rsc.fire(h, &values, mask).await?;
        self.khz = khz;
        Ok(())
    }
    /// The clocks of the last requests that went out, DDR first.
    #[must_use]
    pub const fn khz(&self) -> [u32; 2] {
        self.khz
    }
}
