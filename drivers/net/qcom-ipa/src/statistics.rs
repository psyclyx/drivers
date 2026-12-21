//! IPA hardware counters, configured atomically with immediate commands.
//! linux: ipa_hw_stats.c and ipahal_get_offset_tethering.
use crate::{
    Area, Commands, Controller, Invalid, Result,
    command::memory,
    error::wire,
    regs::{
        STAT_DROP_CNT_BASE, STAT_DROP_CNT_MASK, STAT_FILTER_IPV4_BASE, STAT_FILTER_IPV6_BASE,
        STAT_QUOTA_BASE, STAT_QUOTA_MASK, STAT_ROUTER_IPV4_BASE, STAT_ROUTER_IPV6_BASE,
        STAT_TETHERING_BASE, STAT_TETHERING_MASK,
    },
};
use hw::{DmaBuffer, Hal, Mmio, Reg};
use ipa::{
    Command,
    command::{Pipeline, Region, Write},
    stats::{self, Counter, Drops, Tethering, Traffic},
};
/// One application statistics region and the active hardware lanes.
/// Masks use physical endpoint numbers.
#[derive(Clone, Copy, Debug)]
pub enum Plan<'a> {
    /// Enabled endpoints.
    Quota(u32),
    /// Receivers reporting head-of-line drops.
    Drops(u32),
    /// Source-indexed arrays of enabled destination masks.
    Tethering(&'a [u32; 32]),
    /// Shared filter and route counter space with one-based allocation.
    Rules(u8),
}
impl Plan<'_> {
    /// Named memory contract.
    pub const fn area(self) -> Area {
        match self {
            Self::Quota(_) => Area::ApQuota,
            Self::Drops(_) => Area::Drops,
            Self::Tethering(_) => Area::Tether,
            Self::Rules(_) => Area::Counters,
        }
    }
    /// Total local bytes, including tethering row headers.
    pub fn bytes(self) -> usize {
        match self {
            Self::Quota(m) => m.count_ones() as usize * stats::BYTES,
            Self::Drops(m) => m.count_ones() as usize * 8,
            Self::Tethering(rows) => Tethering::new(rows).bytes(),
            Self::Rules(n) => usize::from(n) * 16,
        }
    }
    /// Header to skip for reads that may clear hardware counters.
    pub fn skip(self) -> usize {
        if let Self::Tethering(rows) = self {
            Tethering::new(rows).sources().count_ones() as usize * 8
        } else {
            0
        }
    }
    /// Byte ranges in the local and DMA views.
    pub fn transfer(self) -> Result<(u16, u16)> {
        let at = self.skip();
        let n = self.bytes() - at;
        if n == 0 {
            return Err(Invalid::Table.into());
        }
        Ok((at as u16, n as u16))
    }
    fn program(self, local: u16, cmds: &mut [Command; 5]) -> usize {
        let base = u32::from(local);
        let write = |r: Reg<u32>, value| {
            Command::Register(Write {
                offset: r.offset as u32,
                value,
                mask: u32::MAX,
                pipeline: Pipeline::FULL,
            })
        };
        let (m, b, mask) = match self {
            Self::Quota(m) => (STAT_QUOTA_MASK, STAT_QUOTA_BASE, m),
            Self::Drops(m) => (STAT_DROP_CNT_MASK, STAT_DROP_CNT_BASE, m),
            Self::Tethering(rows) => (
                STAT_TETHERING_MASK,
                STAT_TETHERING_BASE,
                Tethering::new(rows).sources(),
            ),
            Self::Rules(_) => {
                for (cmd, r) in cmds.iter_mut().zip([
                    STAT_FILTER_IPV4_BASE,
                    STAT_FILTER_IPV6_BASE,
                    STAT_ROUTER_IPV4_BASE,
                    STAT_ROUTER_IPV6_BASE,
                ]) {
                    *cmd = write(r, base);
                }
                return 4;
            }
        };
        cmds[0] = write(m, mask);
        cmds[1] = write(b, base);
        2
    }
}
/// A single sampled result. Counter IDs start at one and traffic
/// indices are physical IPA endpoint numbers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sample {
    /// IPA traffic.
    Traffic(Traffic),
    /// Dropped packets.
    Drops(Drops),
    /// Filter or route hit count.
    Counter(Counter),
}
impl<M: Mmio, D: DmaBuffer> Commands<'_, M, D> {
    /// Interpret the most recent [`Controller::sample`] using the same plan.
    /// Specify the second endpoint only for tethering.
    pub fn decode(&self, plan: Plan<'_>, index: u8, peer: Option<u8>) -> Result<Sample> {
        let (b, n) = self.readback()?;
        let (skip, bytes) = plan.transfer()?;
        if n != usize::from(bytes) {
            return Err(Invalid::Table.into());
        }
        Ok(match (plan, peer) {
            (Plan::Quota(mask), None) => {
                Sample::Traffic(Traffic::quota(&b, mask, index).map_err(wire)?)
            }
            (Plan::Drops(mask), None) => Sample::Drops(Drops::read(&b, mask, index).map_err(wire)?),
            (Plan::Rules(count), None) if index != 0 && index <= count => {
                Sample::Counter(Counter::read(&b, index).map_err(wire)?)
            }
            (Plan::Tethering(rows), Some(dest)) => {
                let at = Tethering::new(rows)
                    .offset(index, dest)
                    .ok_or(Invalid::Endpoint)?
                    - usize::from(skip);
                Sample::Traffic(Traffic::read(&b, at).map_err(wire)?)
            }
            _ => return Err(Invalid::Table.into()),
        })
    }
}
impl<M: Mmio, S: Mmio> Controller<'_, M, S> {
    /// Install and clear one counter block. The caller provides temporary
    /// host workspace of [`Plan::bytes`] bytes only for tethering.
    pub async fn statistics<G: Mmio, D: DmaBuffer>(
        &self,
        h: &impl Hal,
        c: &mut Commands<'_, G, D>,
        plan: Plan<'_>,
        scratch: &mut [u8],
    ) -> Result<()> {
        self.check_command(c)?;
        let hardware = self.hardware()?;
        let n = plan.bytes();
        let local = self.local(plan.area(), 0, n as u16)?;
        let mut cmds = [Command::barrier(Pipeline::HPS); 5];
        let count = plan.program(local, &mut cmds);
        if count >= c.limit() {
            return Err(Invalid::Capacity.into());
        }
        let system = match plan {
            Plan::Tethering(rows) => {
                let matrix = Tethering::new(rows);
                if matrix.sources() & !hardware.tx != 0
                    || rows.iter().any(|v| v & !hardware.rx != 0)
                {
                    return Err(Invalid::Direction.into());
                }
                matrix.initialize(scratch).map_err(wire)?;
                c.stage(n, |d| d.write_bytes(0, &scratch[..n]))?
            }
            Plan::Quota(mask) if mask & !(hardware.tx | hardware.rx) != 0 => {
                return Err(Invalid::Endpoint.into());
            }
            Plan::Drops(mask) if mask & !hardware.rx != 0 => return Err(Invalid::Direction.into()),
            _ => c.stage(n, |d| d.zero(0, n))?,
        };
        cmds[count] = memory(
            Region {
                system,
                local,
                size: n as u16,
            },
            Pipeline::FULL,
        );
        c.execute(h, self.config.timeouts.transfer, &cmds[..=count])
            .await
    }
    /// Copy one configured counter region, optionally clearing after reading.
    /// Only the data part of the sparse tethering table is sampled.
    pub async fn sample<G: Mmio, D: DmaBuffer>(
        &self,
        h: &impl Hal,
        c: &mut Commands<'_, G, D>,
        plan: Plan<'_>,
        clear: bool,
    ) -> Result<()> {
        let (at, n) = plan.transfer()?;
        self.read(h, c, plan.area(), at, n, clear).await
    }
}
