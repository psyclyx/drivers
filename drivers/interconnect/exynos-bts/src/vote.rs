//! Bandwidth aggregation and transactional interconnect votes.
//!
//! linux: bts_update_bw, bts_calc_bw and bus1_to_int_freq. Convert
//! bytes/s up to decimal kB/s before applying the Linux integer divisions.
//! Memory has four channels. NOCL2A links are two-channel.
use crate::{Error, Invalid, Latency, Result, error::clock};
use clock::{Demand, Pair, PairPlan, Provider};
use hw::{Diag, Sleep};

/// Directional reservations in bytes per second.
pub use interconnect::Traffic as Bandwidth;

fn kilobytes(bw: Bandwidth) -> Result<Bandwidth> {
    if (bw.read == 0 && bw.write == 0) != (bw.peak == 0) || (bw.peak == 0 && bw.rt != 0) {
        return Err(Error::Invalid(Invalid::Bandwidth));
    }
    Ok(Bandwidth {
        read: bw.read.div_ceil(1000),
        write: bw.write.div_ceil(1000),
        peak: bw.peak.div_ceil(1000),
        rt: bw.rt.div_ceil(1000),
    })
}
/// Internal network for a bandwidth consumer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fabric {
    /// First local two-channel fabric.
    Nocl2aa,
    /// Second local two-channel fabric.
    Nocl2ab,
    /// Main four-channel network.
    Nocl1a,
    /// Shared memory demand without a local attachment.
    Memory,
}

/// Physical path for a client.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Client {
    /// Local peak bandwidth accounting.
    pub fabric: Fabric,
    /// Interface width in bytes per cycle.
    pub width: u8,
    /// Count the real-time reservation.
    pub realtime: bool,
}

/// A BUS1 frequency and corresponding internal minimum.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Level {
    /// BUS1 in kHz.
    pub bus1: u32,
    /// INT in kHz.
    pub internal: u32,
}

/// Clock minima and bus timing in kHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    /// Memory interface.
    pub mif: u32,
    /// Interconnect.
    pub internal: u32,
    /// Required BUS1 bandwidth clock.
    pub bus1: u32,
    /// BUS1 operating point for timeout programming.
    pub selected: u32,
}

impl Plan {
    /// Both clock votes released.
    pub const OFF: Self = Self {
        mif: 0,
        internal: 0,
        bus1: 0,
        selected: 0,
    };
    /// Read timeout for the bus operating point associated with this request.
    pub const fn latency(self, ns: u32) -> Latency {
        if self.bus1 == 0 {
            Latency::NONE
        } else {
            Latency {
                bus1_mhz: self.selected / 1000,
                ns,
            }
        }
    }
}
/// Configurable clock binding and client topology.
#[derive(Debug, Clone, Copy)]
pub struct Topology<'a, I> {
    /// Clock managing DRAM bandwidth.
    pub mif: I,
    /// Clock managing interconnect throughput.
    pub internal: I,
    /// Descending BUS1 levels. Empty for a one-to-one mapping.
    pub levels: &'a [Level],
    /// Apply NOCL2A and NOCL1A per-link peaks on Zuma.
    pub noc: bool,
}
impl<I: Eq> Topology<'_, I> {
    fn validate(&self) -> Result<()> {
        if self.mif == self.internal
            || self.levels.iter().any(|l| l.bus1 == 0 || l.internal == 0)
            || self
                .levels
                .windows(2)
                .any(|w| w[0].bus1 <= w[1].bus1 || w[0].internal < w[1].internal)
        {
            return Err(Error::Invalid(Invalid::Map));
        }
        Ok(())
    }
    /// Select the lowest available BUS1 operating point at or above
    /// the demand. Requests above the highest level saturate.
    pub fn lookup(&self, bus1: u32) -> Level {
        self.levels
            .iter()
            .rev()
            .find(|l| l.bus1 >= bus1)
            .or_else(|| self.levels.first())
            .copied()
            .unwrap_or(Level {
                bus1,
                internal: bus1,
            })
    }
}
const RANGE: Error = Error::Invalid(Invalid::Range);
fn add(dst: &mut u64, n: u64) -> Result<()> {
    *dst = dst.checked_add(n).ok_or(RANGE)?;
    Ok(())
}
// Preserve the order of the integer divisions in bts_calc_bw.
fn rate(kb: u64, width: u64, util: u64) -> Result<u32> {
    u32::try_from((kb / width).checked_mul(100).ok_or(RANGE)? / util).map_err(|_| RANGE)
}
#[derive(Clone, Copy, Default)]
struct Traffic {
    read: u64,
    write: u64,
    peak: u32,
}
impl Traffic {
    fn add(&mut self, bw: Bandwidth) -> Result<()> {
        add(&mut self.read, bw.read)?;
        add(&mut self.write, bw.write)
    }
    fn frequency(&self, lanes: u64) -> Result<u32> {
        Ok(self
            .peak
            .max(rate(self.read.max(self.write), 32 * lanes, 65)?))
    }
}
/// Calculate clock requirements from independent clients.
/// A nonempty BUS1 curve preserves its lowest INT floor even at idle.
/// Use [`Governor::stop`] to remove that floor.
pub fn calculate<I: Eq>(
    top: &Topology<'_, I>,
    clients: impl IntoIterator<Item = (Client, Bandwidth)>,
) -> Result<Plan> {
    top.validate()?;
    let mut total = Traffic::default();
    let mut links = [Traffic::default(); 2];
    let mut rt = 0;
    let mut peak = 0;
    for (client, bw) in clients {
        if client.width == 0 {
            return Err(Error::Invalid(Invalid::Client));
        }
        let b = kilobytes(bw)?;
        total.add(b)?;
        if client.realtime {
            add(&mut rt, b.rt)?;
        }
        if !top.noc {
            peak = peak.max(b.peak);
            continue;
        }
        let link = match client.fabric {
            Fabric::Memory => continue,
            Fabric::Nocl1a => &mut total,
            net => {
                let link = &mut links[usize::from(net == Fabric::Nocl2ab)];
                link.add(b)?;
                link
            }
        };
        link.peak = link.peak.max(rate(b.peak, u64::from(client.width), 65)?);
    }
    let sum = total.read.checked_add(total.write).ok_or(RANGE)?;
    let mif = rate(sum, 16, 65)?.max(rate(rt, 16, 40)?);
    let (bus1, global) = if top.noc {
        (
            links[0].frequency(2)?.max(links[1].frequency(2)?),
            total.frequency(4)?,
        )
    } else {
        (rate(peak.max(total.read.max(total.write) / 4), 16, 65)?, 0)
    };
    let level = top.lookup(bus1);
    Ok(Plan {
        mif,
        internal: global.max(level.internal),
        bus1,
        selected: level.bus1,
    })
}
/// Convert a kHz vote into a minimum frequency in hertz.
pub const fn demand(khz: u32) -> Demand {
    Demand::from_khz(khz)
}
impl PairPlan for Plan {
    const OFF: Self = Self::OFF;
    fn khz(self) -> [u32; 2] {
        [self.mif, self.internal]
    }
}
/// One pair of clock clients and N bandwidth reservations.
pub struct Governor<'a, I, const N: usize> {
    top: Topology<'a, I>,
    clients: [Client; N],
    votes: [Bandwidth; N],
    clocks: Pair<I, Plan>,
}
impl<'a, I: Copy + Eq, const N: usize> Governor<'a, I, N> {
    /// Validate the topology. All requests start released.
    pub fn new(top: Topology<'a, I>, clients: [Client; N]) -> Result<Self> {
        top.validate()?;
        if clients.iter().any(|c| c.width == 0) {
            return Err(Error::Invalid(Invalid::Client));
        }
        Ok(Self {
            top,
            clients,
            votes: [Bandwidth::OFF; N],
            clocks: Pair::new(top.mif, top.internal).map_err(|_| Invalid::Map)?,
        })
    }
    /// Most recent completed transaction.
    pub const fn plan(&self) -> Plan {
        self.clocks.current()
    }
    /// Hardware may have accepted part of this transaction.
    pub const fn pending(&self) -> Option<Plan> {
        self.clocks.pending()
    }
    /// Last committed bandwidth per client.
    pub fn bandwidth(&self, slot: usize) -> Option<Bandwidth> {
        self.votes.get(slot).copied()
    }
    /// Preview a new client demand without changing the table.
    pub fn preview(&self, slot: usize, bw: Bandwidth) -> Result<Plan> {
        if slot >= N {
            return Err(Error::Invalid(Invalid::Client));
        }
        calculate(
            &self.top,
            self.clients
                .iter()
                .enumerate()
                .map(|(i, c)| (*c, if i == slot { bw } else { self.votes[i] })),
        )
    }
    /// Lend a client slot to an [`interconnect::Path`] consumer.
    /// Keep using the same clock votes for every request and recovery.
    pub fn port<'p, P: ?Sized>(
        &'p mut self,
        clocks: &'p mut P,
        slot: usize,
    ) -> Port<'p, 'a, I, N, P> {
        Port {
            governor: self,
            clocks,
            slot,
        }
    }
    /// Replace one demand. A failure leaves the old client table in place.
    pub async fn set<B: ?Sized, P: Provider<B, Id = I> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        b: &mut B,
        h: &H,
        slot: usize,
        bw: Bandwidth,
    ) -> Result<Plan> {
        if self.pending().is_some() {
            return Err(Error::Invalid(Invalid::State));
        }
        let plan = self.preview(slot, bw)?;
        self.clocks.apply(p, b, h, plan).await.map_err(clock)?;
        self.votes[slot] = bw;
        Ok(plan)
    }
    /// Reapply both committed demands on recovery or resume.
    pub async fn restore<B: ?Sized, P: Provider<B, Id = I> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.clocks.restore(p, b, h).await.map_err(clock)
    }
    /// Release both resources and clear all reservations.
    pub async fn stop<B: ?Sized, P: Provider<B, Id = I> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.pending().is_some() {
            return Err(Error::Invalid(Invalid::State));
        }
        self.clocks.apply(p, b, h, Plan::OFF).await.map_err(clock)?;
        self.votes.fill(Bandwidth::OFF);
        Ok(())
    }
}

/// Bound directional client. A failed vote requires recovery through
/// the original clock provider and [`Governor::restore`].
pub struct Port<'p, 'a, I, const N: usize, P: ?Sized> {
    governor: &'p mut Governor<'a, I, N>,
    clocks: &'p mut P,
    slot: usize,
}

impl<B: ?Sized, I: Copy + Eq, const N: usize, P: Provider<B, Id = I> + ?Sized>
    interconnect::Path<B, Bandwidth> for Port<'_, '_, I, N, P>
{
    type Error = Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        bw: Bandwidth,
    ) -> Result<()> {
        self.governor
            .set(self.clocks, b, h, self.slot, bw)
            .await
            .map(|_| ())
    }
}
