//! ACPM frequency constraint (FVP) plugin. This uses a dedicated RPC
//! channel, separate from the domain rate service. Linux gs-devfreq.c.
use crate::{
    Error, Invalid, Result,
    ctrl::{INIT, issue},
};
use hw::{Diag, Sleep};
use ipc::Rpc;
/// One firmware constraint row.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Row {
    /// Source operating point.
    pub khz: u32,
    /// Dependent operating point, zero when unconstrained.
    pub constraint_khz: u32,
}

/// Submit complete rows in firmware order. Hardware table indices are
/// contiguous even if the caller has filtered unsupported OPPs out.
/// A failed upload must be repeated starting at row zero.
pub async fn upload<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    rows: &[Row],
    initial_khz: u32,
) -> Result<()> {
    if rows.is_empty()
        || rows.len() > usize::from(u16::MAX)
        || rows
            .iter()
            .any(|r| r.khz == 0 || matches!(r.constraint_khz, 1..=3))
        || !rows.iter().any(|r| r.khz == initial_khz)
    {
        return Err(Error::Invalid(Invalid::Table));
    }
    for (n, r) in rows.iter().enumerate() {
        issue(b, h, [n as u32, r.khz, INIT, r.constraint_khz]).await?;
    }
    issue(b, h, [rows.len() as u32, initial_khz, INIT, 1])
        .await
        .map(|_| ())
}
/// Release constraints on AP suspend and restore them on resume.
pub async fn active<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    domain: u8,
    on: bool,
) -> Result<()> {
    issue(b, h, [u32::from(domain), u32::from(on), INIT, 2])
        .await
        .map(|_| ())
}

/// Minimum supporting clock for each source frequency. Both indices
/// refer to the caller's domain array. Rows descend by source rate.
/// A cap on the supporting clock also restricts the source clock.
#[derive(Clone, Copy, Debug)]
pub struct Link<'a> {
    /// Clock that consumes bandwidth.
    pub source: usize,
    /// Clock providing the bandwidth.
    pub supply: usize,
    /// Source rate to dependent minimum in kHz.
    pub rows: &'a [Row],
}
impl Link<'_> {
    fn validate(self, n: usize) -> Result<()> {
        if self.source >= n
            || self.supply >= n
            || self.source == self.supply
            || self.rows.is_empty()
            || self
                .rows
                .iter()
                .any(|r| r.khz == 0 || r.constraint_khz == 0)
            || self
                .rows
                .windows(2)
                .any(|w| w[0].khz <= w[1].khz || w[0].constraint_khz < w[1].constraint_khz)
        {
            return Err(Invalid::Table.into());
        }
        Ok(())
    }
    // linux: update_constraint_min, update_gov_min. Saturate at either end.
    pub(crate) fn required(self, khz: u32) -> u32 {
        self.rows
            .iter()
            .rev()
            .find(|r| r.khz >= khz)
            .unwrap_or(&self.rows[0])
            .constraint_khz
    }
}
/// Lower consumers before suppliers. Raise them in the reverse order.
/// The order is derived once before the first ACPM request.
#[derive(Clone, Copy, Debug)]
pub struct Graph<'a, const N: usize> {
    links: &'a [Link<'a>],
    order: [usize; N],
}
impl<'a, const N: usize> Graph<'a, N> {
    /// Reject cycles and invalid tables before touching firmware.
    pub fn new(links: &'a [Link<'a>]) -> Result<Self> {
        if N == 0 || N > 256 {
            return Err(Invalid::Table.into());
        }
        let mut incoming = [0usize; N];
        for &edge in links {
            edge.validate(N)?;
            incoming[edge.supply] += 1;
        }
        let mut order = [0; N];
        for slot in &mut order {
            let i = incoming
                .iter()
                .position(|&n| n == 0)
                .ok_or(Invalid::Table)?;
            incoming[i] = usize::MAX;
            *slot = i;
            for link in links.iter().filter(|link| link.source == i) {
                incoming[link.supply] -= 1;
            }
        }
        Ok(Self { links, order })
    }
    /// Consumer-first order, including unrelated clocks.
    pub const fn order(&self) -> &[usize; N] {
        &self.order
    }
    /// Resolve upstream caps, then combine downstream floors. A cap
    /// that cannot support even the slowest consumer is rejected.
    pub fn resolve(
        &self,
        tables: &[crate::opp::Table<'_>; N],
        mut demand: [Setting; N],
    ) -> Result<[Setting; N]> {
        for &i in self.order.iter().rev() {
            let table = &tables[i];
            let mut cap = demand[i].maximum;
            if cap < table.lowest().khz {
                return Err(Invalid::Frequency.into());
            }
            for &link in self.links.iter().filter(|l| l.source == i) {
                let available = demand[link.supply].maximum;
                let best = table
                    .points()
                    .find(|p| link.required(p.khz) <= available)
                    .ok_or(Invalid::Frequency)?;
                cap = cap.min(best.khz);
            }
            demand[i].maximum = table.down(cap).khz;
        }
        for &i in &self.order {
            let target = tables[i].up(demand[i].rate).khz.min(demand[i].maximum);
            demand[i].rate = target;
            for &link in self.links.iter().filter(|l| l.source == i) {
                let to = &mut demand[link.supply];
                to.rate = to.rate.max(link.required(target));
            }
        }
        Ok(demand)
    }
}

/// Rate target and policy cap in kHz.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Setting {
    /// Minimum requested rate before clamping, actual request afterward.
    pub rate: u32,
    /// Highest permitted rate.
    pub maximum: u32,
}
impl Setting {
    /// No minimum or cap.
    pub const OPEN: Self = Self {
        rate: 0,
        maximum: u32::MAX,
    };
}
