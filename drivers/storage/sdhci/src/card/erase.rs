//! SD and eMMC erase, trim and discard. Linux `mmc_erase`,
//! `mmc_do_erase`, `mmc_blk_issue_erase_rq` and
//! `mmc_blk_issue_secdiscard_rq`.
//!
//! All ranges use 512-byte sectors. Ordinary erase may shrink a
//! request to complete groups. No operation expands a range.
//! Drain CQHCI and serialize the card through all CMD38 phases.
//! Discard gives the card permission to forget data, with no promised
//! readback. Secure operations request the corresponding eMMC feature
//! and cannot attest to physical erasure.

use super::{Card, mmc, ops};
use crate::{
    ctrl::Controller,
    error::{Fault, Invalid, Result, Unsupported},
    platform::Platform,
    wire::{
        Cid,
        cmd::{Command, RespType, opcode},
        csd::ccc,
        ext_csd::sec_feature,
    },
};
use core::time::Duration;
use hw::{DmaBuffer, Hal, Mmio};

/// Choice of CMD38 protocol. No implicit downgrade of the requested
/// operation is permitted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Method {
    /// Ordinary erase of complete interior erase groups.
    Erase,
    /// eMMC trim of the exact range.
    Trim,
    /// SD discard or eMMC discard of the exact range.
    Discard,
    /// eMMC secure erase. Both ends must be group-aligned.
    SecureErase,
    /// eMMC secure trim. Mark then execute for each range.
    SecureTrim,
}

/// `drivers/mmc/core/quirks.h` applies these restrictions by card ID.
/// The device identity is read at runtime.
#[derive(Debug, Clone, Copy)]
struct Fixups {
    inand: bool,
    trim: bool,
    secure: bool,
}

fn fixups(id: &Cid) -> Fixups {
    let name = id.name();
    Fixups {
        inand: id.manfid == 0x02
            && id.oemid == 0x100
            && matches!(name, "SEM02G" | "SEM04G" | "SEM08G" | "SEM16G" | "SEM32G"),
        trim: !matches!(
            (id.manfid, id.oemid, name),
            (0x70, _, "V10008" | "V10016") | (0x70, 0x100, "M62704") | (0x13, 0x14e, "Q2J54A")
        ),
        secure: !(id.manfid == 0x15
            && matches!(
                name,
                "M8G2FA"
                    | "MAG4FA"
                    | "MBG8FA"
                    | "MCGAFA"
                    | "VAL00M"
                    | "VYL00M"
                    | "KYL00M"
                    | "VZL00M"
            )),
    }
}

impl Method {
    /// Check command class, erase geometry, advertised features and
    /// known card errata. Also check write protection before use.
    #[must_use]
    pub fn supported(self, card: &Card) -> bool {
        if card.erase_size == 0 || card.csd.cmdclass & ccc::ERASE == 0 {
            return false;
        }
        if self == Self::Erase {
            return true;
        }
        if card.is_sd() {
            return self == Self::Discard
                && card.scr.is_some_and(|s| s.sda_specx != 0)
                && card.ssr.is_some_and(|s| s.discard_support);
        }
        let Some(e) = &card.ext_csd else {
            return false;
        };
        let quirks = fixups(&card.cid);
        let trim = e.sec_feature_support & sec_feature::GB_CL_EN != 0 && quirks.trim;
        let secure = e.sec_feature_support & sec_feature::ER_EN != 0 && quirks.secure;
        match self {
            Self::Discard => e.rev >= 6 && !quirks.inand,
            Self::Trim => trim,
            Self::SecureTrim => trim && secure,
            Self::SecureErase => secure,
            Self::Erase => true,
        }
    }

    /// The non-secure block-discard path used by `card.erase_arg`.
    #[must_use]
    pub fn preferred(card: &Card) -> Option<Self> {
        [Self::Discard, Self::Trim, Self::Erase]
            .into_iter()
            .find(|m| m.supported(card))
    }

    /// First and optional second CMD38 arguments for the card type.
    #[must_use]
    pub const fn arguments(self, sd: bool) -> (u32, Option<u32>) {
        match self {
            Self::Erase => (0, None),
            Self::Trim => (1, None),
            Self::Discard => (if sd { 1 } else { 3 }, None),
            Self::SecureErase => (0x8000_0000, None),
            Self::SecureTrim => (0x8000_0001, Some(0x8000_8000)),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Cost {
    per_unit: u32,
    offset: u32,
    floor: u32,
}

impl Cost {
    fn timeout(self, units: u32) -> u32 {
        // A u32 × u32 product plus a u32 offset fits in u64.
        let wide = u64::from(units) * u64::from(self.per_unit) + u64::from(self.offset);
        wide.clamp(u64::from(self.floor), u64::from(u32::MAX)) as u32
    }
    fn capacity(self, limit: u32) -> u32 {
        let limit = if limit == 0 { u32::MAX } else { limit };
        if limit < self.floor {
            return 1;
        }
        match limit.saturating_sub(self.offset).checked_div(self.per_unit) {
            Some(n) => n.max(1),
            None => u32::MAX,
        }
    }
}

// mmc_mmc_erase_timeout uses the write multiplier and twice the
// access-time clock count on cards without high-capacity groups.
fn legacy_ms(card: &Card, clock: u32) -> Result<u32> {
    if clock < 1000 || card.csd.r2w_factor > 7 {
        return Err(Invalid::Clock(clock).into());
    }
    let factor = 10u64 << card.csd.r2w_factor;
    let clocks = u64::from(card.csd.taac_clks) * factor * 2;
    let ns = u64::from(card.csd.taac_ns);
    let access = if ns < 1_000_000 {
        ns * factor / 1000
    } else {
        ns / 1000 * factor
    };
    let usec = access + clocks * 1000 / u64::from(clock / 1000);
    Ok((usec / 1000).clamp(1, u64::from(u32::MAX)) as u32)
}

fn cost(card: &Card, method: Method, clock: u32) -> Result<Cost> {
    if card.is_sd() {
        if method == Method::Discard {
            return Ok(Cost {
                per_unit: 0,
                offset: 0,
                floor: 250,
            });
        }
        let timing = card.ssr.filter(|s| s.erase_timeout != 0);
        return Ok(Cost {
            per_unit: timing.map_or(250, |s| s.erase_timeout),
            offset: timing.map_or(0, |s| s.erase_offset),
            floor: 1000,
        });
    }
    let mut per_unit = 0;
    let mut multiplier = 1;
    if let Some(e) = &card.ext_csd {
        let hc = e.erase_group_def & 1 != 0;
        if method == Method::Discard || (method == Method::Trim && (e.rev >= 6 || hc)) {
            per_unit = e.trim_timeout_ms;
        } else if hc {
            per_unit = e.hc_erase_timeout_ms;
        }
        multiplier = match method {
            Method::SecureTrim => u32::from(e.sec_trim_mult),
            Method::SecureErase => u32::from(e.sec_erase_mult),
            _ => 1,
        };
    }
    if per_unit == 0 {
        per_unit = legacy_ms(card, clock)?;
    }
    Ok(Cost {
        per_unit: per_unit.saturating_mul(multiplier.max(1)),
        offset: 0,
        floor: 1,
    })
}

/// One group-aligned or exact interval sent to the card.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Chunk {
    /// First affected sector.
    pub first: u32,
    /// Last affected sector, inclusive.
    pub last: u32,
    /// Timeout per CMD38, including both endpoints.
    pub timeout_ms: u32,
}

/// Preflight result. Use [`Self::chunks`] to inspect command count,
/// boundaries and timeouts before issuing a request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    start: u64,
    end: u64,
    unit: u32,
    limit: u32,
    cost: Cost,
}

/// Align only complete groups inside the caller's interval. Use
/// checked arithmetic at the API boundary before calling this helper.
fn interior(start: u64, end: u64, group: u32) -> (u64, u64) {
    let n = u64::from(group);
    let first = start.div_ceil(n) * n;
    let last = end / n * n;
    if last > first {
        (first, last)
    } else {
        (end, end)
    }
}

impl Plan {
    /// Validate [`Method::supported`], write protection, both wire
    /// addresses and range alignment. `clock` is in Hz. A zero host
    /// busy limit means unspecified. A split always finishes a timing
    /// unit first, including when a request starts midway through one.
    pub fn new(
        card: &Card,
        method: Method,
        start: u64,
        sectors: u32,
        clock: u32,
        max_busy_ms: u32,
    ) -> Result<Self> {
        if !method.supported(card) {
            return Err(Unsupported::NoErase.into());
        }
        if card.readonly {
            return Err(Unsupported::ReadOnly.into());
        }
        if sectors == 0 {
            return Err(Invalid::EraseRange.into());
        }
        let end = start
            .checked_add(u64::from(sectors))
            .ok_or(Invalid::EraseRange)?;
        super::io::validate_interval(card, start, end)?;
        let group = card.erase_size;
        let (start, end) = match method {
            Method::Erase => interior(start, end, group),
            Method::SecureErase
                if !start.is_multiple_of(u64::from(group)) || !sectors.is_multiple_of(group) =>
            {
                return Err(Invalid::EraseRange.into());
            }
            _ => (start, end),
        };
        let unit = if card.erase_shift != 0 {
            1u32.checked_shl(card.erase_shift)
                .ok_or(Invalid::EraseRange)?
        } else if card.is_sd() {
            1
        } else {
            group
        };
        let cost = cost(card, method, clock)?;
        let mut limit = cost.capacity(max_busy_ms);
        // Preserve complete erase groups even when the SD timeout
        // unit is smaller than the CSD group size.
        if matches!(method, Method::Erase | Method::SecureErase) && !unit.is_multiple_of(group) {
            if !group.is_multiple_of(unit) {
                return Err(Invalid::EraseRange.into());
            }
            let step = group / unit;
            limit = (limit / step).max(1) * step;
        }
        Ok(Self {
            start,
            end,
            unit,
            limit,
            cost,
        })
    }

    /// First affected sector. An empty plan starts at the requested end.
    #[must_use]
    pub const fn first(self) -> u64 {
        self.start
    }

    /// Total number of sectors the card will be asked to release.
    #[must_use]
    pub const fn sectors(self) -> u32 {
        (self.end - self.start) as u32
    }

    /// Each yielded chunk requires one or two full command sequences.
    pub fn chunks(mut self) -> impl Iterator<Item = Chunk> {
        core::iter::from_fn(move || {
            if self.start >= self.end {
                return None;
            }
            let unit = u64::from(self.unit);
            let first = self.start;
            let initial = first / unit;
            // Every accepted interval fits the 32-bit sector space.
            let end = ((initial + u64::from(self.limit)) * unit).min(self.end);
            let units = ((end - 1) / unit - initial + 1) as u32;
            self.start = end;
            Some(Chunk {
                first: first as u32,
                last: (end - 1) as u32,
                timeout_ms: self.cost.timeout(units),
            })
        })
    }
}

/// State that survives failed or cancelled erases. No confirmed chunk
/// is counted twice during a secure trim.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Progress {
    /// Number of sectors in fully acknowledged chunks.
    pub completed: u32,
    /// Chunk that may already have modified the card.
    pub current: Option<Chunk>,
    /// Current CMD38 argument, including the secure trim phase.
    pub argument: u32,
}

fn inand_argument(arg: u32) -> u8 {
    match arg {
        0x8000_8000 => 0x88,
        0x8000_0001 => 0x81,
        0x8000_0000 => 0x80,
        1 => 1,
        _ => 0,
    }
}

async fn command<M: Mmio, D: DmaBuffer, H: Hal>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    c: Command,
) -> Result<()> {
    // Never retry a possibly accepted CMD38 or silently drop R1
    // write-protect, parameter or sequence errors.
    let status = ops::cmd(ctrl, hal, c, 0).await?.card_status();
    if status.errors() != 0 {
        return Err(Fault::CardStatus(status).into());
    }
    Ok(())
}

async fn sequence<M: Mmio, D: DmaBuffer, H: Hal>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    card: &Card,
    chunk: Chunk,
    arg: u32,
) -> Result<()> {
    let (start, end) = if card.is_sd() {
        (opcode::SD_ERASE_WR_BLK_START, opcode::SD_ERASE_WR_BLK_END)
    } else {
        if fixups(&card.cid).inand {
            let timeout = card.ext_csd.as_ref().map_or(0, |e| e.generic_cmd6_time_ms);
            mmc::switch(ctrl, hal, card, 113, inand_argument(arg), timeout, None).await?;
        }
        (opcode::ERASE_GROUP_START, opcode::ERASE_GROUP_END)
    };
    command(
        ctrl,
        hal,
        Command::new(start, card.data_arg(chunk.first), RespType::R1),
    )
    .await?;
    command(
        ctrl,
        hal,
        Command::new(end, card.data_arg(chunk.last), RespType::R1),
    )
    .await?;
    let erase = ops::busy_command(ctrl.info(), opcode::ERASE, arg, chunk.timeout_ms);
    command(ctrl, hal, erase).await?;
    let limit = Duration::from_millis(u64::from(chunk.timeout_ms));
    ops::poll_for_busy(ctrl, hal, card.rca, limit).await?;
    Ok(())
}

/// Submit a checked operation to the active partition. Drain and
/// disable command queuing first. After a failed or interrupted
/// operation, quiesce the host and re-establish the card state before
/// issuing other requests. No command is replayed automatically.
pub async fn execute<M: Mmio, D: DmaBuffer, H: Hal>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    card: &Card,
    method: Method,
    start: u64,
    sectors: u32,
    progress: &mut Progress,
) -> Result<Plan> {
    *progress = Progress::default();
    let plan = prepare(ctrl, card, method, start, sectors)?;
    run(ctrl, hal, card, plan, method, progress).await
}

pub(crate) fn prepare<M: Mmio, D: DmaBuffer>(
    ctrl: &Controller<M, D, impl crate::platform::Host>,
    card: &Card,
    method: Method,
    start: u64,
    sectors: u32,
) -> Result<Plan> {
    if ctrl.is_dead() {
        return Err(crate::Error::Gone);
    }
    if ctrl.in_flight() {
        return Err(Invalid::Busy.into());
    }
    if ctrl.partition_pending() {
        return Err(Invalid::PartitionState.into());
    }
    let mut max_busy = ctrl.info().max_busy_timeout_ms;
    if max_busy == 0 {
        max_busy = u32::try_from(ctrl.timeouts().erase.as_millis())
            .unwrap_or(u32::MAX)
            .max(1);
    }
    let plan = Plan::new(card, method, start, sectors, ctrl.ios().clock, max_busy)?;
    if ctrl.platform().read_only() == Some(true)
        || (plan.sectors() != 0 && card.is_sd() && ctrl.read_only())
    {
        return Err(Unsupported::ReadOnly.into());
    }
    Ok(plan)
}

pub(crate) async fn run<M: Mmio, D: DmaBuffer, H: Hal>(
    ctrl: &mut Controller<M, D, impl Platform<H>>,
    hal: &H,
    card: &Card,
    plan: Plan,
    method: Method,
    progress: &mut Progress,
) -> Result<Plan> {
    let (first, second) = method.arguments(card.is_sd());
    for chunk in plan.chunks() {
        progress.current = Some(chunk);
        progress.argument = first;
        sequence(ctrl, hal, card, chunk, first).await?;
        if let Some(arg) = second {
            progress.argument = arg;
            sequence(ctrl, hal, card, chunk, arg).await?;
        }
        progress.completed += chunk.last - chunk.first + 1;
        progress.current = None;
    }
    Ok(plan)
}

#[cfg(kani)]
mod proofs {
    use super::*;

    #[kani::proof]
    fn erase_group_interior() {
        // Full 32-bit wire interval and all power-of-two groups up
        // to the largest EXT_CSD high-capacity erase group.
        let start = u64::from(kani::any::<u32>());
        let sectors = u64::from(kani::any::<u32>());
        kani::assume(start + sectors <= 1u64 << 32);
        let power: u8 = kani::any();
        kani::assume(power <= 18);
        let size = 1u32 << power;
        let (first, end) = interior(start, start + sectors, size);
        assert!(first >= start && end <= start + sectors && first <= end);
        if first < end {
            let mask = u64::from(size) - 1;
            assert_eq!(first & mask, 0);
            assert_eq!(end & mask, 0);
            assert!(first - start < u64::from(size));
            assert!(start + sectors - end < u64::from(size));
        }
    }

    #[kani::proof]
    fn erase_timeout_saturates() {
        let per_unit: u32 = kani::any();
        let units: u32 = kani::any();
        let offset: u32 = kani::any();
        let floor: u32 = kani::any();
        let value = Cost {
            per_unit,
            offset,
            floor,
        }
        .timeout(units);
        let wide = u64::from(units) * u64::from(per_unit) + u64::from(offset);
        assert!(value >= floor);
        assert_eq!(
            value == u32::MAX,
            wide >= u64::from(u32::MAX) || floor == u32::MAX
        );
        if value > floor && value < u32::MAX {
            assert_eq!(u64::from(value), wide);
        } else if value == floor && floor < u32::MAX {
            assert!(wide <= u64::from(floor));
        }
    }

    #[kani::proof]
    fn erase_wire_range() {
        let mut card = Card::blank(super::super::CardKind::Mmc, 0);
        card.blockaddr = kani::any();
        card.sectors = kani::any();
        let start: u64 = kani::any();
        let end: u64 = kani::any();
        let accepted = super::super::io::validate_interval(&card, start, end).is_ok();
        let limit = if card.blockaddr {
            1u64 << 32
        } else {
            1u64 << 23
        };
        assert_eq!(accepted, start < end && end <= limit && end <= card.sectors);
    }
}
