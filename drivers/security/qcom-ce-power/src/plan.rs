//! Clock gates, operating rates and interconnect vote ordering.
//!
//! linux: drivers/crypto/msm/qce50.c qce_enable_clk, qce_disable_clk,
//! qcedev.c qcedev_control_clocks, drivers/misc/qseecom.c
//! __qseecom_enable_clk, __qseecom_disable_clk and __qseecom_set_msm_bus_request.
use crate::{Error, Invalid, Result};
use clock::Demand;
use core::time::Duration;
use interconnect::Bandwidth;

/// Linux host-engine request in decimal kB/s.
/// linux: drivers/crypto/msm/qce.h CRYPTO_AVG_BW and CRYPTO_PEAK_BW
pub const HOST: Bandwidth = Bandwidth::kbps(393_600, 393_600);
/// Host request of SM8850. linux: CRYPTO_AVG_BW and CRYPTO_PEAK_BW of
/// securemsm-kernel, crypto-qti/qce.h.
pub const SM8850: Bandwidth = Bandwidth::kbps(384, 384);
/// Idle release delay for scaled secure commands and image loads.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Time to hold the resources after the last command.
    pub idle: Duration,
}
impl Timeouts {
    /// QSEECOM_SEND_CMD_CRYPTO_TIMEOUT and QSEECOM_LOAD_APP_CRYPTO_TIMEOUT.
    pub const LINUX: Self = Self {
        idle: hw::time::ms(2000),
    };
}
/// Bound clock identifier and minimum requirement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Clock<I> {
    /// Provider identifier. Several logical gates may name this same ID.
    pub id: I,
    /// Gate or minimum frequency.
    pub demand: Demand,
}
impl<I> Clock<I> {
    /// Enable with a minimum frequency in hertz.
    pub const fn rate(id: I, hz: u64) -> Self {
        Self {
            id,
            demand: Demand::Rate(hz),
        }
    }
    /// Enable without a minimum frequency.
    pub const fn gate(id: I) -> Self {
        Self {
            id,
            demand: Demand::Gate,
        }
    }
}
/// Logical clock lines. Only the lines present on this instance are supplied.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Clocks<I> {
    /// Host source. For secure use set the operating rate on the core
    /// or configure its parent externally.
    pub source: Option<Clock<I>>,
    /// Core branch.
    pub core: Option<Clock<I>>,
    /// Interface branch.
    pub interface: Option<Clock<I>>,
    /// Bus branch.
    pub bus: Option<Clock<I>>,
}
impl<I> Clocks<I> {
    /// Interconnect control with external clock ownership.
    pub const NONE: Self = Self {
        source: None,
        core: None,
        interface: None,
        bus: None,
    };
    /// Host block with only its source clock exposed.
    pub const fn source(clock: Clock<I>) -> Self {
        Self {
            source: Some(clock),
            core: None,
            interface: None,
            bus: None,
        }
    }
    /// Core, interface and bus clocks. A host may add a separate source.
    pub const fn branches(core: Clock<I>, interface: I, bus: I) -> Self {
        Self {
            source: None,
            core: Some(core),
            interface: Some(Clock::gate(interface)),
            bus: Some(Clock::gate(bus)),
        }
    }
}
/// Protocol-specific ordering.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Order {
    /// Host gates then interconnect. Release in reverse order.
    Host,
    /// Host interconnect before gates. Release in reverse order.
    BusFirst,
    /// Secure core, interface, bus, then optional fabric. Release
    /// interface and core before the bus. Drop the fabric last.
    Secure,
}
/// Validated before the first request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config<I> {
    /// Platform clock connections.
    pub clocks: Clocks<I>,
    /// Interconnect vote. Omit when the host manages the path separately.
    pub bandwidth: Option<Bandwidth>,
    /// Provider ordering.
    pub order: Order,
    /// Optional deferred release when no clients remain.
    pub delay: Duration,
}
impl<I> Config<I> {
    /// `qcom,qcedev` of SM8850. Firmware owns the clocks
    /// (`qcom,no-clock-support`), so only the data path is voted.
    pub const SM8850: Self = Self {
        clocks: Clocks::NONE,
        bandwidth: Some(SM8850),
        order: Order::Host,
        delay: Duration::ZERO,
    };
    /// Linux host defaults. Select [`Order::BusFirst`] for hosts requiring
    /// fabric access before clock programming.
    pub const fn host(clocks: Clocks<I>) -> Self {
        Self {
            clocks,
            bandwidth: Some(HOST),
            order: Order::Host,
            delay: Duration::ZERO,
        }
    }
    /// Secure engine with immediate release and external path ownership.
    pub const fn secure(clocks: Clocks<I>) -> Self {
        Self {
            clocks,
            bandwidth: None,
            order: Order::Secure,
            delay: Duration::ZERO,
        }
    }
    /// Secure engine with bus scaling and deferred release.
    pub const fn scaled(clocks: Clocks<I>, bandwidth: Bandwidth, timeouts: Timeouts) -> Self {
        Self {
            clocks,
            bandwidth: Some(bandwidth),
            order: Order::Secure,
            delay: timeouts.idle,
        }
    }
}
/// Logical line used to identify provider failures.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Line {
    /// Core source.
    Source,
    /// Core gate.
    Core,
    /// Interface gate.
    Interface,
    /// Bus gate.
    Bus,
    /// Interconnect path.
    Path,
}
use Line::{Bus, Core, Interface, Path, Source};
impl Line {
    pub(crate) const fn bit(self) -> u8 {
        1 << self as u8
    }
}
impl Order {
    pub(crate) const fn sequence(self, on: bool) -> [Line; 5] {
        match (self, on) {
            (Self::Host | Self::Secure, true) => [Source, Core, Interface, Bus, Path],
            (Self::BusFirst, true) => [Path, Source, Core, Interface, Bus],
            (Self::Host, false) => [Path, Bus, Interface, Core, Source],
            (Self::BusFirst, false) => [Bus, Interface, Core, Source, Path],
            (Self::Secure, false) => [Interface, Core, Bus, Source, Path],
        }
    }
}
/// The next idempotent request on one provider.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vote<I> {
    /// One physical clock, including all aliases.
    Clock(Clock<I>),
    /// The bound data path.
    Path(Bandwidth),
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct Step<I> {
    pub line: Line,
    pub aliases: u8,
    pub vote: Vote<I>,
}
impl<I: Copy + Eq> Config<I> {
    fn clock(&self, line: Line) -> Option<Clock<I>> {
        match line {
            Source => self.clocks.source,
            Core => self.clocks.core,
            Interface => self.clocks.interface,
            Bus => self.clocks.bus,
            Path => None,
        }
    }

    pub(crate) fn mask(&self) -> Result<u8> {
        let mut mask = 0;
        if self.order == Order::Secure && self.clocks.source.is_some() {
            return Err(Error::Invalid(Invalid::Source));
        }
        for line in [Source, Core, Interface, Bus] {
            if let Some(c) = self.clock(line) {
                if !c.demand.valid() || c.demand == Demand::Off {
                    return Err(Error::Invalid(Invalid::Demand));
                }
                mask |= line.bit();
            }
        }
        if let Some(bw) = self.bandwidth {
            if bw == Bandwidth::ZERO {
                return Err(Error::Invalid(Invalid::Bandwidth));
            }
            mask |= Path.bit();
        }
        if mask == 0 {
            return Err(Error::Invalid(Invalid::Empty));
        }
        Ok(mask)
    }
    pub(crate) fn step(&self, line: Line, on: bool) -> Option<Step<I>> {
        let mut aliases = line.bit();
        let vote = if line == Path {
            let bw = self.bandwidth?;
            Vote::Path(if on { bw } else { Bandwidth::ZERO })
        } else {
            let mut c = self.clock(line)?;
            for other in [Source, Core, Interface, Bus] {
                if let Some(peer) = self.clock(other)
                    && c.id == peer.id
                {
                    aliases |= other.bit();
                    c.demand = c.demand.merge(peer.demand);
                }
            }
            if !on {
                c.demand = Demand::Off;
            }
            Vote::Clock(c)
        };
        Some(Step {
            line,
            aliases,
            vote,
        })
    }
    pub(crate) fn next(&self, remaining: u8, on: bool) -> Option<Step<I>> {
        let order = self.order.sequence(on);
        for (i, &line) in order.iter().enumerate() {
            if remaining & line.bit() == 0 {
                continue;
            }
            let s = self.step(line, on)?;
            // Act on the first enabling edge and the last disabling
            // edge across all logical users of a physical clock.
            if on
                || !order[i + 1..]
                    .iter()
                    .any(|later| s.aliases & later.bit() != 0)
            {
                return Some(s);
            }
        }
        None
    }
}
