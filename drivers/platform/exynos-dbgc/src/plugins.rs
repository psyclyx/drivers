//! Early hard-lockup notifications and scan configuration.
//! linux: exynos-ehld-ipc.c, exynos-adv-tracer-s2d.c. CPU masks,
//! timing and block allocation come from the integration.
use crate::{Channel, Controller, Fault, Invalid, Message, Mode, Notice, Plugin, Result};
use hw::{Hal, Mmio};
/// Early hard-lockup detector.
pub const ELD: Plugin = Plugin {
    name: *b"ELD\0",
    words: 4,
};
/// Scan configuration service.
pub const S2D: Plugin = Plugin {
    name: *b"S2D\0",
    words: 3,
};

/// Monitor policy and CPU changes. Intervals are in the native firmware
/// units. Refer to the firmware build for available PMU counters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Detector {
    /// Program interval, warning count and the initially online CPU set.
    Initialize {
        /// Sampling interval.
        interval: u32,
        /// Samples before warning.
        warnings: u32,
        /// Initially online CPUs.
        online: u32,
    },
    /// Start or stop monitoring.
    Enable(bool),
    /// Read the enable flag.
    Enabled,
    /// Change the sampling interval.
    Interval(u32),
    /// Samples before raising a warning.
    Warnings(u32),
    /// Samples before declaring lockup.
    Limit(u32),
    /// Notify a CPU power state transition.
    Online {
        /// CPU index in the monitored set.
        cpu: u8,
        /// New state.
        on: bool,
    },
    /// Associate a live PMU counter with a CPU.
    Counter {
        /// CPU index.
        cpu: u8,
        /// Disable the association with None.
        counter: Option<u8>,
    },
}
impl Detector {
    /// Select Linux's completion path for this opcode.
    pub const fn frame(self) -> Result<(Mode, [u32; 4])> {
        use Mode::{Interrupt, Polling};
        Ok(match self {
            Self::Enable(on) => (Polling, [0, on as u32, 0, 0]),
            Self::Enabled => (Polling, [1, 0, 0, 0]),
            Self::Interval(v) if v > 0 => (Interrupt, [2, v, 0, 0]),
            Self::Warnings(v) => (Interrupt, [3, v, 0, 0]),
            Self::Limit(v) => (Interrupt, [4, v, 0, 0]),
            Self::Initialize {
                interval,
                warnings,
                online,
            } if interval > 0 => (Polling, [5, interval, warnings, online]),
            Self::Online { cpu, on } if cpu < 32 => {
                (Polling, [if on { 6 } else { 7 }, cpu as u32, 0, 0])
            }
            Self::Counter { cpu, counter } if cpu < 32 => (
                Polling,
                [
                    11,
                    cpu as u32,
                    counter.is_some() as u32,
                    match counter {
                        Some(n) => n as u32,
                        None => 0,
                    },
                ],
            ),
            _ => return Err(crate::Error::Invalid(Invalid::Message)),
        })
    }
}
/// Early hard-lockup event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cause {
    /// No progress through the warning threshold.
    Warning,
    /// Software lockup.
    Software,
    /// Hardware lockup.
    Hardware,
}

/// CPU progress interrupt forwarded by ELD.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Lockup {
    /// Escalation level or cause.
    pub cause: Cause,
    /// Affected CPU.
    pub cpu: u8,
    /// Observed counter value.
    pub counter: u32,
}
impl Lockup {
    /// Parse an event from an ELD channel.
    pub fn parse(event: Notice) -> Option<Self> {
        let Notice::Plugin(m) = event else {
            return None;
        };
        let [_, cpu, counter, _] = *m.words() else {
            return None;
        };
        if cpu >= 32 {
            return None;
        }
        let cause = match m.command() {
            8 => Cause::Warning,
            9 => Cause::Software,
            10 => Cause::Hardware,
            _ => return None,
        };
        Some(Self {
            cause,
            cpu: cpu as u8,
            counter,
        })
    }
}
/// Firmware-managed scan block configuration. No memory capture or
/// restart is performed by these messages.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scan {
    /// Include or omit all blocks.
    All(bool),
    /// Read the selected block bitmap.
    Blocks,
    /// Enable or disable the service.
    Enable(bool),
    /// Read the service enable.
    Enabled,
    /// Update one bit in the firmware mask.
    Block {
        /// Index within the two-word bitmap.
        index: u8,
        /// Request inclusion.
        enabled: bool,
    },
    /// Omit general registers.
    OmitRegisters(bool),
    /// Read the register omission setting.
    RegistersOmitted,
}
impl Scan {
    /// Encode one configuration command.
    pub const fn frame(self) -> Result<[u32; 3]> {
        Ok(match self {
            Self::All(on) => [1, on as u32, 0],
            Self::Blocks => [2, 0, 0],
            Self::Enable(on) => [3, on as u32, 0],
            Self::Enabled => [4, 0, 0],
            Self::Block { index, enabled } if index < 64 => [5, enabled as u32, index as u32],
            Self::OmitRegisters(on) => [6, on as u32, 0],
            Self::RegistersOmitted => [7, 0, 0],
            Self::Block { .. } => return Err(crate::Error::Invalid(Invalid::Message)),
        })
    }
}
/// Typed value returned by a scan service query.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Setting {
    /// Acknowledgment.
    Applied,
    /// Service enable or register selection.
    Flag(bool),
    /// Active blocks.
    Blocks(u64),
}
fn flag(m: &Message) -> Result<bool> {
    match m.words()[1] {
        0 => Ok(false),
        1 => Ok(true),
        n => Err(Fault::Reply(n).into()),
    }
}
impl<M: Mmio> Controller<M> {
    /// Apply an ELD operation. Only [Detector::Enabled] returns a flag.
    pub async fn detector(
        &mut self,
        h: &(impl Hal + ?Sized),
        ch: Channel,
        op: Detector,
    ) -> Result<Option<bool>> {
        if ch.plugin() != ELD {
            return Err(Invalid::Plugin.into());
        }
        let (mode, frame) = op.frame()?;
        let msg = self.request(h, ch, mode, &frame).await?;
        if op == Detector::Enabled {
            Ok(Some(flag(&msg)?))
        } else {
            Ok(None)
        }
    }
    /// Configure or read S2D state. Firmware may refuse individual blocks.
    pub async fn scan(
        &mut self,
        h: &(impl Hal + ?Sized),
        ch: Channel,
        op: Scan,
    ) -> Result<Setting> {
        if ch.plugin() != S2D {
            return Err(Invalid::Plugin.into());
        }
        let msg = self.request(h, ch, Mode::Interrupt, &op.frame()?).await?;
        Ok(match op {
            Scan::Blocks => {
                Setting::Blocks(u64::from(msg.words()[1]) | (u64::from(msg.words()[2]) << 32))
            }
            Scan::Enabled | Scan::RegistersOmitted => Setting::Flag(flag(&msg)?),
            _ => Setting::Applied,
        })
    }
}
