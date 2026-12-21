//! Typed event records for the ARM64 firmware layout in debug-snapshot-log.h.
//! Address-width fields are opaque values provided by the host.
use super::{Kind, MAX_RECORD};
use crate::{Invalid, Result};
/// Event payload without the common local-clock timestamp.
/// Text is truncated to leave a NUL in the fixed-length firmware field.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event<'a> {
    /// Task switch.
    Task {
        /// Task cookie.
        task: u64,
        /// Task name.
        name: &'a str,
        /// Scheduler execution start.
        exec: u64,
        /// Process ID.
        pid: i32,
    },
    /// Workqueue callback.
    Work {
        /// Callback cookie.
        function: u64,
        /// Stage.
        flag: i32,
    },
    /// Idle state change.
    Idle {
        /// State name cookie.
        modes: u64,
        /// State index.
        state: u32,
        /// Online CPU count.
        online: u32,
        /// Residency delta.
        delta: i32,
        /// Stage.
        flag: i32,
    },
    /// Suspend action.
    Suspend {
        /// Action cookie.
        action: u64,
        /// Device name cookie.
        device: u64,
        /// Stage.
        flag: i32,
        /// Event number.
        event: i32,
        /// Elapsed time in nanoseconds, at most 48 bits.
        delta: u64,
    },
    /// Interrupt.
    Irq {
        /// Interrupt number.
        number: i32,
        /// Handler cookie.
        function: u64,
        /// IRQ descriptor cookie.
        descriptor: u64,
        /// Stage.
        flag: i32,
    },
    /// High-resolution timer.
    Timer {
        /// Current clock reading.
        now: i64,
        /// Timer cookie.
        timer: u64,
        /// Callback cookie.
        function: u64,
        /// Stage.
        flag: i32,
    },
    /// Clock change.
    Clock {
        /// Clock cookie.
        clock: u64,
        /// Function name cookie.
        function: u64,
        /// Operation.
        mode: i32,
        /// New value.
        argument: u64,
    },
    /// Power domain change.
    Pmu {
        /// Power domain.
        id: u32,
        /// Function name cookie.
        function: u64,
        /// Operation.
        mode: i32,
    },
    /// Frequency request.
    Frequency {
        /// Frequency domain index.
        domain: u8,
        /// Name cookie.
        name: u64,
        /// Original rate.
        old: u64,
        /// Target rate.
        target: u64,
        /// Stage.
        flag: i32,
    },
    /// DVFS manager decision.
    Dm {
        /// Manager number.
        number: i32,
        /// Lower bound.
        min: u64,
        /// Upper bound.
        max: u64,
        /// Queue time.
        wait: i32,
        /// Processing time.
        duration: i32,
    },
    /// Voltage change.
    Regulator {
        /// ACPM timestamp.
        acpm: u64,
        /// Regulator name.
        name: &'a str,
        /// Register address.
        register: u32,
        /// Voltage.
        voltage: u32,
        /// Raw value.
        raw: u32,
        /// Stage.
        flag: i32,
    },
    /// Thermal response.
    Thermal {
        /// TMU data cookie.
        sensor: u64,
        /// Sensor reading.
        temperature: u32,
        /// Cooling device cookie.
        cooler: u64,
        /// Cooling state.
        level: u64,
    },
    /// ACPM event.
    Acpm {
        /// ACPM timestamp.
        acpm: u64,
        /// Event label.
        label: &'a str,
        /// Event payload.
        value: u32,
    },
    /// Kernel message.
    Print {
        /// Text.
        message: &'a str,
    },
}
fn text(dst: &mut [u8], src: &str) {
    let b = src.as_bytes();
    let n = b.len().min(dst.len() - 1);
    let n = b[..n].iter().position(|b| *b == 0).unwrap_or(n);
    dst[..n].copy_from_slice(&b[..n]);
}
impl Event<'_> {
    /// Record type, determining the array and the native stride.
    #[inline]
    pub const fn kind(self) -> Kind {
        match self {
            Self::Task { .. } => Kind::Task,
            Self::Work { .. } => Kind::Work,
            Self::Idle { .. } => Kind::Idle,
            Self::Suspend { .. } => Kind::Suspend,
            Self::Irq { .. } => Kind::Irq,
            Self::Timer { .. } => Kind::Timer,
            Self::Clock { .. } => Kind::Clock,
            Self::Pmu { .. } => Kind::Pmu,
            Self::Frequency { .. } => Kind::Frequency,
            Self::Dm { .. } => Kind::Dm,
            Self::Regulator { .. } => Kind::Regulator,
            Self::Thermal { .. } => Kind::Thermal,
            Self::Acpm { .. } => Kind::Acpm,
            Self::Print { .. } => Kind::Print,
        }
    }
    pub(super) const fn lane(self, cpu: u8) -> u8 {
        match self {
            Self::Task { .. }
            | Self::Work { .. }
            | Self::Idle { .. }
            | Self::Timer { .. }
            | Self::Irq { .. } => cpu,
            Self::Frequency { domain, .. } => domain,
            _ => 0,
        }
    }
    /// Encode one zero-padded entry and return its exact firmware slice.
    pub fn encode(self, cpu: u8, time: u64, dst: &mut [u8; MAX_RECORD]) -> Result<&[u8]> {
        let record = &mut dst[..self.kind().stride()];
        record.fill(0);
        record[..8].copy_from_slice(&time.to_le_bytes());
        match self {
            Self::Task {
                task,
                name,
                exec,
                pid,
            } => {
                record[8..16].copy_from_slice(&task.to_le_bytes());
                text(&mut record[16..32], name);
                record[32..40].copy_from_slice(&exec.to_le_bytes());
                record[40..44].copy_from_slice(&pid.to_le_bytes());
            }
            Self::Work { function, flag } => {
                record[8..16].copy_from_slice(&function.to_le_bytes());
                record[16..20].copy_from_slice(&flag.to_le_bytes());
            }
            Self::Idle {
                modes,
                state,
                online,
                delta,
                flag,
            } => {
                record[8..16].copy_from_slice(&modes.to_le_bytes());
                record[16..20].copy_from_slice(&state.to_le_bytes());
                record[20..24].copy_from_slice(&online.to_le_bytes());
                record[24..28].copy_from_slice(&delta.to_le_bytes());
                record[28..32].copy_from_slice(&flag.to_le_bytes());
            }
            Self::Suspend {
                action,
                device,
                flag,
                event,
                delta,
            } => {
                record[8..16].copy_from_slice(&action.to_le_bytes());
                record[16..24].copy_from_slice(&device.to_le_bytes());
                record[24..28].copy_from_slice(&flag.to_le_bytes());
                record[28..32].copy_from_slice(&event.to_le_bytes());
                record[32..34].copy_from_slice(&u16::from(cpu).to_le_bytes());
                if delta >> 48 != 0 {
                    return Err(Invalid::Record.into());
                }
                record[34..36].copy_from_slice(&((delta >> 32) as u16).to_le_bytes());
                record[36..40].copy_from_slice(&(delta as u32).to_le_bytes());
            }
            Self::Irq {
                number,
                function,
                descriptor,
                flag,
            } => {
                record[8..12].copy_from_slice(&number.to_le_bytes());
                record[16..24].copy_from_slice(&function.to_le_bytes());
                record[24..32].copy_from_slice(&descriptor.to_le_bytes());
                record[32..36].copy_from_slice(&flag.to_le_bytes());
            }
            Self::Timer {
                now,
                timer,
                function,
                flag,
            } => {
                record[8..16].copy_from_slice(&now.to_le_bytes());
                record[16..24].copy_from_slice(&timer.to_le_bytes());
                record[24..32].copy_from_slice(&function.to_le_bytes());
                record[32..36].copy_from_slice(&flag.to_le_bytes());
            }
            Self::Clock {
                clock,
                function,
                mode,
                argument,
            } => {
                record[8..16].copy_from_slice(&clock.to_le_bytes());
                record[16..24].copy_from_slice(&function.to_le_bytes());
                record[24..28].copy_from_slice(&mode.to_le_bytes());
                record[32..40].copy_from_slice(&argument.to_le_bytes());
            }
            Self::Pmu { id, function, mode } => {
                record[8..12].copy_from_slice(&id.to_le_bytes());
                record[16..24].copy_from_slice(&function.to_le_bytes());
                record[24..28].copy_from_slice(&mode.to_le_bytes());
            }
            Self::Frequency {
                name,
                old,
                target,
                flag,
                ..
            } => {
                record[8..12].copy_from_slice(&u32::from(cpu).to_le_bytes());

                record[16..24].copy_from_slice(&name.to_le_bytes());
                record[24..32].copy_from_slice(&old.to_le_bytes());
                record[32..40].copy_from_slice(&target.to_le_bytes());
                record[40..44].copy_from_slice(&flag.to_le_bytes());
            }
            Self::Dm {
                number,
                min,
                max,
                wait,
                duration,
            } => {
                record[8..12].copy_from_slice(&u32::from(cpu).to_le_bytes());
                record[12..16].copy_from_slice(&number.to_le_bytes());
                record[16..24].copy_from_slice(&min.to_le_bytes());
                record[24..32].copy_from_slice(&max.to_le_bytes());
                record[32..36].copy_from_slice(&wait.to_le_bytes());
                record[36..40].copy_from_slice(&duration.to_le_bytes());
            }
            Self::Regulator {
                acpm,
                name,
                register,
                voltage,
                raw,
                flag,
            } => {
                record[8..16].copy_from_slice(&acpm.to_le_bytes());
                record[16..20].copy_from_slice(&u32::from(cpu).to_le_bytes());
                text(&mut record[20..36], name);
                record[36..40].copy_from_slice(&register.to_le_bytes());
                record[40..44].copy_from_slice(&voltage.to_le_bytes());
                record[44..48].copy_from_slice(&raw.to_le_bytes());
                record[48..52].copy_from_slice(&flag.to_le_bytes());
            }
            Self::Thermal {
                sensor,
                temperature,
                cooler,
                level,
            } => {
                record[8..12].copy_from_slice(&u32::from(cpu).to_le_bytes());
                record[16..24].copy_from_slice(&sensor.to_le_bytes());
                record[24..28].copy_from_slice(&temperature.to_le_bytes());
                record[32..40].copy_from_slice(&cooler.to_le_bytes());
                record[40..48].copy_from_slice(&level.to_le_bytes());
            }
            Self::Acpm { acpm, label, value } => {
                record[8..16].copy_from_slice(&acpm.to_le_bytes());
                text(&mut record[16..25], label);
                record[28..32].copy_from_slice(&value.to_le_bytes());
            }
            Self::Print { message } => {
                record[8..12].copy_from_slice(&u32::from(cpu).to_le_bytes());
                text(&mut record[12..140], message);
            }
        }
        Ok(record)
    }
}
