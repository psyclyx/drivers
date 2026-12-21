//! Checked access to a snapshot of the version 4 GOV_DBG shared buffer.
//! Use the ACPM framework's named buffer API to copy a stable snapshot.
//! Records in the ring are in physical order and can straddle wrap.
use crate::{Error, Invalid, Result, Unsupported};
/// Name in the ACPM shared memory directory.
pub const NAME: &[u8] = b"GOV_DBG";
/// Number of samples in the bulk ring.
pub const SAMPLES: usize = 240;
const RECORD: usize = 6;
const ZONES: usize = 2 + SAMPLES * RECORD;
/// Size of the complete v4 buffer in native words.
pub const fn words(zones: u8) -> usize {
    ZONES + zones as usize * 2 + 2
}
/// Thermal governor state for one zone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Current {
    /// Cooling device state.
    pub state: u8,
    /// Zone temperature in degrees Celsius.
    pub temperature: u8,
    /// Setpoint in degrees Celsius.
    pub control: u8,
    /// PID error term.
    pub pid: u16,
}

/// CPU thermal pressure report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pressure {
    /// Active zone mask.
    pub switched_on: u8,
    /// DFS zone mask.
    pub dfs: u8,
    /// Firmware thermal pressure per cluster.
    pub pressure: [u8; 3],
}

/// One circular trace entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Firmware ticks.
    pub timestamp: u64,
    /// Originating zone.
    pub zone: u8,
    /// Thermal state.
    pub current: Current,
    /// PID power range.
    pub range: u16,
    /// Proportional term.
    pub proportional: u16,
    /// Integral term.
    pub integral: u32,
}

/// A checked view over a snapshot, with no pointer casts.
pub struct Snapshot<'a> {
    data: &'a [u32],
    zones: u8,
}
impl<'a> Snapshot<'a> {
    /// Reject mismatched magic, version, zone count or size.
    pub fn new(data: &'a [u32], zones: u8) -> Result<Self> {
        if zones == 0 || data.len() != words(zones) || data[1] != 0x5a55_4d41 || data[0] & 255 != 4
        {
            return Err(Error::Unsupported(Unsupported::Trace));
        }
        Ok(Self { data, zones })
    }
    /// Latest state of a firmware zone.
    pub fn current(&self, id: u8) -> Result<Current> {
        if id >= self.zones {
            return Err(Error::Invalid(Invalid::Zone));
        }
        let pos = ZONES + 2 * usize::from(id);
        let [state, temperature, control, _] = self.data[pos].to_le_bytes();
        Ok(Current {
            state,
            temperature,
            control,
            pid: self.data[pos + 1] as u16,
        })
    }
    /// Cluster pressure and switch states.
    pub fn pressure(&self) -> Pressure {
        let pos = self.data.len() - 2;
        let [switched_on, dfs, first, second] = self.data[pos].to_le_bytes();
        Pressure {
            switched_on,
            dfs,
            pressure: [first, second, self.data[pos + 1] as u8],
        }
    }
    /// Physical record by index. Ignore empty slots and invalid zone numbers.
    pub fn sample(&self, index: usize) -> Option<Sample> {
        if index >= SAMPLES {
            return None;
        }
        let row = &self.data[2 + index * RECORD..];
        let timestamp = u64::from(row[0]) | (u64::from(row[1]) << 32);
        let [zone, state, temperature, control] = row[2].to_le_bytes();
        if timestamp == 0 || zone >= self.zones {
            return None;
        }
        let current = Current {
            state,
            temperature,
            control,
            pid: row[3] as u16,
        };
        Some(Sample {
            timestamp,
            zone,
            current,
            range: row[4] as u16,
            proportional: (row[4] >> 16) as u16,
            integral: row[5],
        })
    }
    /// Iterate the time-ordered ring after the last delivered tick.
    pub fn since(&self, after: u64) -> impl Iterator<Item = Sample> + '_ {
        let start = (0..SAMPLES)
            .filter_map(|i| self.sample(i).map(|row| (row.timestamp, i)))
            .min()
            .map_or(0, |(_, i)| i);
        (0..SAMPLES)
            .filter_map(move |i| self.sample((start + i) % SAMPLES))
            .filter(move |r| r.timestamp > after)
    }
}
