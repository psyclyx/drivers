//! Optional CPU subsystem format-2 register recipe. linux:
//! update_reg_dump_table, config_cpuss_register, register_config_store.
//! All offsets are relative to a firmware-defined register bank. Obtain
//! the readable or writable bank ranges from the authorized provider.
use crate::{Invalid, Result};
use hw::DmaBuffer;

/// INPUT_DATA_BY_HLOS.
pub const MAGIC: u32 = 0x00c0_ffee;
/// FORMAT_VERSION_2.
pub const VERSION: u32 = 2;
const FIRST: u32 = 4;
const LIMIT: u32 = 0x00ff_ffff;

/// An allowed contiguous bank in the firmware register space.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bank {
    start: u32,
    bytes: u32,
}
impl Bank {
    /// Relative offset and length of an authorized word-aligned window.
    pub fn new(start: u32, bytes: u32) -> Result<Self> {
        if !start.is_multiple_of(4)
            || bytes == 0
            || !bytes.is_multiple_of(4)
            || start.checked_add(bytes - 1).is_none()
        {
            return Err(Invalid::Command.into());
        }
        Ok(Self { start, bytes })
    }
    fn at(self, offset: u32, size: u32) -> Result<u32> {
        if !offset.is_multiple_of(4)
            || size == 0
            || !size.is_multiple_of(4)
            || offset.checked_add(size).is_none_or(|n| n > self.bytes)
        {
            return Err(Invalid::Command.into());
        }
        Ok(self.start + offset)
    }
    /// Read a block once. Firmware reserves word zero as a terminator,
    /// so a block at offset zero must be split into individual reads.
    pub fn read(self, offset: u32, bytes: u32) -> Result<Command> {
        let addr = self.at(offset, bytes)?;
        if bytes > 4 && addr == 0 {
            return Err(Invalid::Command.into());
        }
        Ok(if bytes == 4 {
            Command {
                first: addr | 1,
                second: None,
                output: 4,
            }
        } else {
            Command {
                first: addr,
                second: Some(bytes),
                output: bytes,
            }
        })
    }
    /// Sample one register repeatedly.
    pub fn repeat(self, offset: u32, count: u32) -> Result<Command> {
        if !(1..=LIMIT).contains(&count) {
            return Err(Invalid::Command.into());
        }
        Ok(Command {
            first: self.at(offset, 4)? | 3,
            second: Some((2 << 24) | count),
            output: count * 4,
        })
    }
    /// Select a capture register in a bank the provider permits writing.
    pub fn write(self, offset: u32, value: u32) -> Result<Command> {
        Ok(Command {
            first: self.at(offset, 4)? | 2,
            second: Some(value),
            output: 4,
        })
    }
}
/// Validated one- or two-word capture operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Command {
    first: u32,
    second: Option<u32>,
    output: u32,
}
impl Command {
    /// Firmware delay in the duration units of the target.
    pub fn delay(value: u32) -> Result<Self> {
        if value > LIMIT {
            return Err(Invalid::Command.into());
        }
        Ok(Self {
            first: 3,
            second: Some((1 << 24) | value),
            output: 4,
        })
    }
    fn write_to(self, d: &mut impl DmaBuffer, at: &mut usize) {
        d.write_u32_le(*at, self.first);
        *at += 4;
        if let Some(word) = self.second {
            d.write_u32_le(*at, word);
            *at += 4;
        }
    }
}
/// Two terminated command lists and their output area.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan<'a> {
    /// Number of possible CPUs sampled by firmware.
    pub cpus: u32,
    /// Reserved count of two-word commands for the per-core list.
    pub slots: u32,
    /// Commands repeated for each CPU.
    pub per_cpu: &'a [Command],
    /// Commands executed once.
    pub system: &'a [Command],
}
/// Checked offsets within the record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Index of the first system command in 32-bit words.
    pub system_word: u32,
    /// Byte offset of the first result.
    pub output: u32,
    /// Exclusive end of reserved results in bytes.
    pub end: u32,
}

fn add(a: u32, b: u32) -> Result<u32> {
    a.checked_add(b).ok_or_else(|| Invalid::Size.into())
}
fn mul(a: u32, b: u32) -> Result<u32> {
    a.checked_mul(b).ok_or_else(|| Invalid::Size.into())
}
impl Plan<'_> {
    /// Compute all input and output bounds without changing memory.
    pub fn layout(&self) -> Result<Layout> {
        if self.cpus == 0 || self.per_cpu.len() > self.slots as usize {
            return Err(Invalid::Command.into());
        }
        let system_word = add(FIRST + 1, mul(2, self.slots)?)?;
        let mut output = mul(add(system_word, 1)?, 4)?;
        let mut bytes = 0;
        for op in self.per_cpu {
            bytes = add(bytes, mul(op.output, self.cpus)?)?;
        }
        for op in self.system {
            output = add(output, if op.second.is_some() { 8 } else { 4 })?;
            bytes = add(bytes, op.output)?;
        }
        Ok(Layout {
            system_word,
            output,
            end: add(output, bytes)?,
        })
    }
    /// Initialize a private CPU record. A rejected recipe leaves it intact.
    pub fn encode(&self, d: &mut impl DmaBuffer) -> Result<Layout> {
        let layout = self.layout()?;
        if d.len() > u32::MAX as usize
            || !d.len().is_multiple_of(4)
            || layout.end as usize > d.len()
            || layout.output as usize >= d.len()
        {
            return Err(Invalid::Capacity.into());
        }
        d.zero(0, layout.output as usize);
        d.write_u32_le(0, MAGIC);
        d.write_u32_le(4, VERSION);
        d.write_u32_le(8, layout.system_word);
        d.write_u32_le(12, layout.output);
        let mut at = FIRST as usize * 4;
        for op in self.per_cpu {
            op.write_to(d, &mut at);
        }
        at = layout.system_word as usize * 4;
        for op in self.system {
            op.write_to(d, &mut at);
        }
        let fill = [0xde; 64];
        at = layout.output as usize;
        while at < d.len() {
            let n = (d.len() - at).min(fill.len());
            d.write_bytes(at, &fill[..n]);
            at += n;
        }
        Ok(layout)
    }
}
