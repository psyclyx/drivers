//! Register names and fields for a trace, from a driver's `hw::regs!` map.
//!
//! ```
//! use hw::regmap::{FieldInfo, RegInfo, Width};
//! use probe::{decode, Dir, Io, Record};
//!
//! static CC_FIELDS: &[FieldInfo] = &[
//!     FieldInfo { name: "EN", shift: 0, width: 1 },
//!     FieldInfo { name: "IOSQES", shift: 16, width: 4 },
//! ];
//! static MAP: &[RegInfo] = &[RegInfo::new("CC", 0x14, Width::W32, CC_FIELDS)];
//!
//! let r = Record::Mmio(Io { tag: "nvme0", dir: Dir::Write, offset: 0x14, width: Width::W32, value: 0x6_0001 });
//! assert_eq!(
//!     decode::with(MAP).record(&r).to_string(),
//!     "wr32 nvme0.CC <- 0x60001 {EN=1 IOSQES=6}"
//! );
//! ```

use core::fmt;

use hw::RegMap;
use hw::regmap::{Hit, Shape, lookup};

use crate::record::{AsRecord, Dir, Io, Record, bits};

/// A decoder over one register map.
#[derive(Debug, Clone, Copy)]
pub struct Decoder {
    map: RegMap,
}

/// Decode register accesses with `map` (the `pub const` a driver's
/// `hw::regs!` block emits). Accesses to offsets the map does not name
/// print as offsets.
#[must_use]
pub const fn with(map: RegMap) -> Decoder {
    Decoder { map }
}

impl Decoder {
    /// The name of the register at `offset`, if the map has it:
    /// `CC`, `CAP+4`, `PORT_CMD[3]`, `DBS+0xc`.
    #[must_use]
    pub fn name(&self, offset: usize) -> Option<RegName> {
        lookup(self.map, offset).map(RegName)
    }
    /// One record, decoded (`Display`).
    #[must_use]
    pub const fn record(self, r: &Record) -> Decoded<'_> {
        Decoded { d: self, r }
    }
    /// A whole trace, one decoded record per line with its index
    /// (`Display`): what to print when a wait times out.
    #[must_use]
    pub const fn trace<T: AsRecord>(self, t: &[T]) -> Trace<'_, T> {
        Trace {
            d: self,
            t,
            first: 0,
        }
    }
    /// Records `from..=to` of `t` (clamped to it), numbered by their index
    /// in `t`: the context of an audit finding
    /// (`span(t, finding.dma, finding.write)`).
    #[must_use]
    pub fn span<T: AsRecord>(self, t: &[T], from: usize, to: usize) -> Trace<'_, T> {
        let end = to.saturating_add(1).min(t.len());
        let from = from.min(end);
        Trace {
            d: self,
            t: &t[from..end],
            first: from,
        }
    }
}

/// A register's name as found in a map (`Display`).
#[derive(Debug, Clone, Copy)]
pub struct RegName(Hit);

impl fmt::Display for RegName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Hit { reg, index, byte } = self.0;
        f.write_str(reg.name)?;
        if let Shape::Array { .. } = reg.shape {
            write!(f, "[{index}]")?;
        }
        match (reg.shape, byte) {
            (_, 0) => Ok(()),
            (Shape::Region, b) => write!(f, "+{b:#x}"),
            (_, b) => write!(f, "+{b}"),
        }
    }
}

/// One decoded record.
pub struct Decoded<'a> {
    d: Decoder,
    r: &'a Record,
}

impl Decoded<'_> {
    fn io(&self, f: &mut fmt::Formatter<'_>, port: bool, io: &Io) -> fmt::Result {
        let Some(hit) = lookup(self.d.map, io.offset) else {
            return fmt::Display::fmt(self.r, f);
        };
        let (op, arrow) = match (port, io.dir) {
            (false, Dir::Read) => ("rd", "->"),
            (false, Dir::Write) => ("wr", "<-"),
            (true, Dir::Read) => ("in", "->"),
            (true, Dir::Write) => ("out", "<-"),
        };
        write!(
            f,
            "{op}{} {}.{} {arrow} {:#x}",
            bits(io.width),
            io.tag,
            RegName(hit),
            io.value
        )?;
        // Fields only for a whole-register access.
        if hit.byte == 0 && hit.reg.width == io.width && !hit.reg.fields.is_empty() {
            f.write_str(" {")?;
            for (i, field) in hit.reg.fields.iter().enumerate() {
                if i > 0 {
                    f.write_str(" ")?;
                }
                write!(f, "{}={}", field.name, field.get(io.value))?;
            }
            f.write_str("}")?;
        }
        Ok(())
    }
}

impl fmt::Display for Decoded<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.r {
            Record::Mmio(io) => self.io(f, false, io),
            Record::Port(io) => self.io(f, true, io),
            r => fmt::Display::fmt(r, f),
        }
    }
}

/// A decoded trace.
pub struct Trace<'a, T> {
    d: Decoder,
    t: &'a [T],
    first: usize,
}

impl<T: AsRecord> fmt::Display for Trace<'_, T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (i, t) in self.t.iter().enumerate() {
            let r = t.as_record();
            writeln!(f, "{:5} {}", self.first + i, self.d.record(&r))?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::regmap::{RegInfo, Width};
    use std::string::ToString;

    static MAP: &[RegInfo] = &[
        RegInfo::new("CAP", 0, Width::W64, &[]),
        RegInfo::new("PORT", 0x100, Width::W32, &[]).array(4, 0x80),
        RegInfo::new("DBS", 0x1000, Width::W32, &[]).region(),
    ];

    fn wr(offset: usize, width: Width) -> Record {
        Record::Mmio(Io {
            tag: "d",
            dir: Dir::Write,
            offset,
            width,
            value: 5,
        })
    }

    #[test]
    fn names_shapes_and_unknown_offsets() {
        let d = with(MAP);
        assert_eq!(d.name(4).unwrap().to_string(), "CAP+4");
        assert_eq!(d.name(0x180).unwrap().to_string(), "PORT[1]");
        assert_eq!(d.name(0x100c).unwrap().to_string(), "DBS+0xc");
        assert_eq!(
            d.record(&wr(0x1000, Width::W32)).to_string(),
            "wr32 d.DBS <- 0x5"
        );
        assert_eq!(
            d.record(&wr(0x50, Width::W32)).to_string(),
            "wr32 d+0x0050 <- 0x5"
        );
        let t = [wr(0, Width::W64), Record::Fence(hw::Fence::Full)];
        assert_eq!(
            d.trace(&t).to_string(),
            "    0 wr64 d.CAP <- 0x5\n    1 fence Full\n"
        );
    }
}
