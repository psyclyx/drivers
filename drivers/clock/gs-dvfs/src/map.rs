//! Firmware FVMAP directory and voltage table offsets. Header fields
//! are packed little endian. A member pointer may be only 16-bit aligned.
use crate::{Error, Fault, Invalid, Result};
/// Size of the Linux voltage map copy.
pub const BYTES: usize = 8192;
const HEADER: usize = 24;
const BAD: Error = Error::Device(Fault::Map);
/// A firmware frequency table, borrowed in native ACPM words.
#[derive(Clone, Copy, Debug)]
pub struct Map<'a> {
    data: &'a [u32],
    count: u8,
}
impl<'a> Map<'a> {
    /// Validate the header extent. Check each domain independently so
    /// an unavailable spare domain cannot prevent using a live clock.
    pub fn new(data: &'a [u32], count: u8) -> Result<Self> {
        if count == 0 || data.len() > BYTES / 4 || data.len() < usize::from(count) * HEADER / 4 {
            return Err(BAD);
        }
        Ok(Self { data, count })
    }
    fn span(self, base: usize, bytes: usize, align: usize) -> Result<()> {
        if !base.is_multiple_of(align)
            || base < usize::from(self.count) * HEADER
            || base
                .checked_add(bytes)
                .is_none_or(|end| end > self.data.len() * 4)
        {
            return Err(BAD);
        }
        Ok(())
    }
    fn half(self, off: usize) -> u16 {
        (self.data[off / 4] >> (8 * (off & 2))) as u16
    }
    /// Read a single 24-byte header. `index` is the ACPM domain number.
    pub fn domain(self, index: u8) -> Result<Domain<'a>> {
        if index >= self.count {
            return Err(Error::Invalid(Invalid::Domain));
        }
        let base = usize::from(index) * HEADER;
        let h = &self.data[base / 4..][..6];
        let [kind, levels, members, plls] = h[0].to_le_bytes();
        let [muxes, dividers, _, _] = h[1].to_le_bytes();
        let [initial, gates, _, _] = h[2].to_le_bytes();
        if levels == 0 || plls > members {
            return Err(BAD);
        }
        let rates = usize::from(self.half(base + 20));
        let selectors = usize::from(self.half(base + 18));
        self.span(rates, usize::from(levels) * 8, 4)?;
        if members != 0 {
            self.span(selectors, usize::from(members) * 2, 2)?;
        }
        let layout = Layout {
            kind,
            levels,
            members,
            plls,
            muxes,
            dividers,
            gates,
            initial,
            gear: (h[1] >> 16) as u16,
        };
        let result = Domain {
            map: self,
            index,
            layout,
            rates,
            selectors,
        };
        for point in result.points() {
            if point.khz == 0 || point.khz == u32::MAX || point.uv == u32::MAX {
                return Err(BAD);
            }
        }
        Ok(result)
    }
}
/// Operating point advertised by firmware.
pub use clock::OperatingPoint as Point;

/// Per-domain header metadata.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Firmware DVFS type.
    pub kind: u8,
    /// Frequency entries.
    pub levels: u8,
    /// Clock members.
    pub members: u8,
    /// PLL members at the beginning of the member array.
    pub plls: u8,
    /// Multiplexers.
    pub muxes: u8,
    /// Dividers.
    pub dividers: u8,
    /// Clock gates.
    pub gates: u8,
    /// Firmware boot level index.
    pub initial: u8,
    /// Gear ratio.
    pub gear: u16,
}

/// Clock member referenced by FVMAP.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Member {
    /// PLL base address, lock offset and firmware level.
    Pll(u32, u16, u16),
    /// CMU register address.
    Clock(u32),
}

/// A validated frequency table. Member addresses remain firmware bus
/// addresses. A platform controls address translation and MMIO access.
#[derive(Clone, Copy, Debug)]
pub struct Domain<'a> {
    map: Map<'a>,
    index: u8,
    layout: Layout,
    rates: usize,
    selectors: usize,
}
impl Domain<'_> {
    /// Firmware table index.
    pub const fn id(self) -> u8 {
        self.index
    }
    /// Copy the header's counts and initial settings.
    pub const fn layout(self) -> Layout {
        self.layout
    }
    /// Enumerate all levels in firmware order.
    pub fn points(self) -> impl ExactSizeIterator<Item = Point> + DoubleEndedIterator {
        (0..self.layout.levels).map(move |index| self.point(index))
    }
    // All callers must check the index against layout.levels first.
    pub(crate) fn point(self, index: u8) -> Point {
        let start = self.rates / 4 + usize::from(index) * 2;
        Point {
            khz: self.map.data[start],
            uv: self.map.data[start + 1],
        }
    }
    /// Address one frequency entry.
    pub fn level(self, index: u8) -> Result<Point> {
        self.points()
            .nth(usize::from(index))
            .ok_or(Error::Invalid(Invalid::Level))
    }
    /// Initial point if the boot level is present.
    pub fn initial(self) -> Option<Point> {
        self.level(self.layout.initial).ok()
    }
    /// Select the lowest supported frequency in an inclusive window.
    pub fn select(self, min_khz: u32, max_khz: u32) -> Result<Point> {
        self.points()
            .filter(|p| (min_khz..=max_khz).contains(&p.khz))
            .min_by_key(|p| p.khz)
            .ok_or(Error::Invalid(Invalid::Frequency))
    }
    /// Decode an indirect PLL entry or a compressed CMU address.
    pub fn member(self, index: u8) -> Result<Member> {
        if index >= self.layout.members {
            return Err(Error::Invalid(Invalid::Level));
        }
        let key = usize::from(self.map.half(self.selectors + 2 * usize::from(index)));
        if index < self.layout.plls {
            self.map.span(key, 8, 4)?;
            let address = self.map.data[key / 4];
            if address == 0 || address & 3 != 0 {
                return Err(BAD);
            }
            Ok(Member::Pll(
                address,
                self.map.half(key + 4),
                self.map.half(key + 6),
            ))
        } else {
            let block = key & 3;
            if block >= 3 {
                return Err(BAD);
            }
            let high = self
                .map
                .half(usize::from(self.index) * HEADER + 12 + block * 2);
            Ok(Member::Clock(
                (u32::from(high) << 16) | (key as u32 & 0xfffc),
            ))
        }
    }
}
