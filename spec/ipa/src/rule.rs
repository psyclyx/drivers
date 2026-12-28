//! IPA 4.5 and later filter/routing tables before IPA 5.0. All rule
//! headers, extra offset blocks and value blocks are eight-byte aligned.
//! linux: ipa_fltrt_create_tbl_addr, ipa_rt_gen_hw_rule_ipav4_5,
//! ipa_flt_gen_hw_rule_ipav4_5 and ipa_fltrt_generate_hw_rule_bdy_from_eq.
use crate::{Error, Ip, MISS, Result, Table};
use hw::{BusAddr, ByteSource};
mod equations;
use equations::Plan;
pub use equations::{Equation, Equations, Masked, Range, Wide};
pub mod v5;
/// Required system table alignment and size granularity.
pub const BLOCK: usize = 128;
/// Prefetch slack recommended for a local rule region.
pub const PREFETCH: usize = 256;
/// One table header pointer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pointer {
    /// Local byte offset relative to the start of the table region.
    Local(u32),
    /// Bus address of an external list.
    System(BusAddr),
}

impl Pointer {
    /// Local addresses use eight-byte units and share the system alignment field.
    pub const fn encode(self) -> Result<u64> {
        match self {
            Self::Local(offset) if offset.is_multiple_of(8) => Ok(((offset as u64) << 4) | 1),
            Self::System(address) if address.is_aligned(128) => Ok(address.0),
            _ => Err(Error::Alignment),
        }
    }
    /// Decode an individual table pointer.
    pub const fn decode(value: u64) -> Result<Self> {
        if value & 0x7e != 0 {
            return Err(Error::Reserved);
        }
        if value & 1 == 0 {
            return Ok(Self::System(BusAddr(value)));
        }
        if value >> 4 > u32::MAX as u64 {
            return Err(Error::Range);
        }
        Ok(Self::Local((value >> 4) as u32))
    }
}
/// Header area size, including the filter pipe mask when supplied.
pub const fn header_bytes(mask: Option<u32>, count: usize) -> Result<usize> {
    if count > 32 {
        return Err(Error::Length);
    }
    if let Some(m) = mask {
        if m.count_ones() as usize != count {
            return Err(Error::Length);
        }
        Ok(8 * (count + 1))
    } else {
        Ok(count * 8)
    }
}
/// Encode a filter (mask present) or routing header table. With a mask,
/// pointers are in order of increasing enabled physical endpoint number.
pub fn headers(mask: Option<u32>, pointers: &[Pointer], dst: &mut [u8]) -> Result<usize> {
    let n = header_bytes(mask, pointers.len())?;
    let out = dst.get_mut(..n).ok_or(Error::Capacity)?;
    for p in pointers {
        p.encode()?;
    }
    let mut rows = out.as_chunks_mut::<8>().0.iter_mut();
    if let Some(mask) = mask {
        rows.next()
            .ok_or(Error::Length)?
            .copy_from_slice(&(u64::from(mask) << 1).to_le_bytes());
    }
    for (row, p) in rows.zip(pointers) {
        row.copy_from_slice(&p.encode()?.to_le_bytes());
    }
    Ok(n)
}
/// Find the byte offset of a filter pointer by physical endpoint.
pub const fn filter_offset(mask: u32, id: u8) -> Option<usize> {
    if id >= 32 || mask & (1 << id) == 0 {
        return None;
    }
    Some(8 * (1 + (mask & ((1 << id) - 1)).count_ones() as usize))
}
/// Action after a filter hit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Action {
    /// Pass directly to routing.
    Route = 0,
    /// Apply source NAT.
    SourceNat = 1,
    /// Apply destination NAT.
    DestinationNat = 2,
    /// Divert to the exception endpoint.
    Exception = 3,
}

/// Classifier action.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Filter {
    /// Filter behavior.
    pub action: Action,
    /// Routing table ID.
    pub route: u8,
    /// Packet data network.
    pub pdn: u8,
    /// Apply lookup metadata.
    pub metadata: bool,
}

/// Route header or processing-context address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Header in system memory.
    pub system: bool,
    /// Select processing context.
    pub context: bool,
    /// Byte offset in the selected table.
    pub offset: u16,
}

impl Header {
    /// Empty template at offset zero in local memory.
    pub const EMPTY: Self = Self {
        system: false,
        context: false,
        offset: 0,
    };
    /// Route header fields, already shifted into their header positions.
    pub const fn encode(self) -> Result<u64> {
        let shift = if self.context { 5 } else { 2 };
        if self.offset & ((1 << shift) - 1) != 0 {
            return Err(Error::Alignment);
        }
        let off = self.offset >> shift;
        if off >= 512 {
            return Err(Error::Range);
        }
        Ok(((self.system as u64) << 21) | ((off as u64) << 22) | ((self.context as u64) << 31))
    }
}
/// Routing action.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Route {
    /// Destination endpoint.
    pub destination: u8,
    /// Header table selection.
    pub header: Header,
}

/// Table-specific action.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    /// Filter-table action.
    Filter(Filter),
    /// Routing-table action.
    Route(Route),
}

/// Rule header shared by parsed and generated rules.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Attributes {
    /// Action after a match.
    pub target: Target,
    /// Hardware rule identifier.
    pub id: u16,
    /// Hardware priority, smaller wins.
    pub priority: u16,
    /// Retain the input header.
    pub retain: bool,
    /// Statistics counter, zero disables accounting.
    pub counter: u8,
}

impl Attributes {
    /// Pack a validated rule header. A zero word terminates a list.
    pub fn encode(self, mask: u16) -> Result<u64> {
        if self.id >= MISS || self.priority > 1023 || mask == 0 {
            return Err(Error::Range);
        }
        let common = u64::from(mask)
            | (u64::from(self.priority) << 32)
            | (u64::from(self.counter >> 6) << 42)
            | (u64::from(self.id) << 48)
            | (u64::from(self.counter & 63) << 58);
        let flags = match self.target {
            Target::Filter(f) => {
                if f.route >= 32 || f.pdn >= 16 {
                    return Err(Error::Range);
                }
                u64::from(f.action as u8) << 16
                    | u64::from(f.route) << 21
                    | u64::from(self.retain) << 26
                    | u64::from(f.pdn) << 27
                    | u64::from(f.metadata) << 31
            }
            Target::Route(r) => {
                if r.destination >= 32 {
                    return Err(Error::Range);
                }
                u64::from(r.destination) << 16 | r.header.encode()? | u64::from(self.retain) << 47
            }
        };
        Ok(common | flags)
    }
    /// Decode the action and identifiers using the correct table layout.
    pub fn decode(table: Table, word: u64) -> Result<Self> {
        let (target, retain) = match table {
            Table::Filter(_) => {
                let action = match (word >> 16) & 31 {
                    0 => Action::Route,
                    1 => Action::SourceNat,
                    2 => Action::DestinationNat,
                    3 => Action::Exception,
                    _ => return Err(Error::Format),
                };
                (
                    Target::Filter(Filter {
                        action,
                        route: ((word >> 21) & 31) as u8,
                        pdn: ((word >> 27) & 15) as u8,
                        metadata: word & (1 << 31) != 0,
                    }),
                    word & (1 << 26) != 0,
                )
            }
            Table::Route(_) => {
                let context = word & (1 << 31) != 0;
                let header = Header {
                    system: word & (1 << 21) != 0,
                    context,
                    offset: (((word >> 22) & 0x1ff) as u16) << if context { 5 } else { 2 },
                };
                (
                    Target::Route(Route {
                        destination: ((word >> 16) & 31) as u8,
                        header,
                    }),
                    word & (1 << 47) != 0,
                )
            }
        };
        let result = Self {
            target,
            retain,
            id: ((word >> 48) & 0x3ff) as u16,
            priority: ((word >> 32) & 0x3ff) as u16,
            counter: ((word >> 58) | ((word >> 36) & 0xc0)) as u8,
        };
        if result.encode(word as u16)? != word {
            return Err(Error::Reserved);
        }
        Ok(result)
    }
}
/// Rule to emit. The builder places equations in hardware order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rule<'a> {
    /// Header fields.
    pub attributes: Attributes,
    /// Match criteria. An empty list generates the canonical wildcard.
    pub equations: &'a [Equation],
}
impl Rule<'_> {
    fn plan(self, table: Table) -> Result<(u64, Plan)> {
        let ((Table::Filter(ip), Target::Filter(_)) | (Table::Route(ip), Target::Route(_))) =
            (table, self.attributes.target)
        else {
            return Err(Error::Format);
        };
        let plan = Plan::new(ip, self.equations)?;
        Ok((self.attributes.encode(plan.mask)?, plan))
    }
    /// Rule length, excluding any list terminator.
    pub fn bytes(self, table: Table) -> Result<usize> {
        Ok(8 + self.plan(table)?.1.bytes())
    }
    /// Emit one rule after checking the complete layout.
    pub fn encode(self, table: Table, dst: &mut [u8]) -> Result<usize> {
        let (header, plan) = self.plan(table)?;
        let n = 8 + plan.bytes();
        let out = dst.get_mut(..n).ok_or(Error::Capacity)?;
        out[..8].copy_from_slice(&header.to_le_bytes());
        plan.write(self.equations, &mut out[8..]);
        Ok(n)
    }
}
/// Length including a zero doubleword terminator.
pub fn list_bytes(table: Table, rules: &[Rule<'_>]) -> Result<usize> {
    rules.iter().try_fold(8usize, |n, rule| {
        n.checked_add(rule.bytes(table)?).ok_or(Error::Length)
    })
}
/// Write a complete rule list atomically with respect to validation.
pub fn list(table: Table, rules: &[Rule<'_>], dst: &mut [u8]) -> Result<usize> {
    let len = list_bytes(table, rules)?;
    if len > dst.len() {
        return Err(Error::Capacity);
    }
    let mut used = 0;
    for rule in rules {
        used += rule.encode(table, &mut dst[used..])?;
    }
    dst[used..len].fill(0);
    Ok(len)
}
/// Borrowed parsed rule.
#[derive(Clone, Debug)]
pub struct View<'a> {
    /// Header fields.
    pub attributes: Attributes,
    /// Hardware equation bitmap.
    pub mask: u16,
    /// Decoded match criteria.
    pub equations: Equations<'a>,
}
/// Read a single rule and remaining list. An eight-byte zero terminator
/// returns None. Malformed padding and incompatible actions are rejected.
pub fn split(table: Table, src: &[u8]) -> Result<(Option<View<'_>>, &[u8])> {
    let (header, src) = src.split_at_checked(8).ok_or(Error::Length)?;
    let word = header.u64_at(0);
    if word == 0 {
        return Ok((None, src));
    }
    let mask = word as u16;
    let attributes = Attributes::decode(table, word)?;
    let ip = match table {
        Table::Filter(ip) | Table::Route(ip) => ip,
    };
    let (equations, remaining) = Equations::read(ip, mask, src)?;
    Ok((
        Some(View {
            attributes,
            mask,
            equations,
        }),
        remaining,
    ))
}
