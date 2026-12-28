//! IPA 5.5 rule headers and filter bitmap. Equations, list pointers and
//! alignment match the earlier tables, only the words around them moved.
//!
//! The optional extension half-word (TTL, QoS and ingress policing) is
//! never written, and a list containing one is rejected on read.
//!
//! linux: ipa_table.c, ipa_filter_reset_table and the downstream
//! ipahal_fltrt.c, ipa_rt_gen_hw_rule_ipav5_5 and
//! ipa_flt_gen_hw_rule_ipav5_5.
use super::{Action, Attributes, Equations, Filter, Header, Plan, Route, Target};
use crate::{Error, MISS, Result, Table};
use hw::ByteSource;
hw::bitfield! {
    /// Fields shared by both rule headers.
    pub struct Common(u64) {
        /// Equation bitmap.
        EQUATIONS: [0..16],
        /// Destination endpoint or routing table.
        TARGET: [16..24],
        /// Statistics counter.
        COUNTER: [24..32],
        /// Priority, smaller wins.
        PRIORITY: [32..40],
        /// An extension half-word follows the header.
        EXTENDED: [40],
        /// Close the aggregate after this packet.
        CLOSE: [41],
        /// Rule identifier.
        ID: [42..52],
    }
}
hw::bitfield! {
    /// Fields only in a route header.
    pub struct Routing(u64) {
        /// Header offset, in dwords or 32-byte contexts.
        OFFSET: [52..61],
        /// The offset selects a processing context.
        CONTEXT: [61],
        /// Retain the input header.
        RETAIN: [62],
        /// Header in system memory.
        SYSTEM: [63],
    }
}
hw::bitfield! {
    /// Fields only in a filter header.
    pub struct Filtering(u64) {
        /// Action after a match.
        ACTION: [52..57],
        /// Packet data network.
        PDN: [57..61],
        /// Apply lookup metadata.
        METADATA: [61],
        /// Retain the input header.
        RETAIN: [62],
        /// Zero.
        RESERVED: [63],
    }
}
/// First word of a filter table. Unlike IPA 4.x, bit zero is endpoint zero.
pub const fn bitmap(mask: u32) -> u64 {
    mask as u64
}
/// One rule and the aggregation control this header adds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rule<'a> {
    /// Action, identifiers and criteria. Priority is at most 255.
    pub rule: super::Rule<'a>,
    /// Close the receive aggregate and interrupt after a matching packet.
    pub close: bool,
}
impl<'a> From<super::Rule<'a>> for Rule<'a> {
    fn from(rule: super::Rule<'a>) -> Self {
        Self { rule, close: false }
    }
}
/// Pack a validated rule header. A zero word terminates a list.
pub fn encode(a: Attributes, close: bool, mask: u16) -> Result<u64> {
    if a.id >= MISS || a.priority > 255 || mask == 0 {
        return Err(Error::Range);
    }
    let (target, rest) = match a.target {
        Target::Filter(f) => {
            if f.pdn >= 16 {
                return Err(Error::Range);
            }
            let bits = Filtering(0)
                .with(Filtering::ACTION, f.action as u64)
                .with(Filtering::PDN, u64::from(f.pdn))
                .with(Filtering::METADATA, u64::from(f.metadata))
                .with(Filtering::RETAIN, u64::from(a.retain));
            (f.route, bits.0)
        }
        Target::Route(r) => {
            // Validates alignment and range. The offset itself moved.
            r.header.encode()?;
            let shift = if r.header.context { 5 } else { 2 };
            let bits = Routing(0)
                .with(Routing::OFFSET, u64::from(r.header.offset >> shift))
                .with(Routing::CONTEXT, u64::from(r.header.context))
                .with(Routing::RETAIN, u64::from(a.retain))
                .with(Routing::SYSTEM, u64::from(r.header.system));
            (r.destination, bits.0)
        }
    };
    let common = Common(0)
        .with(Common::EQUATIONS, u64::from(mask))
        .with(Common::TARGET, u64::from(target))
        .with(Common::COUNTER, u64::from(a.counter))
        .with(Common::PRIORITY, u64::from(a.priority))
        .with(Common::CLOSE, u64::from(close))
        .with(Common::ID, u64::from(a.id));
    Ok(common.0 | rest)
}
/// Decode a rule header and its aggregation control.
pub fn decode(table: Table, word: u64) -> Result<(Attributes, bool)> {
    let c = Common(word);
    if c.get(Common::EXTENDED) != 0 {
        return Err(Error::Format);
    }
    let target = c.get(Common::TARGET) as u8;
    let (target, retain) = match table {
        Table::Filter(_) => {
            let f = Filtering(word);
            let action = match f.get(Filtering::ACTION) {
                0 => Action::Route,
                1 => Action::SourceNat,
                2 => Action::DestinationNat,
                3 => Action::Exception,
                _ => return Err(Error::Format),
            };
            let filter = Filter {
                action,
                route: target,
                pdn: f.get(Filtering::PDN) as u8,
                metadata: f.get(Filtering::METADATA) != 0,
            };
            (Target::Filter(filter), f.get(Filtering::RETAIN) != 0)
        }
        Table::Route(_) => {
            let r = Routing(word);
            let context = r.get(Routing::CONTEXT) != 0;
            let route = Route {
                destination: target,
                header: Header {
                    system: r.get(Routing::SYSTEM) != 0,
                    context,
                    offset: (r.get(Routing::OFFSET) as u16) << if context { 5 } else { 2 },
                },
            };
            (Target::Route(route), r.get(Routing::RETAIN) != 0)
        }
    };
    let attributes = Attributes {
        target,
        retain,
        id: c.get(Common::ID) as u16,
        priority: c.get(Common::PRIORITY) as u16,
        counter: c.get(Common::COUNTER) as u8,
    };
    let close = c.get(Common::CLOSE) != 0;
    if encode(attributes, close, word as u16)? != word {
        return Err(Error::Reserved);
    }
    Ok((attributes, close))
}
impl Rule<'_> {
    fn plan(self, table: Table) -> Result<(u64, Plan)> {
        let ((Table::Filter(ip), Target::Filter(_)) | (Table::Route(ip), Target::Route(_))) =
            (table, self.rule.attributes.target)
        else {
            return Err(Error::Format);
        };
        let plan = Plan::new(ip, self.rule.equations)?;
        Ok((encode(self.rule.attributes, self.close, plan.mask)?, plan))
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
        plan.write(self.rule.equations, &mut out[8..]);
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
    /// Header fields, bitmap and criteria.
    pub rule: super::View<'a>,
    /// Close the receive aggregate after a matching packet.
    pub close: bool,
}
/// Read a single rule and the remaining list. An
/// eight-byte zero terminator returns None.
pub fn split(table: Table, src: &[u8]) -> Result<(Option<View<'_>>, &[u8])> {
    let (header, src) = src.split_at_checked(8).ok_or(Error::Length)?;
    let word = header.u64_at(0);
    if word == 0 {
        return Ok((None, src));
    }
    let mask = word as u16;
    let (attributes, close) = decode(table, word)?;
    let (Table::Filter(ip) | Table::Route(ip)) = table;
    let (equations, remaining) = Equations::read(ip, mask, src)?;
    let rule = super::View {
        attributes,
        mask,
        equations,
    };
    Ok((Some(View { rule, close }), remaining))
}
