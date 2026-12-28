//! Translate embedded uplink filters from the modem into validated
//! hardware lists. No modem-supplied pointer or raw command reaches IPA.
//! The caller selects a filtered AP producer, approves policy, builds each
//! table, installs its pointer with [`Controller::install`] and pins it
//! through retirement. Empty sets withdraw a table.
//!
//! linux: ipa3_copy_ul_filter_rule_to_ipa, ipa3_wwan_add_ul_flt_rule_to_ipa,
//! ipahal_fltrt.c and ipa_qmi_service_v01.h.
use crate::{
    Controller, Invalid, Result, Version,
    error::wire,
    tables::{Key, List},
};
use hw::{DmaBuffer, Mmio};
use ipa::{
    Ip, MISS, Table,
    rule::{Action, Attributes, Equation as E, Filter, Masked, Range, Rule, Target, Wide, v5},
};
use qmi::{
    Status,
    ipa::filter::{self as spec, Install, Installed},
    packed::Words,
};

/// Explicit enumeration convention. Some firmware uses the kernel's
/// zero-based IP type and routing action despite the service IDL.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Encoding {
    /// Values from the public v01 service header. Includes dual-stack rules.
    Qmi,
    /// Native kernel enum values copied by downstream rmnet_ipa.
    Downstream,
}
impl Encoding {
    const fn action(self, v: u32) -> Result<Action> {
        match (self, v) {
            (Self::Qmi, 3) | (Self::Downstream, 0) => Ok(Action::Route),
            (_, 1) => Ok(Action::SourceNat),
            (_, 2) => Ok(Action::DestinationNat),
            (Self::Qmi, 4) | (Self::Downstream, 3) => Ok(Action::Exception),
            _ => Err(crate::Error::Invalid(Invalid::Message)),
        }
    }
    const fn families(self, v: u32) -> Result<[bool; 2]> {
        match (self, v) {
            (Self::Qmi, 1) | (Self::Downstream, 0) => Ok([true, false]),
            (Self::Qmi, 2) | (Self::Downstream, 1) => Ok([false, true]),
            (Self::Qmi, 3) => Ok([true, true]),
            _ => Err(crate::Error::Invalid(Invalid::Message)),
        }
    }
}
/// Local policy. A request is constrained to the modem route prefix
/// of the controller's validated SRAM layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy {
    /// Peer enum convention.
    pub encoding: Encoding,
    /// Local filtered producer. Any explicit source in the request must agree.
    pub source: u8,
    /// Lowest numeric priority value. Later rules have lower precedence.
    /// The last rule must stay below 1024, or 256 on IPA 5.5.
    pub priority: u16,
    /// First hardware rule ID assigned to legacy handle-based commands.
    pub first_legacy_id: u16,
}
/// Caller decision inputs. Translation, firewall and mux selectors are
/// metadata for host routing policy and do not replace hardware equations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Selection {
    /// Original firmware rule.
    pub rule: spec::Rule,
    /// Rule belongs to the translated set.
    pub translated: bool,
    /// Rule belongs to the uplink firewall set.
    pub firewall: bool,
}
/// Each combination of IP family and hash mode owns one pointer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bank {
    /// IP family.
    pub ip: Ip,
    /// Hashed list or plain list.
    pub hashed: bool,
}
impl Bank {
    /// All four hardware lists, plain before hashed within each family.
    pub const ALL: [Self; 4] = [
        Self {
            ip: Ip::V4,
            hashed: false,
        },
        Self {
            ip: Ip::V4,
            hashed: true,
        },
        Self {
            ip: Ip::V6,
            hashed: false,
        },
        Self {
            ip: Ip::V6,
            hashed: true,
        },
    ];
    const fn index(self) -> usize {
        let family = match self.ip {
            Ip::V4 => 0,
            Ip::V6 => 1,
        };
        family * 2 + self.hashed as usize
    }
}
/// Shape and validated constraints of one provisioning request.
#[derive(Debug)]
pub struct Plan<'a> {
    request: Install<'a>,
    policy: Policy,
    version: Version,
    routes: u8,
    sizes: [usize; 4],
    counts: [u32; 2],
}
/// A response to the incoming operation and the follow-up client
/// notification, both borrowing caller output storage only.
#[derive(Debug)]
pub struct Receipt<'a> {
    /// Reply to publish with [`super::Link::respond_filters`].
    pub response: spec::Response<'a>,
    /// Publish separately with [`super::Request::Installed`] after installation.
    pub notification: Installed<'a>,
}
fn masked(m: spec::Masked) -> Masked {
    Masked {
        mask: m.mask,
        value: m.value,
    }
}
// The service holds each 128-bit value in hardware little-endian byte
// order. The pure classifier compiler accepts most significant word first.
fn wide(v: [u8; 16]) -> [u32; 4] {
    let words = v.as_chunks::<4>().0;
    core::array::from_fn(|i| u32::from_le_bytes(words[3 - i]))
}
struct Compiled {
    attributes: Attributes,
    entries: [E; 16],
    n: usize,
    mask: u16,
}
impl Compiled {
    fn add(&mut self, i: usize, eq: Option<E>) {
        if let Some(e) = eq {
            self.entries[self.n] = e;
            self.n += 1;
            self.mask |= 1 << i;
        }
    }
    fn comparisons(&mut self, v: &spec::Matches) -> Result<()> {
        self.add(0, v.tos.map(|_| E::PureAck));
        self.add(1, v.protocol.map(E::Protocol));
        self.add(2, v.traffic.map(E::Traffic));
        for i in 0..2 {
            self.add(
                3 + i,
                v.wide[i].map(|m| {
                    E::Wide(Wide {
                        offset: m.offset,
                        mask: wide(m.mask),
                        value: wide(m.value),
                    })
                }),
            );
            self.add(
                5 + i,
                v.absolute[i].map(|m| E::Absolute(m.offset, masked(m))),
            );
            self.add(
                7 + i,
                v.transport[i].map(|m| E::Transport(m.offset, masked(m))),
            );
            self.add(
                10 + i,
                v.ranges[i].map(|m| {
                    E::Range(Range {
                        offset: m.offset,
                        low: m.low,
                        high: m.high,
                    })
                }),
            );
        }
        self.add(9, v.metadata.map(|m| E::Metadata(masked(m))));
        self.add(12, v.word.map(|(i, w)| E::Exact32(i, w)));
        self.add(13, v.half.map(|(i, w)| E::Exact16(i, w)));
        self.add(14, v.flow.map(E::Flow));
        self.add(15, v.fragment.then_some(E::Fragment));
        if v.bitmap != self.mask || [3, 5, 7, 10].iter().any(|i| self.mask & (3 << i) == 2 << i) {
            return Err(Invalid::Message.into());
        }
        Ok(())
    }
    fn rule(&self) -> Rule<'_> {
        Rule {
            attributes: self.attributes,
            equations: &self.entries[..self.n],
        }
    }
    fn bytes(&self, version: Version, table: Table) -> Result<usize> {
        match version {
            Version::V4_11 => self.rule().bytes(table),
            Version::V5_5 => v5::Rule::from(self.rule()).bytes(table),
        }
        .map_err(wire)
    }
    fn encode(&self, version: Version, table: Table, dst: &mut [u8]) -> Result<usize> {
        match version {
            Version::V4_11 => self.rule().encode(table, dst),
            Version::V5_5 => v5::Rule::from(self.rule()).encode(table, dst),
        }
        .map_err(wire)
    }
}
impl<M: Mmio, S: Mmio> Controller<'_, M, S> {
    /// Check every rule, list, selector and count before any DMA publication.
    pub fn filters<'a>(&self, request: Install<'a>, policy: Policy) -> Result<Plan<'a>> {
        let pipe = self.config.pipe(policy.source)?;
        if !pipe.local()?.transmit()
            || !pipe.filter
            || request
                .source
                .is_some_and(|v| v != u32::from(policy.source))
        {
            return Err(Invalid::Target.into());
        }
        Plan::check(
            request,
            policy,
            self.version,
            self.config.layout.modem_routes,
        )
    }
}
impl<'a> Plan<'a> {
    fn compile(&self, index: usize, v: &spec::Rule) -> Result<Compiled> {
        let action = self.policy.encoding.action(v.action)?;
        let route = v.route.unwrap_or(0);
        if route >= u32::from(self.routes) || v.mux.is_some_and(|m| m > 255) {
            return Err(Invalid::Target.into());
        }
        let legacy = matches!(self.request.list, spec::List::Legacy(_));
        if legacy && v.hashed {
            return Err(Invalid::Message.into());
        }
        let id = if legacy {
            u32::from(self.policy.first_legacy_id) + index as u32
        } else {
            v.id
        };
        if id >= u32::from(MISS) {
            return Err(Invalid::Table.into());
        }
        let priority = self
            .policy
            .priority
            .checked_add(index as u16)
            .ok_or(Invalid::Table)?;
        let attributes = Attributes {
            id: id as u16,
            priority,
            retain: true,
            counter: 0,
            target: Target::Filter(Filter {
                action,
                route: route as u8,
                pdn: 0,
                metadata: false,
            }),
        };
        let mut result = Compiled {
            attributes,
            entries: [E::Fragment; 16],
            n: 0,
            mask: 0,
        };
        result.comparisons(&v.matches)?;
        Ok(result)
    }
    fn check(request: Install<'a>, policy: Policy, version: Version, routes: u8) -> Result<Self> {
        let count = request.list.len();
        let limit = match (request.list, request.extended) {
            (spec::List::Legacy(_), true) => return Err(Invalid::Message.into()),
            (spec::List::Extended(_), true) => 128,
            _ => 64,
        };
        if count > limit {
            return Err(Invalid::Capacity.into());
        }
        for (values, max) in [
            (request.xlat, if request.extended { 128 } else { 64 }),
            (request.firewall, 64),
        ] {
            if let Some(v) = values
                && (v.len() > max || v.len() > count || v.iter().any(|i| i as usize >= count))
            {
                return Err(Invalid::Message.into());
            }
        }
        let mut plan = Self {
            request,
            policy,
            version,
            routes,
            sizes: [8; 4],
            counts: [0; 2],
        };
        let mut seen = [[0u32; 32]; 2];
        for (index, v) in request.list.iter().enumerate() {
            let eq = plan.compile(index, &v)?;
            let present = policy.encoding.families(v.family)?;
            for (family, ip) in [Ip::V4, Ip::V6].into_iter().enumerate() {
                if !present[family] {
                    continue;
                }
                let id = usize::from(eq.attributes.id);
                let bit = 1 << (id & 31);
                let mask = &mut seen[family][id / 32];
                if *mask & bit != 0 {
                    return Err(Invalid::Table.into());
                }
                *mask |= bit;
                let bank = Bank {
                    ip,
                    hashed: v.hashed,
                };
                plan.sizes[bank.index()] += eq.bytes(version, Table::Filter(ip))?;
                plan.counts[family] += 1;
            }
        }
        if request.ipv4.is_some_and(|v| v != plan.counts[0])
            || request.ipv6.is_some_and(|v| v != plan.counts[1])
        {
            return Err(Invalid::Message.into());
        }
        Ok(plan)
    }
    /// Number of original rules, including a dual-stack rule only once.
    pub const fn len(&self) -> usize {
        self.request.list.len()
    }
    /// No new rules. Withdraw all four pointers.
    pub const fn is_empty(&self) -> bool {
        self.request.list.is_empty()
    }
    /// Inspect the user's selectors before accepting an installation.
    pub fn selection(&self, index: usize) -> Option<Selection> {
        let includes =
            |list: Option<Words<'_>>| list.is_some_and(|v| v.iter().any(|k| k as usize == index));
        Some(Selection {
            rule: self.request.list.get(index)?,
            translated: includes(self.request.xlat),
            firewall: includes(self.request.firewall),
        })
    }
    /// Pointer to replace or withdraw.
    pub const fn key(&self, bank: Bank) -> Key {
        Key {
            table: Table::Filter(bank.ip),
            index: self.policy.source,
            hashed: bank.hashed,
        }
    }
    /// Exact encoded length, including the eight-byte terminator. An empty
    /// bank has length eight and may use the permanent empty list.
    pub const fn bytes(&self, bank: Bank) -> usize {
        self.sizes[bank.index()]
    }
    /// Publish one validated image to a caller-owned aligned allocation.
    /// The hardware pointer remains unchanged until explicit installation.
    pub fn build<D: DmaBuffer>(
        &self,
        bank: Bank,
        scratch: &mut [u8],
        buffer: D,
    ) -> Result<List<D>> {
        let table = self.key(bank).table;
        let dst = scratch
            .get_mut(..self.bytes(bank))
            .ok_or(Invalid::Capacity)?;
        let mut n = 0;
        for (index, v) in self.request.list.iter().enumerate() {
            if v.hashed == bank.hashed && self.policy.encoding.families(v.family)?[bank.index() / 2]
            {
                let eq = self.compile(index, &v)?;
                n += eq.encode(self.version, table, &mut dst[n..])?;
            }
        }
        dst[n..].fill(0);
        List::publish(self.version, table, dst, buffer)
    }
    /// Build a success receipt after validation. Only legacy commands use
    /// the handle and index arrays. Other commands only use the ID array.
    /// The caller may defer sending until all hardware operations succeed.
    pub fn receipt<'b>(
        &self,
        ids: &'b mut [u32],
        handles: &'b mut [spec::Handle],
        indices: &'b mut [spec::Index],
    ) -> Result<Receipt<'b>> {
        let mut response = spec::Response {
            status: Status::OK,
            handles: None,
            ids: None,
        };
        let mut notification = Installed::new(u32::from(self.policy.source));
        notification.ipv4 = Some(self.counts[0]);
        notification.ipv6 = Some(self.counts[1]);
        if matches!(self.request.list, spec::List::Legacy(_)) {
            let handles = handles.get_mut(..self.len()).ok_or(Invalid::Capacity)?;
            let indices = indices.get_mut(..self.len()).ok_or(Invalid::Capacity)?;
            for (i, v) in self.request.list.iter().enumerate() {
                let handle = u32::from(self.policy.first_legacy_id) + i as u32;
                handles[i] = spec::Handle { id: v.id, handle };
                indices[i] = spec::Index {
                    handle,
                    index: i as u32,
                };
            }
            response.handles = Some(spec::Handles::new(handles));
            notification.indices = spec::Indices::new(indices);
        } else {
            let ids = ids.get_mut(..self.len()).ok_or(Invalid::Capacity)?;
            for (id, v) in ids.iter_mut().zip(self.request.list.iter()) {
                *id = v.id;
            }
            response.ids = Some(Words::new(ids));
            if self.request.extended {
                notification.extended = response.ids;
            } else {
                notification.ids = response.ids;
            }
        }
        Ok(Receipt {
            response,
            notification,
        })
    }
}

#[cfg(kani)]
#[kani::proof]
fn distinct_service_enumerations() {
    let raw: u32 = kani::any();
    let d = Encoding::Downstream;
    let q = Encoding::Qmi;
    assert_eq!(q.families(raw).is_ok(), (1..=3).contains(&raw));
    assert_eq!(d.families(raw).is_ok(), raw <= 1);
    if raw == 1 {
        assert_eq!(q.families(raw).unwrap(), [true, false]);
        assert_eq!(d.families(raw).unwrap(), [false, true]);
    }
    if let Ok(action) = d.action(raw) {
        assert_eq!(action as u32, raw);
    }
    if let Ok(action) = q.action(raw) {
        match action {
            Action::Route => assert_eq!(raw, 3),
            Action::Exception => assert_eq!(raw, 4),
            _ => assert_eq!(action as u32, raw),
        }
    }
    assert_eq!(q.action(raw).is_ok(), (1..=4).contains(&raw));
    assert_eq!(d.action(raw).is_ok(), raw <= 3);
}
#[cfg(kani)]
#[kani::proof]
#[kani::unwind(5)]
fn wide_mask_order() {
    let bytes: [u8; 16] = kani::any();
    let i: usize = kani::any();
    kani::assume(i < 16);
    let words = wide(bytes);
    let selected = words[3 - i / 4].to_le_bytes();
    assert_eq!(selected[i % 4], bytes[i]);
}
