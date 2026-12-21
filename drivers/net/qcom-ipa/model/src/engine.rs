//! Simulated immediate commands, receive delivery and basic classifier.
use crate::Model;
use hw::{BusAddr, ByteSource, Reg};
use ipa::{
    Command, Ip, Table,
    command::{self, Bank, Location, Region, Update},
    rule::{self, Action, Attributes, Equation, Pointer, Target},
    status::{Mask, Packet, Rules, Summary},
};
use qcom_gsi_model::Transmission;
use qcom_ipa::regs::{
    Causes, ENDP_INIT_HDR, ENDP_INIT_HDR_EXT, ENDP_INIT_HDR_METADATA, ENDP_INIT_MODE, ENDP_STATUS,
    STRIDE,
};
use sim::Ctx;
/// Outgoing data with no attached AP receiver.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Output {
    /// Source endpoint number.
    pub source: u8,
    /// Destination if the command or route selected one.
    pub destination: Option<u8>,
    /// Packet bytes.
    pub bytes: Vec<u8>,
}
/// Evaluated filter and route.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hit {
    /// Filter action.
    pub filter: Attributes,
    /// Route action.
    pub route: Attributes,
}
impl Hit {
    fn destination(self) -> Option<u8> {
        if let Target::Route(r) = self.route.target {
            Some(r.destination)
        } else {
            None
        }
    }
}
impl Model {
    fn copy(&mut self, cx: &mut Ctx, r: Region, read: bool, clear: bool) {
        if r == Region::EMPTY {
            return;
        }
        let at = usize::from(r.local);
        let Some(data) = self.sram.get_mut(at..at + usize::from(r.size)) else {
            self.violations.push("immediate command exceeds local SRAM");
            self.raise(Causes::PROCESS);
            return;
        };
        if read {
            cx.write(r.system, data);
            if clear {
                data.fill(0);
            }
        } else {
            cx.read(r.system, data);
        }
    }
    fn update(&mut self, cx: &mut Ctx, u: Update) {
        let bank = self
            .commands
            .iter()
            .rev()
            .find_map(|cmd| match (cmd, u.bank) {
                (Command::Nat(n), bank) if n.rules.table == u.table => match bank {
                    Bank::Nat => Some(n.rules.base),
                    Bank::NatExtra => Some(n.rules.extra),
                    Bank::Index => Some(n.index),
                    Bank::IndexExtra => Some(n.extra),
                    _ => None,
                },
                (Command::Track(t), Bank::Track) if t.table == u.table => Some(t.base),
                (Command::Track(t), Bank::TrackExtra) if t.table == u.table => Some(t.extra),
                _ => None,
            });
        let bytes = u.data.to_le_bytes();
        if let Some(Location { address, shared }) = bank
            && let Some(at) = address.checked_add(u64::from(u.offset))
        {
            if !shared {
                cx.write(BusAddr(at), &bytes);
                return;
            }
            if let Ok(pos) = usize::try_from(at)
                && let Some(b) = self.sram.get_mut(pos..).and_then(|s| s.get_mut(..2))
            {
                b.copy_from_slice(&bytes);
                return;
            }
        }
        self.violations.push("invalid NAT address");
        self.raise(Causes::PROCESS);
    }
    fn command_dma(&mut self, cx: &mut Ctx, cmd: Command) {
        match cmd {
            Command::Table(t) => {
                self.copy(cx, t.hash, false, false);
                self.copy(cx, t.plain, false, false);
            }
            Command::LocalHeader(r) => self.copy(cx, r, false, false),
            Command::Memory(d) => self.copy(cx, d.region, d.read, d.clear),
            Command::Register(w) if w.mask != 0 => {
                let r = Reg::new(w.offset as usize);
                if r.offset / 4 < self.registers.len() {
                    let value = (self.get(r) & !w.mask) | (w.value & w.mask);
                    self.write(cx, r, value);
                } else {
                    self.violations.push("immediate register out of bounds");
                    self.raise(Causes::PROCESS);
                }
            }
            Command::Update(u) => self.update(cx, u),
            _ => {}
        }
        self.commands.push(cmd);
    }
    pub(super) fn consume(&mut self, cx: &mut Ctx, t: Transmission) {
        let Some(id) = self.mapping.iter().position(|&v| v == Some(t.channel)) else {
            self.violations.push("unbound channel");
            return;
        };
        let mode = self.get(ENDP_INIT_MODE.at(id, STRIDE));
        let mut dest = (mode & 7 == 3).then_some(((mode >> 4) & 31) as u8);
        let mut tag = None;
        for desc in t.parts.iter().filter(|d| d.kind == 3) {
            let Some(n) = command::size(desc.parameter) else {
                self.violations.push("unknown command");
                self.raise(Causes::PROCESS);
                return;
            };
            let mut bytes = [0; command::MAX];
            cx.read(desc.address, &mut bytes[..n]);
            let Ok(cmd) = Command::decode(desc.parameter, &bytes[..n]) else {
                self.violations.push("malformed command");
                self.raise(Causes::PROCESS);
                return;
            };
            if let Command::Packet(target) = cmd {
                dest = Some(target);
            }
            if let Command::Tag(v) = cmd {
                tag = Some(v);
            }
            self.command_dma(cx, cmd);
        }
        if t.packet.is_empty() || tag.is_some() && self.lose_tag {
            return;
        }
        let src = id as u8;
        let hit = if dest.is_none() {
            self.classify(cx, src, &t.packet)
        } else {
            None
        };
        dest = dest.or_else(|| hit.and_then(Hit::destination));
        if let Some(dst) = dest
            && self.receive(cx, src, dst, &t.packet, tag, hit)
        {
            return;
        }
        self.output.push_back(Output {
            source: src,
            destination: dest,
            bytes: t.packet,
        });
    }
    /// Inject arbitrary raw DMA data, including aggregates or malformed statuses.
    pub fn raw(&mut self, cx: &mut Ctx, destination: u8, bytes: &[u8]) -> bool {
        self.mapping
            .get(usize::from(destination))
            .copied()
            .flatten()
            .is_some_and(|channel| {
                let ch = qcom_gsi::regs::CH_C_CNTXT_0.at(usize::from(channel), 128);
                if self.gsi.get(ch) >> 20 & 15 == 3 {
                    self.activity(1 << destination, 0);
                    return false;
                }
                self.gsi.deliver(cx, channel, 0, bytes, 0)
            })
    }
    /// Deliver one packet using the configured status and alignment controls.
    pub fn receive(
        &mut self,
        cx: &mut Ctx,
        src: u8,
        dst: u8,
        payload: &[u8],
        tag: Option<u64>,
        hit: Option<Hit>,
    ) -> bool {
        if dst >= 32 || src >= 32 || payload.len() > usize::from(u16::MAX) {
            return false;
        }
        let id = usize::from(dst);
        if self.get(ENDP_STATUS.at(id, STRIDE)) & 1 == 0 {
            return self.raw(cx, dst, payload);
        }
        let align = 1 << ((self.get(ENDP_INIT_HDR_EXT.at(id, STRIDE)) >> 10) & 15);
        let Ok(mut status) = Packet::new(src, dst, payload.len() as u16, tag) else {
            return false;
        };
        if let Some(h) = hit {
            status.summary = status.summary.with(
                Summary::MASK,
                u64::from((Mask::FILTER | Mask::ROUTE | status.mask()).0),
            );
            status.rules = Rules(0)
                .with(Rules::FILTER_ID, u64::from(h.filter.id))
                .with(Rules::ROUTE_ID, u64::from(h.route.id));
        }
        let mut bytes = status.bytes().to_vec();
        bytes.extend_from_slice(payload);
        bytes.resize(32 + payload.len().next_multiple_of(align), 0);
        self.raw(cx, dst, &bytes)
    }
    /// Inspect a programmed filter or route pointer. The lookup starts at the
    /// installed hardware root and reads its current bytes from SRAM.
    pub fn pointer(&self, table: Table, hashed: bool, index: u8) -> Option<Pointer> {
        let r = self.commands.iter().rev().find_map(|cmd| {
            if let Command::Table(t) = cmd
                && t.table == table
            {
                Some(if hashed { t.hash } else { t.plain })
            } else {
                None
            }
        })?;
        let at = usize::from(r.local);
        let bytes = self.sram.get(at..at + usize::from(r.size))?;
        let off = match table {
            Table::Filter(_) => rule::filter_offset((bytes.u64_at(0) >> 1) as u32, index)?,
            Table::Route(_) => usize::from(index) * 8,
        };
        let word = bytes.get(off..off + 8)?.u64_at(0);
        Pointer::decode(word).ok()
    }
    fn lookup(&self, cx: &Ctx, table: Table, index: u8, frame: IpPacket<'_>) -> Option<Attributes> {
        let mut winner = None;
        for hashed in [false, true] {
            let Some(Pointer::System(bus)) = self.pointer(table, hashed, index) else {
                continue;
            };
            let mut list = cx.region(bus);
            while let Ok((Some(v), rest)) = rule::split(table, list) {
                if v.equations.clone().all(|eq| frame.test(eq))
                    && winner.is_none_or(|p: Attributes| v.attributes.priority < p.priority)
                {
                    winner = Some(v.attributes);
                }
                list = rest;
            }
        }
        winner
    }
    /// Classify a basic IP packet without transport offload or NAT.
    pub fn classify(&self, cx: &Ctx, source: u8, bytes: &[u8]) -> Option<Hit> {
        if source >= 32 {
            return None;
        }
        let id = usize::from(source);
        let h = self.get(ENDP_INIT_HDR.at(id, STRIDE));
        let n = ((h & 63) | ((h >> 22) & 0xc0)) as usize;
        let metadata = self.get(ENDP_INIT_HDR_METADATA.at(id, STRIDE));
        let p = IpPacket::new(bytes, n, metadata)?;
        let filter = self.lookup(cx, Table::Filter(p.ip), source, p)?;
        let Target::Filter(f) = filter.target else {
            return None;
        };
        if f.action != Action::Route {
            return None;
        }
        let route = self.lookup(cx, Table::Route(p.ip), f.route, p)?;
        Some(Hit { filter, route })
    }
}
#[derive(Clone, Copy)]
struct IpPacket<'a> {
    bytes: &'a [u8],
    start: usize,
    transport: usize,
    ip: Ip,
    protocol: u8,
    metadata: u32,
}
impl<'a> IpPacket<'a> {
    fn new(bytes: &'a [u8], start: usize, metadata: u32) -> Option<Self> {
        let h = bytes.get(start..)?;
        let (ip, len, protocol) = match h.first()? >> 4 {
            4 if h.len() >= 20 && h[0] & 15 >= 5 => (Ip::V4, usize::from(h[0] & 15) * 4, h[9]),
            6 if h.len() >= 40 => (Ip::V6, 40, h[6]),
            _ => return None,
        };
        if len > h.len() {
            return None;
        }
        Some(Self {
            bytes,
            start,
            transport: start + len,
            ip,
            protocol,
            metadata,
        })
    }
    fn field<const N: usize>(self, base: usize, offset: i8) -> Option<[u8; N]> {
        let start = base.checked_add_signed(isize::from(offset))?;
        self.bytes.get(start..)?.first_chunk::<N>().copied()
    }
    fn test(self, eq: Equation) -> bool {
        let word = |i, o| self.field(i, o).map(u32::from_be_bytes);
        let half = |i, o| self.field(i, o).map(u16::from_be_bytes);
        let t = self.transport;
        match eq {
            Equation::Protocol(v) => self.protocol == v,
            Equation::Absolute(o, m) => word(self.start, o).is_some_and(|x| x & m.mask == m.value),
            Equation::Transport(o, m) => word(t, o).is_some_and(|x| x & m.mask == m.value),
            Equation::Metadata(m) => self.metadata & m.mask == m.value,
            Equation::Exact16(o, n) => half(t, o) == Some(n),
            Equation::Exact32(o, n) => word(t, o) == Some(n),
            Equation::Range(r) => half(t, r.offset).is_some_and(|v| (r.low..=r.high).contains(&v)),
            Equation::Traffic(v) => word(self.start, 0).is_some_and(|w| (w >> 20) as u8 == v),
            Equation::Flow(v) => word(self.start, 0).is_some_and(|w| w & 0xf_ffff == v),
            Equation::Fragment => {
                self.ip == Ip::V4 && half(self.start, 6).is_some_and(|v| v & 0x3fff != 0)
            }
            Equation::PureAck => {
                self.protocol == 6
                    && self.bytes.get(t + 13) == Some(&16)
                    && self
                        .bytes
                        .get(t + 12)
                        .is_some_and(|v| t + usize::from(v >> 4) * 4 == self.bytes.len())
            }
            Equation::Wide(w) => self.field::<16>(self.start, w.offset).is_some_and(|bytes| {
                bytes
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .enumerate()
                    .all(|(i, &slice)| u32::from_be_bytes(slice) & w.mask[i] == w.value[i])
            }),
        }
    }
}
