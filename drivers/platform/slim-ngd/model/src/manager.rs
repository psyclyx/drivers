//! DSP-side interpretation of core register transactions and channel
//! protocol. Decode fields in wire order independently of the host.
use crate::{Fault, Model};

pub(crate) enum Response {
    Silent,
    Packet(Frame),
}

use slim_ngd::{Dialect, Frame, wire};
use slimbus::{
    Access, Action, Aux, Command, Data, Element, Elemental, Flow, Format, Logical, Operation, Port,
    Schedule, Space, Timing, schedule,
};

impl Model {
    pub(crate) fn respond(&mut self, f: Frame) -> Option<Response> {
        let dst = f.destination()?;
        let data = f.payload();
        match (f.kind(), f.code(), dst) {
            (6, 1, 0xff) if data == [0xd9, 0xc5, 1, 1] => {
                self.assigned = true;
                Some(Response::Silent)
            }
            (2, 0x0d, 0xff) if data.len() == 7 => {
                let ea = Elemental(data[1..].try_into().ok()?);
                let addr = self.bus.lookup(ea).ok()?;
                let mut reply = [0; 8];
                reply[0] = data[0];
                if let Some(la) = addr {
                    reply[1..7].copy_from_slice(&ea.0);
                    reply[7] = la.get();
                }
                self.reply(6, 0x0e, &reply)
            }
            (2, code, 0xff) => self.management(code, data),
            (0, code, la) => {
                self.access(Logical::new(la).ok()?, Operation::decode(code).ok()?, data)
            }
            (2, 0, la) => self.repeat(Logical::new(la).ok()?, data),
            _ => None,
        }
    }
    fn reply(&self, kind: u8, code: u8, data: &[u8]) -> Option<Response> {
        Frame::new(kind, code, Some(self.config.local), data)
            .ok()
            .map(Response::Packet)
    }
    fn repeat(&mut self, la: Logical, bytes: &[u8]) -> Option<Response> {
        let (&[lo, hi], data) = bytes.split_first_chunk::<2>()?;
        let el = Element::decode(u16::from_le_bytes([lo, hi])).ok()?;
        if el.bytes() != data.len() {
            return None;
        }
        self.repeated.push((la, el.offset(), data.to_vec()));
        for byte in data {
            let a = Access::write(Space::Value, el.offset(), core::slice::from_ref(byte)).ok()?;
            self.bus.request(la, a).ok()?;
        }
        Some(Response::Silent)
    }
    fn access(&mut self, la: Logical, op: Operation, data: &[u8]) -> Option<Response> {
        let (tid, bytes) = if op.reply().is_some() {
            let (&id, bytes) = data.split_first()?;
            (id, bytes)
        } else {
            (0, data)
        };
        let (&[lo, hi], data) = bytes.split_first_chunk::<2>()?;
        let el = Element::decode(u16::from_le_bytes([lo, hi])).ok()?;
        let count = el.bytes();
        if data.len() != if op.writes() { count } else { 0 } {
            return None;
        }
        let mut out = [0; 17];
        out[0] = tid;
        let dest = &mut out[1..=count];
        let access = match (op.writes(), op.reply()) {
            (true, Some(_)) => Access::exchange(op.space(), el.offset(), data, dest),
            (true, None) => Access::write(op.space(), el.offset(), data),
            (false, _) => Access::read(op.space(), el.offset(), dest),
        }
        .ok()?;
        self.bus.request(la, access).ok()?;
        if let Some(mc) = op.reply() {
            self.reply(0, mc, &out[..=count])
        } else {
            Some(Response::Silent)
        }
    }
    fn find_owner(&self, packed: u8) -> Option<Logical> {
        let mut candidates = (0..255u8)
            .filter(|la| la & 31 == packed & 31)
            .filter_map(|la| Logical::new(la).ok())
            .filter(|&la| self.bus.device(la).is_some());
        let owner = candidates.next()?;
        if candidates.next().is_some() {
            return None;
        }
        Some(owner)
    }
    fn direction(&self, owner: Logical, channel: u8) -> Flow {
        (0..32)
            .find_map(|n| {
                self.bus
                    .port(owner, n)
                    .and_then(|(f, ch)| (ch == channel).then_some(f))
            })
            .unwrap_or(Flow::Sink)
    }
    fn definition<'a>(&self, code: u8, data: &'a [u8]) -> Option<(u8, Command<'a>)> {
        let (&[la, bits, protocol, presence, tid], channels) = data.split_first_chunk::<5>()?;
        let sps = self.config.dialect == Dialect::Sps;
        let owner = if sps {
            self.find_owner(la)?
        } else {
            Logical::new(la).ok()?
        };
        let flow = self.direction(owner, *channels.first()?);
        let data = match if sps { la >> 5 } else { 0 } {
            0 => Data::Undefined,
            1 => Data::Lpcm,
            2 => Data::Iec61937,
            3 => Data::PackedPdm,
            _ => return None,
        };
        let aux = match bits >> 6 {
            0 => Aux::None,
            1 => Aux::Iec60958,
            _ => return None,
        };
        let timing = match (sps, protocol & 15) {
            (_, 0) => Timing::HardIso,
            (true, 2) | (false, 1) => Timing::Pushed,
            (true, 3) | (false, 2) => Timing::Pulled,
            _ => return None,
        };
        if (presence & 0x80 != 0) != (sps || timing == Timing::HardIso) {
            return None;
        }
        let rate = *schedule::RATES.get(usize::from(presence & 0x7f))?;
        let fmt = Format {
            rate,
            bits: (bits & 31) * 4,
            data,
            aux,
            timing,
        };
        let schedule = Schedule::new(self.config.framer, flow, fmt).ok()?;
        if schedule.exponent() != protocol >> 4 || (schedule.coefficient() == 3) != (bits & 32 != 0)
        {
            return None;
        }
        Some((
            tid,
            Command::Define {
                owner,
                channels,
                schedule,
                activate: code == 0x21,
            },
        ))
    }
    fn management(&mut self, code: u8, data: &[u8]) -> Option<Response> {
        let (tid, c) = match (code, data) {
            (0x20 | 0x21, _) => self.definition(code, data)?,
            (0x23, &[la, tid, ref channels @ ..]) => {
                let owner = self.find_owner(la)?;
                let action = match la >> 6 {
                    0 => Action::Activate,
                    1 => Action::Suspend,
                    2 => Action::Remove,
                    _ => return None,
                };
                (
                    tid,
                    Command::Manage {
                        owner,
                        channels,
                        action,
                    },
                )
            }
            (0x24, &[tid, la]) => (
                tid,
                Command::Reconfigure {
                    owner: Logical::new(la).ok()?,
                },
            ),
            (0x28, &[la, high, tid]) => {
                let slots = u16::from(high) * 8 + u16::from(la >> 5);
                (
                    tid,
                    Command::Reserve {
                        owner: self.find_owner(la)?,
                        slots,
                    },
                )
            }
            (0x2c | 0x2d, &[la, number, channel, tid]) => {
                let device = Logical::new(la).ok()?;
                let flow = if code == 0x2c {
                    Flow::Source
                } else {
                    Flow::Sink
                };
                (
                    tid,
                    Command::Connect {
                        port: Port {
                            device,
                            number,
                            flow,
                        },
                        channel,
                    },
                )
            }
            (0x2e, &[la, number, tid]) => {
                let device = Logical::new(la).ok()?;
                let flow = self.bus.port(device, number).map_or(Flow::Sink, |x| x.0);
                (
                    tid,
                    Command::Disconnect {
                        port: Port {
                            device,
                            number,
                            flow,
                        },
                    },
                )
            }
            _ => return None,
        };
        let status = if let Some(Fault::Manager(status)) = self.fault {
            self.fault = None;
            status & !0x20
        } else if self.bus.change(c).is_ok() {
            0x20
        } else {
            1
        };
        self.reply(6, wire::ACK, &[tid, status])
    }
}
