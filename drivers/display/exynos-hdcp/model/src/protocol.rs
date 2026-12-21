//! Independent decoding and stage machine for the synthetic application.
use crate::{Command, ModelConfig, Operation as Op, Version};
fn get(buf: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([buf[at], buf[at + 1], buf[at + 2], buf[at + 3]])
}
pub(crate) fn put(buf: &mut [u8], at: usize, v: u32) {
    buf[at..at + 4].copy_from_slice(&v.to_le_bytes());
}
pub(crate) fn decode(packet: &[u8]) -> Option<Command> {
    let header = packet.get(..8)?;
    let op = match (get(header, 0), get(header, 4), packet.len()) {
        (1, 0, 1032) => {
            let ops = [
                Op::Transmitter,
                Op::Certificate,
                Op::Fresh,
                Op::VerifyH,
                Op::Challenge,
                Op::VerifyL,
                Op::Vector,
                Op::Session,
                Op::Pair,
                Op::Lookup,
                Op::Receivers,
                Op::Streams,
                Op::VerifyM,
                Op::Selectors,
                Op::VerifyR,
                Op::VerifyV,
            ];
            Command::Protocol(*ops.get(get(packet, 8) as usize)?)
        }
        (2, 0, 8) => Command::Set(None),
        (2, 1, 8) => Command::Set(Some(Version::V13)),
        (2, 5, 8) => Command::Set(Some(Version::V22)),
        (3, 0, 8) => Command::Get,
        (7, x @ 0..=1, 8) => Command::Connect(x != 0),
        (8, 0, 8) => Command::Demand,
        _ => return None,
    };
    Some(op)
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    Idle,
    Need(Op),
    Exchange,
    Verified(Version),
}
pub(crate) struct Service {
    pub(crate) connected: bool,
    pub(crate) encryption: Option<Version>,
    step: Step,
    repeater: bool,
    stored: bool,
    available: bool,
    sequence: u8,
}
impl Service {
    pub(crate) fn new(cfg: ModelConfig) -> Self {
        Self {
            connected: false,
            encryption: cfg.previous,
            step: Step::Idle,
            repeater: false,
            stored: false,
            available: cfg.stored,
            sequence: 0,
        }
    }
    pub(crate) fn execute(&mut self, cmd: Command, demand: u32, body: &mut [u8]) -> Option<u32> {
        match cmd {
            Command::Connect(on) => {
                if !on && self.encryption.is_some() {
                    return None;
                }
                self.connected = on;
                self.step = Step::Idle;
            }
            Command::Get => {
                return Some(match self.encryption {
                    None => 0,
                    Some(Version::V13) => 1,
                    Some(Version::V22) => 5,
                });
            }
            Command::Set(None) => {
                self.encryption = None;
                self.step = Step::Idle;
            }
            _ if !self.connected => return None,
            Command::Demand => return Some(demand),
            Command::Set(Some(v)) => {
                if self.step != Step::Verified(v) || demand > 5 || v == Version::V13 && demand >= 2
                {
                    return None;
                }
                self.encryption = Some(v);
            }
            Command::Protocol(op) => self.protocol(op, body)?,
        }
        Some(0)
    }
    fn permitted(&self, op: Op) -> bool {
        match (self.step, op) {
            (_, Op::Transmitter | Op::Selectors) => self.encryption.is_none(),
            (Step::Exchange, Op::Fresh | Op::Lookup) | (Step::Need(Op::VerifyL), Op::Challenge) => {
                true
            }
            (Step::Verified(Version::V22), Op::Receivers) => self.repeater,
            (Step::Need(next), _) => next == op,
            _ => false,
        }
    }
    fn protocol(&mut self, op: Op, b: &mut [u8]) -> Option<()> {
        if !self.permitted(op) {
            return None;
        }
        let end = match op {
            Op::Transmitter | Op::Fresh => 12,
            Op::Certificate => 541,
            Op::VerifyH | Op::VerifyL => 40,
            Op::Challenge | Op::Vector => 8,
            Op::Session => 28,
            Op::Pair => 20,
            Op::Lookup => 4,
            Op::Receivers => 25 + usize::from(u16::from_be_bytes([b[4], b[5]]) >> 4 & 31) * 5,
            Op::Streams | Op::VerifyR => 6,
            Op::VerifyM | Op::Selectors => 36,
            Op::VerifyV => 665,
        };
        if b[end..].iter().any(|&x| x != 0) {
            return None;
        }
        self.step = match op {
            Op::Transmitter if get(b, 4) == 8 && get(b, 8) == 1 => {
                b[12..20].fill(0x11);
                b[20] = 2;
                self.stored = false;
                Step::Need(Op::Certificate)
            }
            Op::Certificate
                if get(b, 4) == 522
                    && b[8..530] == [0x51; 522]
                    && b[530..538] == [0x52; 8]
                    && b[538..540] == [2, 0]
                    && matches!(b[540], 2 | 3) =>
            {
                self.repeater = b[540] == 3;
                Step::Exchange
            }
            Op::Lookup if self.available => {
                b[4..20].fill(0x13);
                b[20..36].fill(0x14);
                b[36] = 1;
                self.stored = true;
                Step::Need(Op::VerifyH)
            }
            Op::Lookup => Step::Exchange,
            Op::Fresh if get(b, 4) == 1 && get(b, 8) == 128 => {
                b[12..140].fill(0x12);
                Step::Need(Op::VerifyH)
            }
            Op::VerifyH if get(b, 4) == 32 && b[8..40] == [0x53; 32] => {
                Step::Need(if self.stored { Op::Challenge } else { Op::Pair })
            }
            Op::Pair if b[4..20] == [0x54; 16] => {
                self.available = true;
                Step::Need(Op::Challenge)
            }
            Op::Challenge if get(b, 4) == 8 => {
                self.sequence = self.sequence.wrapping_add(1);
                b[8..16].fill(self.sequence);
                Step::Need(Op::VerifyL)
            }
            Op::VerifyL if get(b, 4) == 32 && b[8..40] == [0x55; 32] => Step::Need(Op::Vector),
            Op::Vector if get(b, 4) == 8 => {
                b[8..16].fill(0x16);
                Step::Need(Op::Session)
            }
            Op::Session if get(b, 4) == 1 && b[8..24] == [0; 16] && get(b, 24) == 16 => {
                b[8..24].fill(0x17);
                if self.repeater {
                    Step::Need(Op::Receivers)
                } else {
                    Step::Verified(Version::V22)
                }
            }
            _ => self.later(op, b, end)?,
        };
        Some(())
    }
    fn later(&mut self, op: Op, b: &mut [u8], end: usize) -> Option<Step> {
        match op {
            Op::Receivers
                if b[5].trailing_zeros() >= 4
                    && b[6..9] == [0, 0, 1]
                    && b[9..25] == [0x56; 16]
                    && b[25..end].iter().all(|&v| v == 0x57) =>
            {
                b[185..201].fill(0x18);
                Some(Step::Need(Op::Streams))
            }
            Op::Streams if b[4..6] == [1, 0] => {
                b[69..76].copy_from_slice(&[0, 0, 2, 0, 1, 0, 0]);
                Some(Step::Need(Op::VerifyM))
            }
            Op::VerifyM if b[4..36] == [0x58; 32] => Some(Step::Verified(Version::V22)),
            Op::Selectors
                if get(b, 4) == 0
                    && b[8..13] == [0xaa; 5]
                    && b[13..32] == [0; 19]
                    && matches!(get(b, 32), 0 | 2) =>
            {
                self.repeater = b[32] == 2;
                b[16..24].fill(0x21);
                b[24..29].fill(0x55);
                Some(Step::Need(Op::VerifyR))
            }
            Op::VerifyR if b[4..6] == [0x61, 0x62] => Some(if self.repeater {
                Step::Need(Op::VerifyV)
            } else {
                Step::Verified(Version::V13)
            }),
            Op::VerifyV => {
                let n = usize::from(b[8] & 0x7f) * 5;
                if get(b, 4) as usize != n
                    || b[8] & 0x80 != 0
                    || b[9] & 8 != 0
                    || b[10..10 + n].iter().any(|&v| v != 0x5a)
                    || b[10 + n..645].iter().any(|&v| v != 0)
                    || b[645..665] != [0x63; 20]
                {
                    return None;
                }
                Some(Step::Verified(Version::V13))
            }
            _ => None,
        }
    }
}
