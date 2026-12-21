//! NCI command scripting and simulated connection flow control.
use crate::St21;
use nci::{Packet, Tag, op};
use std::collections::BTreeMap;

/// One expected complete command and packets to publish in response.
/// Use only synthetic messages. Both the script and the target record
/// full payloads.
pub struct Script {
    opcode: u16,
    payload: Vec<u8>,
    output: Vec<(Tag, bool, Vec<u8>)>,
}
impl Script {
    /// Match an assembled command byte for byte.
    pub fn expect(opcode: u16, payload: &[u8]) -> Self {
        Self {
            opcode,
            payload: payload.to_vec(),
            output: vec![],
        }
    }
    /// Add an incoming packet.
    #[must_use]
    pub fn packet(mut self, tag: Tag, more: bool, bytes: &[u8]) -> Self {
        self.output.push((tag, more, bytes.to_vec()));
        self
    }
    /// Complete response using the expected opcode.
    #[must_use]
    pub fn reply(self, bytes: &[u8]) -> Self {
        let code = self.opcode;
        self.packet(Tag::Response(code), false, bytes)
    }
    /// Unfragmented notification.
    #[must_use]
    pub fn notify(self, code: u16, bytes: &[u8]) -> Self {
        self.packet(Tag::Notification(code), false, bytes)
    }
}

struct Input {
    limit: u8,
    credits: Option<u8>,
    refund: bool,
    received: Vec<u8>,
}
/// Counters and packet limits at the device side.
#[derive(Default)]
pub(super) struct Inputs(BTreeMap<u8, Input>);
impl St21 {
    /// Set the control payload limit returned by CORE_INIT.
    pub fn max_control(&mut self, n: u8) {
        self.limit = n;
    }
    /// Advertise NCI 2 HCI support and open static connection 1.
    pub fn hci(&mut self, limit: u8, credits: u8, refund: bool) {
        self.hci = Some([limit, credits]);
        self.connection(1, limit, credits, refund);
    }
    /// Open an endpoint. Enable automatic credit returns to drive
    /// transmit-fragment tests. Unconfigured IDs remain raw.
    pub fn connection(&mut self, id: u8, limit: u8, credits: u8, refund: bool) {
        self.inputs.0.insert(
            id,
            Input {
                limit,
                credits: (credits != 255).then_some(credits),
                refund,
                received: vec![],
            },
        );
    }
    /// Grant credits and queue CORE_CONN_CREDITS_NTF.
    pub fn grant(&mut self, id: u8, count: u8) {
        if let Some(input) = self.inputs.0.get_mut(&id)
            && let Some(credits) = input.credits.as_mut()
        {
            *credits = credits.checked_add(count).unwrap();
        }
        self.queue(Tag::Notification(op::CREDITS), &[1, id, count]);
    }
    /// Queue a complete activation and configure the host RF channel.
    pub fn activate(&mut self, id: u8, limit: u8, credits: u8, refund: bool) {
        self.connection(0, limit, credits, refund);
        self.queue(
            Tag::Notification(op::ACTIVATED),
            &[id, 2, 4, 0, limit, credits, 5, 0, 0, 0, 1, 0x20, 0, 0, 0, 0],
        );
    }
    /// Schedule an expected command. Once armed, the script takes
    /// precedence over built-in replies. An unexpected request fails.
    pub fn script(&mut self, script: Script) {
        self.scripts.push_back(script);
    }
    /// Number of remaining command expectations.
    pub fn remaining(&self) -> usize {
        self.scripts.len()
    }
    /// Queue a packet with explicit fragmentation.
    pub fn fragment(&mut self, tag: Tag, more: bool, bytes: &[u8]) {
        self.rx
            .extend(core::iter::repeat_n(126, usize::from(self.cfg.idle)));
        self.rx.extend(tag.header(more, bytes.len()).unwrap());
        self.rx.extend(bytes);
    }
    fn data(&mut self, id: u8, p: Packet<'_>) {
        let Some(input) = self.inputs.0.get_mut(&id) else {
            return;
        };
        if input.credits == Some(0) || p.payload.len() > usize::from(input.limit) {
            self.invalid += 1;
            self.queue(Tag::Notification(op::INTERFACE_ERROR), &[3, id]);
            return;
        }
        if let Some(c) = input.credits.as_mut() {
            *c -= 1;
        }
        input.received.extend(p.payload);
        if !p.more {
            self.data.push((id, core::mem::take(&mut input.received)));
        }
        if input.refund && input.credits.is_some() {
            self.grant(id, 1);
        }
    }
    pub(super) fn execute(&mut self, data: &[u8]) {
        let Ok(p) = Packet::parse(data) else {
            self.invalid += 1;
            return;
        };
        let code = match p.tag {
            Tag::Command(code) => code,
            Tag::Data(id) => return self.data(id, p),
            _ => {
                self.invalid += 1;
                return;
            }
        };
        if p.payload.len() > usize::from(self.limit) && !matches!(code, op::RESET | op::INIT) {
            self.invalid += 1;
            self.queue(Tag::Response(code), &[10]);
            return;
        }
        let (key, mut bytes) = self.partial.take().unwrap_or((code, vec![]));
        if key != code {
            self.invalid += 1;
            self.queue(Tag::Response(code), &[5]);
            return;
        }
        bytes.extend(p.payload);
        if p.more {
            self.partial = Some((code, bytes));
            return;
        }
        if let Some(script) = self.scripts.pop_front() {
            if script.opcode == code && script.payload == bytes {
                for (tag, more, frame) in script.output {
                    self.fragment(tag, more, &frame);
                }
            } else {
                self.invalid += 1;
                self.queue(Tag::Response(code), &[5]);
            }
        } else {
            self.respond(code, &bytes);
        }
        self.commands.push((code, bytes));
    }
}
