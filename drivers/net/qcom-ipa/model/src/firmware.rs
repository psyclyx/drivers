//! Simulated 0x2000 AP command mailbox and event engine.
use crate::{Model, RESERVED};
use hw::{BusAddr, ByteSource};
use qcom_ipa::{
    monitor::{BYTES, SCRATCH},
    regs::{Causes, uc},
    uc::Request,
};
use sim::Ctx;
use std::collections::VecDeque;
/// Independent firmware responses and error injection.
#[derive(Debug)]
pub struct Firmware {
    /// Absolute shared control area, including the reservation.
    pub control: usize,
    /// Capture requests without responding.
    pub hold: bool,
    /// Scripted command statuses.
    pub status: VecDeque<u8>,
    /// Next return data.
    pub data: u16,
    /// Commands in arrival order.
    pub requests: Vec<Request>,
    /// Last sampling command memory.
    pub sampling: Option<[u8; SCRATCH]>,
}
impl Default for Firmware {
    fn default() -> Self {
        Self {
            control: RESERVED,
            hold: false,
            status: VecDeque::new(),
            data: 0,
            requests: Vec::new(),
            sampling: None,
        }
    }
}
impl Model {
    /// Send a firmware response.
    pub fn reply(&mut self, opcode: u8, data: u32) {
        let at = self.shared(uc::RESPONSE);
        self.sram[at] = opcode;
        let at = self.shared(uc::REPLY);
        self.sram[at..at + 4].copy_from_slice(&data.to_le_bytes());
        self.raise(Causes::RESPONSE);
    }
    /// Send an asynchronous firmware event.
    pub fn event(&mut self, opcode: u8, data: u32) {
        let at = self.shared(uc::EVENT);
        self.sram[at] = opcode;
        let at = self.shared(uc::DATA);
        self.sram[at..at + 4].copy_from_slice(&data.to_le_bytes());
        self.raise(Causes::EVENT);
    }
    pub(super) fn command(&mut self, cx: &Ctx) {
        let opcode = self.sram[self.shared(uc::COMMAND)];
        let argument = self.sram[..].u64_at(self.shared(uc::PARAMETER));
        self.firmware.requests.push(Request { opcode, argument });
        if self.firmware.hold || opcode == 4 {
            return;
        }
        let result = self.firmware.status.pop_front().unwrap_or_default();
        if result == 0 {
            match opcode {
                12 => {
                    let addr = BusAddr(argument);
                    let base = BusAddr(cx.read_u64_le(addr));
                    let n = cx.read_u32_le(addr.offset(8));
                    self.ring = Some((base, n as usize * BYTES));
                }
                21 | 22 => {
                    let mut bytes = [0; SCRATCH];
                    cx.read(BusAddr(argument), &mut bytes);
                    self.firmware.sampling = Some(bytes);
                }
                _ => {}
            }
        }
        self.reply(
            2,
            u32::from(opcode) | (u32::from(result) << 8) | (u32::from(self.firmware.data) << 16),
        );
    }
    /// Produce a monitor event if a ring credit is available.
    pub fn monitor(&mut self, cx: &mut Ctx, protocol: u8, opcode: u8, a: u32, b: u64) -> bool {
        let Some((addr, len)) = self.ring else {
            return false;
        };
        if self.mailbox[0] == self.mailbox[1] {
            return false;
        }
        let at = self.mailbox[1] as usize;
        if at >= len || !at.is_multiple_of(BYTES) {
            return false;
        }
        let entry = addr.offset(at as u64);
        cx.write_u32_le(entry, u32::from(protocol) | (u32::from(opcode) << 16));
        cx.write_u32_le(entry.offset(4), a);
        cx.write_u64_le(entry.offset(8), b);
        self.mailbox[1] = ((at + BYTES) % len) as u32;
        self.event(3, 0);
        true
    }
}
