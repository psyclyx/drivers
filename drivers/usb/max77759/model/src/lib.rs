//! USB Type-C port, TCPCI hidden buffers and W1C alerts.
#![forbid(unsafe_code)]
use i2c::Addr;
use i2c_model::{Indexed, Registers, TargetBus};
use max77759::{
    Config, Timeouts,
    regs::{
        ADC_CTRL1, ADC_STATUS, ALERT, ALERT_EXTENDED, ALERT_MASK, CC_STATUS, COMMAND,
        EXTENDED_STATUS, FAULT_STATUS, OVERFLOW, POWER_CTRL, POWER_STATUS, POWER_STATUS_MASK,
        ROLE_CTRL, RX, RX_BYTE_CNT, RX_DETECT, SRC_HI_VOLT, TRANSMIT, TX_BYTE_CNT,
        VBUS_SINK_DISCONNECT_THRESH, VBUS_VOLTAGE, VBUS_VOLTAGE_ALARM_HI_CFG,
        VBUS_VOLTAGE_ALARM_LO_CFG, VENDOR_ALERT, VENDOR_BC_CTRL1,
    },
};
use usb_pd::{Completion, Frame, Header, Message, Revision, Roles, Sop, data};

/// Example address.
pub const ADDRESS: Addr = Addr::new(0x29);
/// Example configuration.
pub const CONFIG: Config = Config {
    addr: ADDRESS,
    vendor_mask: 0xffff,
    timeouts: Timeouts::LINUX,
};
/// Example attached sink.
pub const ROLES: Roles = Roles {
    source: false,
    host: false,
    revision: Revision::R3,
};
/// A seven-object VDM.
pub fn packet() -> Frame {
    Frame {
        target: Sop::Partner,
        message: Message::data(
            Header {
                kind: data::VDM,
                id: 6,
                roles: ROLES,
            },
            &[0x9876_5432, 1, 2, 3, 4, 5, 6],
        )
        .unwrap(),
    }
}
/// Model target.
pub type Target = Indexed<Port>;
/// Port controller state.
pub struct Port {
    /// Raw registers.
    pub regs: [u8; 256],
    /// Converter value for each ADCINSEL selector.
    pub adc: [u8; 8],
    /// Fail once when writing a register.
    pub fail: Option<u8>,
    /// Acknowledge one register write without latching the new value.
    pub ignore: Option<u8>,
    /// Optional number of uninitialized polls, None holds forever.
    pub ready: Option<u16>,
    /// Response to the next and subsequent commands.
    pub outcome: Option<Completion>,
    /// Optional interactive USB Power Delivery source.
    pub partner: Option<charger_model::Partner>,
    /// Decoded transmitted frames.
    pub tx: Vec<Frame>,
    /// Commands in wire order.
    pub commands: Vec<u8>,
    /// Register writes, including W1C payloads.
    pub writes: Vec<(u8, u8)>,
}
impl Port {
    /// A simulated Maxim part. Product low byte is 0x59 or 0x79.
    pub fn new(product: u8, device: u8) -> Self {
        let mut regs = [0; 256];
        regs[..6].copy_from_slice(&[0x0b, 0x0b, product, 0, device, 0]);
        regs[ROLE_CTRL as usize] = 15;
        regs[EXTENDED_STATUS as usize] = 1;
        Self {
            regs,
            adc: [0xff; 8],
            fail: None,
            ignore: None,
            ready: Some(0),
            outcome: Some(Completion::Sent),
            partner: None,
            tx: Vec::new(),
            commands: Vec::new(),
            writes: Vec::new(),
        }
    }
    /// Attach to the test address.
    pub fn bus(self) -> TargetBus {
        TargetBus::new().with(ADDRESS, Target::new(self))
    }
    /// Read an adjacent byte pair as a little-endian word.
    pub fn word(&self, reg: u8) -> u16 {
        u16::from_le_bytes([
            self.regs[reg as usize],
            self.regs[reg.wrapping_add(1) as usize],
        ])
    }
    /// Set a word.
    pub fn set(&mut self, reg: u8, value: u16) {
        let [lo, hi] = value.to_le_bytes();
        self.regs[reg as usize] = lo;
        self.regs[reg.wrapping_add(1) as usize] = hi;
    }
    /// Latch an event.
    pub fn alert(&mut self, bits: u16) {
        self.set(ALERT, self.word(ALERT) | bits);
    }
    /// Drive just the SRC_HI_VOLT comparator. Update the voltage sample
    /// separately to model a lagging ADC without another comparator edge.
    pub fn source_high(&mut self, high: bool) {
        let old = self.regs[POWER_STATUS as usize];
        let new = (old & !SRC_HI_VOLT) | if high { SRC_HI_VOLT } else { 0 };
        self.regs[POWER_STATUS as usize] = new;
        if (old ^ new) & self.regs[POWER_STATUS_MASK as usize] != 0 {
            self.alert(2);
        }
    }
    /// Update VBUS comparators.
    pub fn vbus(&mut self, mv: u16) {
        let raw = (mv / 25).min(0x3ff);
        let old = self.word(VBUS_VOLTAGE);
        self.set(VBUS_VOLTAGE, raw);
        self.regs[EXTENDED_STATUS as usize] = u8::from(mv < 800);
        let power = &mut self.regs[POWER_STATUS as usize];
        *power = (*power & !4) | (u8::from(mv >= 4000) << 2);
        self.alert(0x2002);
        let hi = self.word(VBUS_VOLTAGE_ALARM_HI_CFG);
        let lo = self.word(VBUS_VOLTAGE_ALARM_LO_CFG);
        if old < hi && raw >= hi {
            self.alert(0x80);
        }
        if old > lo && raw <= lo {
            self.alert(0x100);
        }
        let cut = self.word(VBUS_SINK_DISCONNECT_THRESH);
        if old >= cut && raw < cut {
            self.alert(0x800);
        }
    }
    /// Inject a filtered message. A second one raises overflow.
    pub fn receive(&mut self, f: Frame) -> bool {
        if f.target.bit() & self.regs[RX_DETECT as usize] == 0 {
            return false;
        }
        if self.word(ALERT) & RX != 0 {
            self.alert(OVERFLOW);
            return false;
        }
        let bytes = f.message.bytes();
        let i = RX_BYTE_CNT as usize;
        self.regs[i] = (bytes.len() + 1) as u8;
        self.regs[i + 1] = f.target as u8;
        self.regs[i + 2..i + 2 + bytes.len()].copy_from_slice(bytes);
        self.alert(RX);
        true
    }
    // A frame already acknowledged by the port allows the next
    // packet to reach the hidden RX buffer.
    fn advance(&mut self) {
        if self.word(ALERT) & RX == 0
            && self.regs[RX_DETECT as usize] & 1 != 0
            && let Some(f) = self.partner.as_mut().and_then(|p| p.replies.pop_front())
        {
            assert!(self.receive(f));
        }
    }
    fn trigger(&mut self, value: u8) -> bool {
        let kind = value & 7;
        if kind <= 4 {
            let index = TX_BYTE_CNT as usize;
            let len = usize::from(self.regs[index]);
            if len > 30 {
                return false;
            }
            let Ok(message) = Message::parse(&self.regs[index + 1..index + 1 + len]) else {
                return false;
            };
            let f = Frame {
                target: Sop::decode(kind).unwrap(),
                message,
            };
            self.tx.push(f);
            if self.outcome == Some(Completion::Sent)
                && let Some(peer) = &mut self.partner
            {
                peer.receive(f);
            }
        }
        match self.outcome {
            Some(Completion::Sent) if kind == 5 => {
                self.set(ALERT_MASK, 0);
                self.alert(0x50);
            }
            Some(Completion::Sent) => self.alert(0x40),
            Some(Completion::Discarded) => self.alert(0x20),
            Some(Completion::Failed) => self.alert(0x10),
            None => {}
        }
        true
    }
}
impl Default for Port {
    fn default() -> Self {
        Self::new(0x79, 1)
    }
}
impl Registers<1> for Port {
    fn read(&mut self, address: u8) -> [u8; 1] {
        if address == ALERT {
            self.advance();
        }
        if address == ADC_STATUS {
            let ctrl = self.regs[ADC_CTRL1 as usize];
            if ctrl & 1 != 0 {
                return [self.adc[usize::from(ctrl >> 5)]];
            }
        }
        let value = self.regs[address as usize];
        if address == POWER_STATUS && self.ready != Some(0) {
            self.ready = self.ready.map(|v| v - 1);
            return [value | 0x40];
        }
        [value]
    }
    fn write(&mut self, address: u8, [value]: [u8; 1]) -> bool {
        if self.fail == Some(address) {
            self.fail = None;
            return false;
        }
        self.writes.push((address, value));
        if self.ignore == Some(address) {
            self.ignore = None;
            return true;
        }
        let reg = &mut self.regs[address as usize];
        match address {
            ALERT | 0x11 | VENDOR_ALERT | 0x81 | ALERT_EXTENDED | FAULT_STATUS => *reg &= !value,
            VENDOR_BC_CTRL1 => *reg = value & !2,
            _ => *reg = value,
        }
        match address {
            TRANSMIT => return self.trigger(value),
            POWER_CTRL => {
                let power = &mut self.regs[POWER_STATUS as usize];
                *power = (*power & !2) | ((value & 1) << 1);
            }
            COMMAND => {
                self.commands.push(value);
                let power = &mut self.regs[POWER_STATUS as usize];
                match value {
                    0x33 => *power |= 8,
                    0x44 => *power &= !1,
                    0x55 => *power |= 1,
                    0x66 => *power &= !0x10,
                    0x77 => *power |= 0x10,
                    0x99 => self.regs[CC_STATUS as usize] = 0x20,
                    _ => {}
                }
            }
            _ => {}
        }
        true
    }
    fn irq_asserted(&self) -> bool {
        self.word(ALERT) & self.word(ALERT_MASK) != 0
    }
}

/// A separate companion PMIC mailbox, independent of the TCPCI target.
#[derive(Default)]
pub struct Maxq {
    /// Request bytes captured before commit.
    pub request: [u8; 9],
    /// Reply bytes scripted by the test.
    pub response: [u8; 5],
    /// Completed strobes.
    pub commits: usize,
    /// Reject a strobe once.
    pub fail: bool,
}
impl Registers<1> for Maxq {
    fn read(&mut self, address: u8) -> [u8; 1] {
        match address {
            0xb1..=0xb5 => [self.response[usize::from(address - 0xb1)]],
            _ => [0],
        }
    }
    fn write(&mut self, address: u8, [value]: [u8; 1]) -> bool {
        match address {
            0x81..=0x89 => self.request[usize::from(address - 0x81)] = value,
            0xa1 if value == 0 => {
                if core::mem::take(&mut self.fail) {
                    return false;
                }
                self.commits += 1;
            }
            _ => return false,
        }
        true
    }
}
