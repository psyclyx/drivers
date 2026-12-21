//! MIPI SoundWire 1.1 SCP and data port fields.
//! linux: include/linux/soundwire/{sdw,sdw_registers}.h and
//! drivers/soundwire/bus.c sdw_get_slave_id, sdw_fill_msg.

/// Global write address.
pub const BROADCAST: u8 = 15;
/// Available unicast numbers.
pub const DEVICES: u8 = 11;
/// Number of ordinary peripheral data ports.
pub const PORTS: u8 = 14;

/// Logical unicast device number.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Number(u8);
impl Number {
    /// First unicast number.
    pub const FIRST: Self = Self(1);
    /// Check the legal range.
    pub const fn new(n: u8) -> Option<Self> {
        if n != 0 && n <= DEVICES {
            Some(Self(n))
        } else {
            None
        }
    }
    /// Wire number.
    pub const fn get(self) -> u8 {
        self.0
    }
}
/// One-based data port number.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Port(u8);
impl Port {
    /// First data port.
    pub const FIRST: Self = Self(1);
    /// Check the legal range.
    pub const fn new(n: u8) -> Option<Self> {
        if n != 0 && n <= PORTS {
            Some(Self(n))
        } else {
            None
        }
    }
    /// Wire number.
    pub const fn get(self) -> u8 {
        self.0
    }
}

/// Peripheral identity in device register order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Id {
    /// Four-bit SoundWire version.
    pub version: u8,
    /// Four-bit instance number.
    pub unique: u8,
    /// MIPI manufacturer identifier.
    pub manufacturer: u16,
    /// Peripheral part number.
    pub part: u16,
    /// Device class.
    pub class: u8,
}

impl Id {
    /// Decode the six bytes starting at [`DEVICE_ID`].
    pub const fn decode(b: [u8; 6]) -> Self {
        Self {
            version: b[0] >> 4,
            unique: b[0] & 15,
            manufacturer: u16::from_be_bytes([b[1], b[2]]),
            part: u16::from_be_bytes([b[3], b[4]]),
            class: b[5],
        }
    }
    /// Packed 48-bit form used by enumerators.
    pub const fn from_raw(raw: u64) -> Option<Self> {
        if raw > 0xffff_ffff_ffff {
            return None;
        }
        let [_, _, prefix, vendor_hi, vendor_lo, part_hi, part_lo, class] = raw.to_be_bytes();
        Some(Self::decode([
            prefix, vendor_hi, vendor_lo, part_hi, part_lo, class,
        ]))
    }
    /// Encode the six bytes in ascending register order.
    pub const fn bytes(self) -> Option<[u8; 6]> {
        if self.version > 15 || self.unique > 15 {
            return None;
        }
        let [a, b] = self.manufacturer.to_be_bytes();
        let [c, d] = self.part.to_be_bytes();
        Some([self.version << 4 | self.unique, a, b, c, d, self.class])
    }
    /// Packed 48-bit number, after checking both nibbles.
    pub const fn raw(self) -> Option<u64> {
        let Some([prefix, vendor_hi, vendor_lo, part_hi, part_lo, class]) = self.bytes() else {
            return None;
        };
        Some(u64::from_be_bytes([
            0, 0, prefix, vendor_hi, vendor_lo, part_hi, part_lo, class,
        ]))
    }
}
/// Two-bit PING response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Status {
    /// No peripheral.
    Detached,
    /// Active peripheral.
    Attached,
    /// Interrupt pending.
    Alert,
    /// Reserved status.
    Reserved,
}

impl Status {
    /// Extract this peripheral's two PING bits.
    pub const fn decode(word: u32, device: Number) -> Self {
        match (word >> (device.get() * 2)) & 3 {
            0 => Self::Detached,
            1 => Self::Attached,
            2 => Self::Alert,
            _ => Self::Reserved,
        }
    }
    /// This number can accept register transfers.
    pub const fn online(self) -> bool {
        matches!(self, Self::Attached | Self::Alert)
    }
}
/// Synchronized frame and port parameter set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Bank {
    /// Reset bank.
    Zero,
    /// Second bank.
    One,
}

impl Bank {
    /// Other parameter set.
    pub const fn other(self) -> Self {
        match self {
            Self::Zero => Self::One,
            Self::One => Self::Zero,
        }
    }
    /// SCP frame control.
    pub const fn frame(self) -> u16 {
        0x60 + 0x10 * (self as u16)
    }
}

/// SCP interrupt and write-one-to-clear bits.
pub const INT1: u16 = 0x40;
/// SCP interrupt mask.
pub const MASK1: u16 = 0x41;
/// First cascaded port status.
pub const INT2: u16 = 0x42;
/// Second cascaded port status.
pub const INT3: u16 = 0x43;
/// SCP control on write and status on read.
pub const CONTROL: u16 = 0x44;
/// SCP system control.
pub const SYSTEM: u16 = 0x45;
/// Logical device number.
pub const NUMBER: u16 = 0x46;
/// Most significant page byte.
pub const PAGE1: u16 = 0x48;
/// Least significant page byte.
pub const PAGE2: u16 = 0x49;
/// First identity byte.
pub const DEVICE_ID: u16 = 0x50;
/// SCP parity error.
pub const PARITY: u8 = 1;
/// SCP bus clash.
pub const CLASH: u8 = 2;
/// Peripheral-specific IRQ source.
pub const IMPLEMENTATION: u8 = 4;
/// Stop clocks immediately.
pub const CLOCK_STOP: u8 = 2;
/// Force a reset.
pub const RESET: u8 = 0x80;
/// Active bank bit in CONTROL on read.
pub const BANK: u8 = 0x40;

/// Banked port register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Field {
    /// Channel enable.
    Channels,
    /// Block group count.
    Group,
    /// Sample interval low.
    IntervalLow,
    /// Sample interval high.
    IntervalHigh,
    /// Offset one.
    Offset1,
    /// Offset two.
    Offset2,
    /// Horizontal position.
    Horizontal,
    /// Block packing mode.
    Packing,
    /// Data lane selection.
    Lane,
}

impl Port {
    /// Port base at a multiple of 256.
    pub const fn base(self) -> u16 {
        (self.0 as u16) << 8
    }
    /// Interrupt and clear.
    pub const fn interrupt(self) -> u16 {
        self.base()
    }
    /// Interrupt enable mask.
    pub const fn mask(self) -> u16 {
        self.base() + 1
    }
    /// Port control.
    pub const fn control(self) -> u16 {
        self.base() + 2
    }
    /// Block control one, bits per sample minus one.
    pub const fn word(self) -> u16 {
        self.base() + 3
    }
    /// Readiness of channels being prepared.
    pub const fn status(self) -> u16 {
        self.base() + 4
    }
    /// Channel preparation request.
    pub const fn prepare(self) -> u16 {
        self.base() + 5
    }
    /// Address in either bank.
    pub const fn register(self, bank: Bank, field: Field) -> u16 {
        self.base() + 0x20 + 0x10 * (bank as u16) + field as u16
    }
}

/// Wire address and page selector from sdw_fill_msg.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Address {
    reg: u16,
    page: Option<[u8; 2]>,
}
impl Address {
    /// Check a 31-bit register number against the device's paging capability.
    pub const fn new(reg: u32, paging: bool) -> Option<Self> {
        if reg >= 0x8000_0000 || (!paging && reg > 0xffff) {
            return None;
        }
        if !paging || reg < 0x8000 {
            return Some(Self {
                reg: reg as u16,
                page: None,
            });
        }
        Some(Self {
            reg: (reg as u16) | 0x8000,
            page: Some([(reg >> 23) as u8, (reg >> 15) as u8]),
        })
    }
    /// Sixteen-bit register sent on the wire.
    pub const fn reg(self) -> u16 {
        self.reg
    }
    /// PAGE1 and PAGE2 bytes in write order.
    pub const fn page(self) -> Option<[u8; 2]> {
        self.page
    }
    /// Reconstitute the full register number.
    pub const fn full(self) -> u32 {
        match self.page {
            None => self.reg as u32,
            Some([a, b]) => (a as u32) << 23 | (b as u32) << 15 | (self.reg as u32 & 0x7fff),
        }
    }
}
/// Decoded SCP interrupt cascade.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Alert {
    /// Clearable SCP causes.
    pub causes: u8,
    /// One bit for each asserted data port, including DP0.
    pub ports: u16,
}

impl Alert {
    /// Ignore stale bytes beyond the last asserted cascade bit.
    pub const fn decode(first: u8, second: u8, third: u8) -> Self {
        let mut ports = ((first >> 3) & 15) as u16;
        if first & 0x80 != 0 {
            ports |= ((second & 0x7f) as u16) << 4;
            if second & 0x80 != 0 {
                ports |= ((third & 15) as u16) << 11;
            }
        }
        Self {
            causes: first & 7,
            ports,
        }
    }
    /// Interrupt source in an ordinary data port.
    pub const fn pending(self, port: Port) -> bool {
        self.ports & (1 << port.get()) != 0
    }
}
