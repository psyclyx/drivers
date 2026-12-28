//! Latched notifications. Repeated notifications coalesce, as the
//! boolean flags of `oplus_hal_adsp.c` do, so a burst cannot overflow.
use crate::error::{Fault, Result};

/// Battery manager notification numbers, `handle_notification` in
/// `oplus_hal_adsp.c`.
pub mod code {
    /// Battery property changed.
    pub const BATTERY: u8 = 0x30;
    /// USB property changed.
    pub const USB: u8 = 0x32;
    /// Wireless property changed.
    pub const WIRELESS: u8 = 0x34;
    /// VOOC status word changed.
    pub const VOOC: u8 = 0x48;
    /// OTG boost requested.
    pub const OTG_ON: u8 = 0x50;
    /// OTG boost no longer needed.
    pub const OTG_OFF: u8 = 0x51;
    /// VBUS ADC enabled. The input must be suspended at once.
    pub const VBUS_ADC: u8 = 0x52;
    /// Cable ID changed.
    pub const CID: u8 = 0x53;
    /// Type-C state changed.
    pub const TYPE_C: u8 = 0x55;
    /// Plug interrupt.
    pub const PLUG: u8 = 0x57;
    /// Adapter requested a PD soft reset.
    pub const PD_SOFT_RESET: u8 = 0x5a;
    /// UFCS power ready.
    pub const UFCS_READY: u8 = 0x70;
    /// UFCS handshake completed.
    pub const UFCS_HANDSHAKE: u8 = 0x71;
    /// Charge pump switch failure.
    pub const SWITCH_ERROR: u8 = 0x72;
    /// UFCS asks for the path to open.
    pub const UFCS_OPEN: u8 = 0x73;
    /// UFCS objects are available.
    pub const UFCS_OFFERS: u8 = 0x74;
    /// Gauge was reset.
    pub const BATTERY_RESET: u8 = 0x78;
    /// UFCS ended.
    pub const UFCS_EXIT: u8 = 0x7e;
    /// Hard reset.
    pub const HARD_RESET: u8 = 0x7f;
}
/// Set of battery manager notifications.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Notifications([u64; 4]);
impl Notifications {
    /// No notification.
    pub const fn new() -> Self {
        Self([0; 4])
    }
    /// Latch a notification. OTG on and off replace each other, so the
    /// latest request wins.
    pub const fn insert(&mut self, n: u8) {
        match n {
            code::OTG_ON => self.remove(code::OTG_OFF),
            code::OTG_OFF => self.remove(code::OTG_ON),
            _ => (),
        }
        self.0[(n >> 6) as usize] |= 1 << (n & 63);
    }
    /// Clear a notification.
    pub const fn remove(&mut self, n: u8) {
        self.0[(n >> 6) as usize] &= !(1 << (n & 63));
    }
    /// Test a notification.
    pub const fn contains(&self, n: u8) -> bool {
        self.0[(n >> 6) as usize] & 1 << (n & 63) != 0
    }
    /// Test and clear a notification.
    pub const fn take(&mut self, n: u8) -> bool {
        let set = self.contains(n);
        self.remove(n);
        set
    }
    /// Nothing latched.
    pub fn is_empty(&self) -> bool {
        self.0 == [0; 4]
    }
    /// Latched numbers in ascending order.
    pub fn iter(&self) -> impl Iterator<Item = u8> + '_ {
        (0..=u8::MAX).filter(|n| self.contains(*n))
    }
}

/// Phase or failure in the low byte of the VOOC status word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VoocEvent {
    /// No information.
    Unknown,
    /// Adapter found.
    Present,
    /// Charging.
    Ongoing,
    /// Adapter gone.
    Absent,
    /// Finished with a full battery.
    Full,
    /// Bad connection.
    BadConnection,
    /// Battery temperature outside the VOOC range.
    BatteryTemperature,
    /// Battery connector too hot.
    ConnectorTemperature,
    /// Adapter found, without charging yet.
    Dummy,
    /// Untrusted adapter.
    Copycat,
    /// Communication failure, with the raw number.
    Communication(u8),
    /// Temperature range changed. The firmware restarts by itself.
    RangeChange,
    /// Battery voltage too high.
    BatteryVoltage,
    /// Firmware crash.
    Crash,
    /// Number without a known meaning.
    Other(u8),
}
/// VOOC status word. The charge pump loop runs in the firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VoocStatus(pub u32);
impl VoocStatus {
    /// Decode the event. A full report also carries a real stop reason
    /// that replaces it when the connector was too hot.
    pub const fn event(self) -> VoocEvent {
        match self.0 as u8 {
            0 => VoocEvent::Unknown,
            1 => VoocEvent::Present,
            2 => VoocEvent::Ongoing,
            3 => VoocEvent::Absent,
            4 if matches!(self.0 >> 16 & 0xff, 7 | 16) => VoocEvent::ConnectorTemperature,
            4 => VoocEvent::Full,
            5 => VoocEvent::BadConnection,
            6 | 16 => VoocEvent::BatteryTemperature,
            7 => VoocEvent::ConnectorTemperature,
            8 => VoocEvent::Dummy,
            9 => VoocEvent::Copycat,
            n @ (10 | 12 | 13 | 14) => VoocEvent::Communication(n),
            11 => VoocEvent::RangeChange,
            15 => VoocEvent::BatteryVoltage,
            17 => VoocEvent::Crash,
            n => VoocEvent::Other(n),
        }
    }
    /// Adapter type reported when it is found.
    pub const fn adapter(self) -> Option<u8> {
        match self.event() {
            VoocEvent::Present | VoocEvent::Dummy => Some((self.0 >> 8 & 0x7f) as u8),
            _ => None,
        }
    }
    /// VOOC may stay enabled. Every protection event, crash and unknown
    /// number says no.
    pub const fn may_continue(self) -> bool {
        matches!(
            self.event(),
            VoocEvent::Unknown
                | VoocEvent::Present
                | VoocEvent::Ongoing
                | VoocEvent::Absent
                | VoocEvent::Full
                | VoocEvent::Dummy
                | VoocEvent::RangeChange
        )
    }
}

/// Alternate mode notification payload, Linux `pmic_glink_altmode.c`
/// `struct usbc_notify`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AltNotice {
    /// Standard or vendor ID from the high half of the opcode.
    pub svid: u16,
    /// Payload. Byte 0 is the port.
    pub payload: [u8; 16],
}
impl AltNotice {
    /// Type-C port.
    pub const fn port(&self) -> u8 {
        self.payload[0]
    }
    /// Plug orientation. Zero normal, one reversed, other values none.
    pub const fn orientation(&self) -> u8 {
        self.payload[1]
    }
    /// Mux control byte.
    pub const fn mux(&self) -> u8 {
        self.payload[2]
    }
    /// DisplayPort pin assignment A to F, without the HPD bits.
    pub const fn pins(&self) -> Option<char> {
        match self.payload[8] & 0x3f {
            n @ 1..=6 => Some((b'A' + n - 1) as char),
            _ => None,
        }
    }
    /// DisplayPort hot plug state.
    pub const fn hpd(&self) -> bool {
        self.payload[8] & 0x40 != 0
    }
    /// DisplayPort hot plug interrupt.
    pub const fn irq(&self) -> bool {
        self.payload[8] & 0x80 != 0
    }
}
/// Decode a notification payload length.
pub(crate) fn exact(body: &[u8], len: usize) -> Result<&[u8]> {
    if body.len() == len {
        Ok(body)
    } else {
        Err(Fault::Response.into())
    }
}
