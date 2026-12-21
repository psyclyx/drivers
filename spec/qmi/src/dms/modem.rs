//! DMS power, identity and capability messages for cellular modems.
//!
//! Protocol reference: libqmi data/qmi-service-dms.json.
use super::SERVICE;
use crate::radio::{Empty, Short, Supported, Wide, fields, methods, notices, structure};
/// Online operating mode.
pub const ONLINE: u8 = 0;
/// Low power mode.
pub const LOW_POWER: u8 = 1;
/// Offline operating mode.
pub const OFFLINE: u8 = 3;
/// Reset in progress.
pub const RESETTING: u8 = 4;
/// Shut down the modem.
pub const SHUTDOWN: u8 = 5;

structure! {
    /// Battery report thresholds.
    #[derive(Debug)]
    Levels {
        low: u8 => "Lower percentage.",
        high: u8 => "Upper percentage.",
    }
}

fields! {
    /// DMS report selection.
    #[derive(Debug, Default)]
    Selection {
        required {}
        optional {
            0x10 power: bool => "Power state.",
            0x11 limits: Levels => "Battery level thresholds.",
            0x12 pin: bool => "PIN state.",
            0x13 activation: bool => "Provisioning state.",
            0x14 mode: bool => "Operating mode.",
            0x15 card: bool => "Card state.",
            0x16 rf: bool => "Radio disable switch.",
            0x17 prl: bool => "Preferred roaming list initialization.",
        }
    }
}

structure! {
    /// Supply and charge status.
    #[derive(Debug, PartialEq, Eq)]
    Power {
        flags: u8 => "External power, battery present, charging and fault bits.",
        level: u8 => "Battery charge percentage.",
    }
}

structure! {
    /// Card code state.
    #[derive(Debug, PartialEq, Eq)]
    Pin {
        state: u8 => "PIN status.",
        verify: u8 => "Verification attempts remaining.",
        unblock: u8 => "Unblocking attempts remaining.",
    }
}

fields! {
    /// Unsolicited device event.
    #[derive(Debug, Default)]
    Report {
        required {}
        optional {
            0x10 power: Power => "Supply status.",
            0x11 pin1: Pin => "First card code.",
            0x12 pin2: Pin => "Second card code.",
            0x13 activation: u16 => "Provisioning state.",
            0x14 mode: u8 => "Operating mode.",
            0x15 card: u8 => "Card state.",
            0x16 rf: u8 => "Hardware radio disable state.",
            0x17 prl: u8 => "Roaming list initialization state.",
        }
    }
}

structure! {
    /// Data capabilities.
    #[derive(Debug)]
    Limits<'a> {
        tx: u32 => "Maximum transmit channel rate.",
        rx: u32 => "Maximum receive channel rate.",
        service: u8 => "Supported data service.",
        sim: u8 => "Subscriber module capability.",
        interfaces: Short<'a> => "Supported radio interfaces.",
    }
}

fields! {
    /// Device capabilities.
    #[derive(Debug)]
    Capabilities<'a> {
        required { 0x01 limits: Limits<'a> => "Device data and SIM capabilities." }
        optional {}
    }
}

fields! {
    /// Single response string.
    Text<'a> {
        required { 0x01 value: &'a [u8] => "Unprefixed service value." }
        optional {}
    }
}

fields! {
    /// Device identifiers.
    #[derive(Default)]
    Identifiers<'a> {
        required {}
        optional {
            0x10 esn: &'a [u8] => "Electronic serial number.",
            0x11 imei: &'a [u8] => "Mobile equipment identity.",
            0x12 meid: &'a [u8] => "Mobile equipment identifier.",
            0x13 software: &'a [u8] => "Equipment identity software version.",
        }
    }
}

fields! {
    /// Power state response.
    #[derive(Debug, PartialEq, Eq)]
    Supply {
        required { 0x01 power: Power => "Supply and charge." }
        optional {}
    }
}

fields! {
    /// Current operating state.
    #[derive(Debug, PartialEq, Eq)]
    Operating {
        required { 0x01 mode: u8 => "Operating mode code." }
        optional {
            0x10 offline: u16 => "Offline reason mask.",
            0x11 restricted: bool => "Hardware restricted mode.",
        }
    }
}

fields! {
    /// Operating mode request.
    #[derive(Debug, PartialEq, Eq)]
    Mode {
        required { 0x01 mode: u8 => "Requested mode." }
        optional {}
    }
}

structure! {
    /// Modem clock reading.
    #[derive(Debug, PartialEq, Eq)]
    DeviceTime {
        ticks: [u8; 6] => "Little-endian 48-bit count.",
        source: u16 => "Service time source.",
    }
}

impl DeviceTime {
    /// Raw unsigned count before clock conversion.
    pub const fn count(self) -> u64 {
        let [b0, b1, b2, b3, b4, b5] = self.ticks;
        u64::from_le_bytes([b0, b1, b2, b3, b4, b5, 0, 0])
    }
}
fields! {
    /// Device and system clocks.
    #[derive(Debug)]
    Time {
        required { 0x01 device: DeviceTime => "Modem clock." }
        optional {
            0x10 system: u64 => "System time.",
            0x11 user: u64 => "User time.",
        }
    }
}

fields! {
    /// Set user clock.
    #[derive(Debug)]
    Clock {
        required { 0x01 value: u64 => "Time value." }
        optional { 0x10 reference: u32 => "Time reference code." }
    }
}

fields! {
    /// Preferred roaming list.
    #[derive(Debug)]
    Prl {
        required { 0x01 version: u16 => "Provisioned version." }
        optional { 0x10 exclusive: bool => "Restrict to the roaming list." }
    }
}

fields! {
    /// Activation state response.
    #[derive(Debug, PartialEq, Eq)]
    Provisioning {
        required { 0x01 state: u16 => "Provisioning state." }
        optional {}
    }
}

fields! {
    /// Subscriber module response.
    #[derive(Debug, PartialEq, Eq)]
    Card {
        required { 0x01 state: u8 => "Card state." }
        optional {}
    }
}

fields! {
    /// Supported bands.
    #[derive(Debug)]
    Bands<'a> {
        required { 0x01 legacy: u64 => "Legacy band mask." }
        optional {
            0x10 lte: u64 => "LTE band mask.",
            0x12 extended: Wide<'a,u16> => "Extended LTE band numbers.",
            0x13 nr: Wide<'a,u16> => "NR band numbers.",
        }
    }
}

methods! { SERVICE, 'a;
    /// Reset this service client.
    Reset 0x0000 (Empty => Empty)
    /// Select device events.
    Configure 0x0001 (Selection => Empty)
    /// Read supported service messages.
    GetSupported 0x001e (Empty => Supported<'a>)
    /// Read device capabilities.
    GetCapabilities 0x0020 (Empty => Capabilities<'a>)
    /// Read manufacturer.
    GetManufacturer 0x0021 (Empty => Text<'a>)
    /// Read model.
    GetModel 0x0022 (Empty => Text<'a>)
    /// Read firmware revision.
    GetRevision 0x0023 (Empty => Text<'a>)
    /// Read provisioned MSISDN.
    GetNumber 0x0024 (Empty => Text<'a>)
    /// Read equipment identifiers.
    GetIds 0x0025 (Empty => Identifiers<'a>)
    /// Read power supply state.
    GetPower 0x0026 (Empty => Supply)
    /// Read hardware revision.
    GetHardware 0x002c (Empty => Text<'a>)
    /// Read operating mode.
    GetMode 0x002d (Empty => Operating)
    /// Request a mode transition.
    SetMode 0x002e (Mode => Empty)
    /// Read modem clock.
    GetTime 0x002f (Empty => Time)
    /// Read roaming list version.
    GetPrl 0x0030 (Empty => Prl)
    /// Read provisioning state.
    GetActivation 0x0031 (Empty => Provisioning)
    /// Read integrated circuit card identifier.
    GetIccid 0x003c (Empty => Text<'a>)
    /// Read mobile subscriber identity.
    GetImsi 0x0043 (Empty => Text<'a>)
    /// Read subscriber module state.
    GetCard 0x0044 (Empty => Card)
    /// Read radio band support.
    GetBands 0x0045 (Empty => Bands<'a>)
    /// Supply a time reference.
    SetTime 0x004b (Clock => Empty)
    /// Read software version.
    GetSoftware 0x0051 (Empty => Text<'a>)
}

notices! { SERVICE, 'a;
    /// Selected device events.
    Changed 0x0001 (Report)
}
