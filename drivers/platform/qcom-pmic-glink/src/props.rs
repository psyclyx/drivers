//! Property numbers of the four battery manager sets. Qualcomm numbers
//! from Linux `qcom_battmgr.c`, Oplus numbers from
//! `oplus_pmic_glink_id.h` (SoCCP firmware).

/// Which pair of get and set operations carries a property.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Set {
    /// Battery.
    Battery,
    /// USB input.
    Usb,
    /// Wireless input.
    Wireless,
    /// Oplus extension.
    Oplus,
}
impl Set {
    /// Read operation. The write operation follows it, except for the
    /// Oplus set where it precedes.
    pub const fn get(self) -> u32 {
        match self {
            Self::Battery => 0x30,
            Self::Usb => 0x32,
            Self::Wireless => 0x34,
            Self::Oplus => 0x301,
        }
    }
    /// Write operation.
    pub const fn put(self) -> u32 {
        match self {
            Self::Oplus => 0x300,
            _ => self.get() + 1,
        }
    }
}
/// One property.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Property {
    /// Property set.
    pub set: Set,
    /// Number in the set.
    pub id: u32,
}
macro_rules! properties {
    ($($(#[$m:meta])* $name:ident = $set:ident $id:literal,)*) => {
        impl Property {
            $($(#[$m])* pub const $name: Self = Self { set: Set::$set, id: $id };)*
        }
    };
}
properties! {
    /// Charging status.
    STATUS = Battery 0,
    /// Battery health.
    HEALTH = Battery 1,
    /// Battery present.
    PRESENT = Battery 2,
    /// State of charge in 0.01 percent.
    CAPACITY = Battery 4,
    /// State of health in percent.
    SOH = Battery 5,
    /// Battery voltage in uV.
    VOLTAGE = Battery 7,
    /// Battery current in uA, signed.
    CURRENT = Battery 9,
    /// Battery temperature in 0.01 degrees Celsius, signed.
    TEMPERATURE = Battery 12,
    /// Charge cycles.
    CYCLES = Battery 15,
    /// Learned capacity in uAh.
    FULL = Battery 17,
    /// USB input present.
    USB_ONLINE = Usb 0,
    /// VBUS voltage in uV.
    USB_VOLTAGE = Usb 1,
    /// Input current in uA.
    USB_CURRENT = Usb 3,
    /// Input type.
    USB_ADAPTER = Usb 7,
    /// Wireless input present.
    WLS_ONLINE = Wireless 0,
    /// Wireless input voltage in uV.
    WLS_VOLTAGE = Wireless 1,
    /// Input current limit in uA.
    ICL = Oplus 0,
    /// Fast charge current limit in uA.
    FCC = Oplus 1,
    /// Input limit used to suspend and resume USB.
    USB_LIMIT = Oplus 5,
    /// VOOC status word.
    VOOC_STATUS = Oplus 10,
    /// VOOC PHY enable.
    VOOC_ENABLE = Oplus 11,
    /// CC orientation.
    CC_ORIENTATION = Oplus 15,
    /// VOOC adapter type.
    VOOC_TYPE = Oplus 21,
    /// PPS status word.
    PPS_STATUS = Oplus 28,
    /// PPS voltage in mV.
    PPS_VOLTAGE = Oplus 29,
    /// PPS current in mA.
    PPS_CURRENT = Oplus 30,
    /// Charge pump path switch. Reads back its state.
    PATH = Oplus 34,
    /// Adapter authentication result for PPS.
    PPS_AUTHENTICATED = Oplus 37,
    /// USB plugged in.
    USB_PRESENT = Oplus 45,
    /// Start the UFCS handshake.
    UFCS_START = Oplus 49,
    /// UFCS voltage in mV.
    UFCS_VOLTAGE = Oplus 50,
    /// UFCS current in mA.
    UFCS_CURRENT = Oplus 51,
    /// Low word of the UFCS device information.
    UFCS_DEVICE_LOW = Oplus 53,
    /// High word of the UFCS device information.
    UFCS_DEVICE_HIGH = Oplus 54,
    /// Leave UFCS.
    UFCS_EXIT = Oplus 56,
    /// Low word of the UFCS source information.
    UFCS_SOURCE_LOW = Oplus 57,
    /// High word of the UFCS source information.
    UFCS_SOURCE_HIGH = Oplus 58,
    /// Battery charging enable.
    CHARGING = Oplus 70,
    /// Fixed PD voltage in mV.
    FIXED_PDO = Oplus 71,
    /// Ship mode on the next power-off.
    SHIP_MODE = Oplus 73,
    /// User thermal level.
    COOL_DOWN = Oplus 74,
    /// Battery and charger temperature match.
    MATCH_TEMPERATURE = Oplus 75,
    /// Charge status shown to the user.
    CHARGE_STATUS = Oplus 83,
    /// Displayed state of charge.
    UI_SOC = Oplus 91,
    /// First use date for battery records.
    FIRST_USE = Oplus 97,
    /// Displayed cycle count.
    UI_CYCLES = Oplus 98,
    /// Displayed state of health.
    UI_SOH = Oplus 99,
    /// Battery used flag.
    USED = Oplus 100,
    /// UFCS state machine running.
    UFCS_RUNNING = Oplus 102,
    /// Float voltage in mV.
    FLOAT_VOLTAGE = Oplus 104,
    /// Firmware log output.
    LOG_ENABLE = Oplus 122,
}
impl Property {
    /// A plain write cannot raise a voltage or current, connect a path
    /// or loosen a protection. Everything else needs a checked function
    /// or is not offered.
    pub const fn is_hint(self) -> bool {
        matches!(self.set, Set::Oplus) && matches!(self.id, 74 | 75 | 83 | 91 | 97..=100 | 122)
    }
}
