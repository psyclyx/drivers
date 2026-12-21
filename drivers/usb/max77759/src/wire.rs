//! TCPCI field codecs. linux: google_tcpci_shim.c, bc_max77759.c.
use crate::{Error, Invalid, Orientation, Result, Rp};
use usb_pd::{Roles, typec::Charger};

/// Local resistor presented on one CC pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Pull {
    /// Accessory termination.
    Ra,
    /// Source.
    Rp,
    /// Sink.
    Rd,
    /// Isolate this pin.
    Open,
}
/// Unattached configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Both pins high impedance.
    Open,
    /// Present Rd on both pins.
    Sink,
    /// Present Rp on both pins.
    Source(Rp),
    /// Toggle Rp/Rd, beginning as source when requested.
    Dual {
        /// Advertised source current.
        rp: Rp,
        /// Initial phase.
        source_first: bool,
    },
}
impl Mode {
    /// ROLE_CTRL encoding.
    pub const fn bits(self) -> u8 {
        match self {
            Self::Open => 15,
            Self::Sink => 10,
            Self::Source(rp) => 5 | (rp as u8) << 4,
            Self::Dual { rp, source_first } => {
                0x40 | (rp as u8) << 4 | if source_first { 5 } else { 10 }
            }
        }
    }
}
/// Measured remote termination.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cc {
    /// Open circuit.
    Open,
    /// Powered cable or accessory.
    Ra,
    /// Sink attached.
    Rd,
    /// Source advertisement.
    Rp(Rp),
    /// No defined match, including contaminant-detection state.
    Unknown,
}
/// Convert one two-bit CC_STATUS field using the correct termination.
/// linux: max77759_get_cc.
pub const fn cc(role: u8, status: u8, line: Orientation) -> Cc {
    if status & 0x20 != 0 {
        return Cc::Open;
    }
    let shift = if matches!(line, Orientation::Cc1) {
        0
    } else {
        2
    };
    let sink = status & 16 != 0 || (role & 0x40 == 0 && (role >> shift) & 3 == 2);
    match ((status >> shift) & 3, sink) {
        (0, _) => Cc::Open,
        (1, false) => Cc::Ra,
        (2, false) => Cc::Rd,
        (1, true) => Cc::Rp(Rp::Default),
        (2, true) => Cc::Rp(Rp::A1_5),
        (3, true) => Cc::Rp(Rp::A3),
        _ => Cc::Unknown,
    }
}
/// Freeze DRP and open the inactive pin for VCONN.
/// linux: google_tcpci_shim_set_polarity.
pub const fn oriented(role: u8, status: u8, line: Orientation) -> Result<u8> {
    let pull = match cc(role, status, line) {
        Cc::Rd => Pull::Rp,
        Cc::Rp(_) => Pull::Rd,
        _ => return Err(Error::Invalid(Invalid::Orientation)),
    };
    let pins = match line {
        Orientation::Cc1 => pull as u8 | 0x0c,
        Orientation::Cc2 => 3 | (pull as u8) << 2,
    };
    Ok(role & 0x30 | pins)
}
/// GoodCRC configuration.
pub const fn header(roles: Roles) -> u8 {
    (roles.host as u8) << 3 | (roles.revision as u8) << 1 | roles.source as u8
}
/// Controller path command. Some installations use external VBUS
/// switches and only monitor VBUS here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Vbus {
    /// Disable both paths.
    Off,
    /// Draw from VBUS.
    Sink,
    /// Source at default voltage.
    Source,
}
/// Select the D+/D- connection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DataPath {
    /// Deactivate both functions.
    Open,
    /// Run the BC1.2 detector.
    Detect,
    /// Connect the USB data pins.
    Usb,
}
/// Status of the two CC comparators and the local supply.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Observed CC1.
    pub cc1: Cc,
    /// Observed CC2.
    pub cc2: Cc,
    /// Hardware DRP search in progress.
    pub toggling: bool,
    /// POWER_STATUS register.
    pub power: u8,
    /// Extended VSafe0V indication.
    pub safe0v: bool,
    /// Measured VBUS in millivolts.
    pub mv: u16,
}
impl Status {
    /// VBUS present comparator.
    pub const fn present(self) -> bool {
        self.power & 4 != 0
    }
    /// VCONN present.
    pub const fn vconn(self) -> bool {
        self.power & 2 != 0
    }
    /// Source switch closed.
    pub const fn sourcing(self) -> bool {
        self.power & 16 != 0
    }
    /// Sink switch closed.
    pub const fn sinking(self) -> bool {
        self.power & 1 != 0
    }
    /// Debug accessory detected.
    pub const fn debug(self) -> bool {
        self.power & 0x80 != 0
    }
}
/// Decode a pair of BC status bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bc(pub u16);
impl Bc {
    /// Data contact detection timeout.
    pub const fn timeout(self) -> bool {
        self.0 & 4 != 0
    }
    /// Detection still active.
    pub const fn running(self) -> bool {
        self.0 & 0x40 != 0
    }
    /// Stable charger type once detection has completed.
    pub const fn charger(self) -> Option<Charger> {
        if self.running() || self.timeout() {
            return None;
        }
        match self.0 & 3 {
            1 => Some(Charger::Sdp),
            2 => Some(Charger::Cdp),
            3 => Some(Charger::Dcp),
            _ => None,
        }
    }
}
/// VBUS crossing in millivolts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Alarm {
    /// Voltage rises to the selected point.
    High(u16),
    /// Voltage falls to the selected point.
    Low(u16),
}
/// Encode an exact VBUS alarm or disconnect point in 25 mV units.
pub const fn threshold(mv: u16) -> Result<u16> {
    if mv.is_multiple_of(25) && mv / 25 <= 0x3ff {
        Ok(mv / 25)
    } else {
        Err(Error::Invalid(Invalid::Threshold))
    }
}
/// Sink disconnect threshold in mV rounded down to the register step.
/// `None` uses the default Type-C threshold, also used during FRS.
/// Zero temporarily disables disconnect detection on a role swap.
/// linux: google_tcpci_shim_set_auto_vbus_discharge_threshold.
pub const fn disconnect(pd_mv: Option<u16>, pps: bool, frs: bool) -> Result<u16> {
    let Some(mv) = pd_mv else { return Ok(3500) };
    if mv == 0 {
        return Ok(0);
    }
    if frs {
        return Ok(3500);
    }
    let min = mv as u32 * 95 / 100;
    let headroom = if pps { 850 } else { 1250 };
    if min <= headroom {
        return Err(Error::Invalid(Invalid::Threshold));
    }
    let raw = (min - headroom) * 90 / 100 / 25;
    if raw == 0 || raw > 0x3ff {
        return Err(Error::Invalid(Invalid::Threshold));
    }
    Ok((raw * 25) as u16)
}

/// Sideband switch routing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sbu {
    /// Open both pins.
    Open,
    /// Debug serial routing.
    Uart,
    /// Auxiliary channel for a negotiated DisplayPort connection.
    DisplayPort(Orientation),
}
impl Sbu {
    /// SBUSW_CTRL encoding. Only MAX77779 includes the crossbar.
    pub const fn bits(self, crossbar: bool) -> u8 {
        match self {
            Self::Open => 0,
            Self::Uart => 0x12,
            Self::DisplayPort(_) if !crossbar => 9,
            Self::DisplayPort(Orientation::Cc1) => 0x80,
            Self::DisplayPort(Orientation::Cc2) => 0xc0,
        }
    }
}
