//! Wireless LAN Firmware Service v1 over QRTR. The codecs cover the
//! integrated WLAN boot and power protocol. Callers correlate peers and
//! transactions and retain ownership of calibration and board files.
//!
//! [`Request`] covers the command set except WLAN_CFG. That message uses
//! [`Configuration`] for typed input slices and [`ConfigView`] for borrowed
//! decoding. [`Response`] checks reply schemas and preserves QMI failures.
//! [`Indication`] decodes asynchronous firmware notifications.
//!
//! linux: drivers/net/wireless/cnss_utils/wlan_firmware_service_v01.{c,h},
//! drivers/soc/qcom/icnss2/qmi.c and ath10k/qmi{,_wlfw_v01}.c.
mod config;
mod file;
mod indication;
mod request;
mod response;

pub use config::{ConfigView, Configuration, Direction, Msi, Pipe, ServicePipe, Shadow};
pub use file::{Calibration, Fragment};
pub use indication::{Diagnostic, Indication, Pins, Restart};
pub use request::{Clients, HostCapabilities, Mode, Registration, Request};
pub use response::{
    Capabilities, Chip, DeviceMemory, Features, Firmware, Region, Regions, Reply, Response,
};

use crate::{Builder, Error, Message, ServiceError, ServiceResult};

/// QRTR service number.
pub const SERVICE: u32 = 0x45;
/// Service version.
pub const VERSION: u8 = 1;
/// Integrated WLAN instance.
pub const INSTANCE: u32 = 0;
/// Registered kernel client ID.
pub const CLIENT: u32 = 0x4b4e_454c;
/// Maximum chunk of board or calibration data in a single message.
pub const MAX_DATA: usize = 6144;
/// Space for any command or response in this profile, including the QMI header.
/// A calibration update reply can include the location extension.
pub const MAX_MESSAGE: usize = crate::HEADER + MAX_DATA + 44;
/// Space for a WLAN_CFG request including both shadow table versions.
pub const MAX_CONFIG: usize = crate::HEADER + 866;
/// Maximum number of copy engines.
pub const MAX_CE: u8 = 12;
/// Maximum number of service routes.
pub const MAX_SERVICES: u8 = 24;
/// Maximum number of register pairs.
pub const MAX_SHADOW: u8 = 24;
/// Maximum number of shadow addresses.
pub const MAX_SHADOW_V2: u8 = 36;
/// Maximum number of calibration temperature indices.
pub const MAX_CAL: u8 = 5;
/// Maximum number of restricted memory regions.
pub const MAX_REGIONS: u8 = 2;

/// Service message numbers.
pub mod id {
    /// Subscribe to firmware indications.
    pub const IND_REGISTER: u16 = 0x20;
    /// Firmware has completed boot.
    pub const FW_READY: u16 = 0x21;
    /// Select operating mode.
    pub const WLAN_MODE: u16 = 0x22;
    /// Install copy engine and service routing configuration.
    pub const WLAN_CFG: u16 = 0x23;
    /// Request device and firmware identity.
    pub const CAP: u16 = 0x24;
    /// Download a board-data fragment.
    pub const BDF_DOWNLOAD: u16 = 0x25;
    /// Report available calibration files.
    pub const CAL_REPORT: u16 = 0x26;
    /// Download calibration data to the device.
    pub const CAL_DOWNLOAD: u16 = 0x27;
    /// Firmware requests a calibration file.
    pub const INITIATE_CAL_DOWNLOAD: u16 = 0x28;
    /// Fetch a calibration file fragment.
    pub const CAL_UPDATE: u16 = 0x29;
    /// Firmware has new calibration data.
    pub const INITIATE_CAL_UPDATE: u16 = 0x2a;
    /// Firmware has initialized shared memory.
    pub const MSA_READY_IND: u16 = 0x2b;
    /// Pin connection test results.
    pub const PIN_CONNECT_RESULT: u16 = 0x2c;
    /// Describe the modem shared area.
    pub const MSA_INFO: u16 = 0x2d;
    /// Host has granted shared memory access.
    pub const MSA_READY: u16 = 0x2e;
    /// Select firmware logging.
    pub const INI: u16 = 0x2f;
    /// Report battery voltage.
    pub const VBATT: u16 = 0x32;
    /// Set provisioned WLAN MAC.
    pub const MAC_ADDR: u16 = 0x33;
    /// Report host capabilities.
    pub const HOST_CAP: u16 = 0x34;
    /// Firmware memory ready.
    pub const FW_MEM_READY: u16 = 0x37;
    /// Firmware initialization complete.
    pub const FW_INIT_DONE: u16 = 0x38;
    /// Firmware subsystem restart pending.
    pub const REJUVENATE: u16 = 0x39;
    /// Acknowledge firmware restart.
    pub const REJUVENATE_ACK: u16 = 0x3a;
    /// Read or update feature selection.
    pub const DYNAMIC_FEATURE_MASK: u16 = 0x3b;
    /// Crystal oscillator calibration.
    pub const XO_CAL: u16 = 0x3d;
    /// Calibration complete.
    pub const CAL_DONE: u16 = 0x3e;
    /// Report modem shutdown.
    pub const SHUTDOWN: u16 = 0x43;
    /// Request antenna ownership.
    pub const ANTENNA_SWITCH: u16 = 0x47;
    /// Change antenna grant.
    pub const ANTENNA_GRANT: u16 = 0x48;
    /// Request or release an SoC wake vote.
    pub const SOC_WAKE: u16 = 0x4f;
    /// Enter or exit low power.
    pub const POWER_SAVE: u16 = 0x50;
    /// Select the subsystem restart level.
    pub const SUBSYS_RESTART_LEVEL: u16 = 0x55;
}
/// Firmware status flags returned during registration.
pub mod status {
    /// Firmware already has a client registration.
    pub const ALREADY_REGISTERED: u64 = 1;
    /// Firmware ready.
    pub const FW_READY: u64 = 2;
    /// Shared area ready.
    pub const MSA_READY: u64 = 4;
    /// Firmware memory ready.
    pub const FW_MEM_READY: u64 = 8;
    /// Firmware initialization complete.
    pub const FW_INIT_DONE: u64 = 16;
}

fn number<const N: usize, T>(
    msg: Message<'_>,
    tag: u8,
    decode: impl FnOnce([u8; N]) -> T,
) -> ServiceResult<Option<T>> {
    msg.get(tag)?
        .map(|v| Ok(decode(v.try_into().map_err(|_| Error::Width(tag))?)))
        .transpose()
}
fn boolean(msg: Message<'_>, tag: u8) -> ServiceResult<Option<bool>> {
    match number(msg, tag, u8::from_le_bytes)? {
        None => Ok(None),
        Some(0) => Ok(Some(false)),
        Some(1) => Ok(Some(true)),
        Some(_) => Err(ServiceError::Value(tag)),
    }
}
fn put_flag(w: &mut Builder<'_>, tag: u8, flag: Option<bool>) -> ServiceResult<()> {
    if let Some(flag) = flag {
        w.u8(tag, u8::from(flag))?;
    }
    Ok(())
}
fn string(bytes: &[u8], tag: u8, max: usize) -> ServiceResult<&[u8]> {
    if bytes.len() > max || bytes.contains(&0) {
        return Err(ServiceError::Value(tag));
    }
    Ok(bytes)
}
fn get_string(msg: Message<'_>, tag: u8, max: usize) -> ServiceResult<Option<&[u8]>> {
    msg.get(tag)?.map(|v| string(v, tag, max)).transpose()
}
fn put_string(w: &mut Builder<'_>, tag: u8, value: Option<&[u8]>, max: usize) -> ServiceResult<()> {
    if let Some(v) = value {
        w.bytes(tag, string(v, tag, max)?)?;
    }
    Ok(())
}
