//! Device Management Service v1. [`Device::write`] and [`MacAddress::parse`]
//! cover GET_MAC_ADDRESS. The caller checks the sending peer and transaction.
//!
//! linux: drivers/net/wireless/cnss_utils/device_management_service_v01.{c,h}
//! and drivers/soc/qcom/icnss2/qmi.c icnss_qmi_get_dms_mac.
pub mod modem;
use crate::{
    Builder, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status, service,
};

/// QRTR service number.
pub const SERVICE: u32 = 2;
/// Service version.
pub const VERSION: u8 = 1;
/// Query a provisioned MAC address.
pub const GET_MAC_ADDRESS: u16 = 0x005c;
/// Maximum address size in octets.
pub const MAX_ADDRESS: u8 = 8;
/// DMS has no provisioned address for this device.
pub const NOT_PROVISIONED: u16 = 16;
/// Space for the largest reply including its QMI header.
pub const MAX_MESSAGE: usize = crate::HEADER + 19;

/// Device selector in a GET_MAC_ADDRESS request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Device {
    /// Wireless LAN.
    Wlan = 0,
    /// Bluetooth.
    Bluetooth = 1,
}

impl Device {
    /// Encode a request including its header.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, GET_MAC_ADDRESS))?;
        w.u32(1, self as u32)?;
        Ok(w.finish()?)
    }
    /// Decode a request.
    pub fn parse(msg: Message<'_>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, GET_MAC_ADDRESS)?;
        msg.validate(&[1], &[])?;
        match msg.u32(1)? {
            0 => Ok(Self::Wlan),
            1 => Ok(Self::Bluetooth),
            _ => Err(ServiceError::Value(1)),
        }
    }
}

/// Reply including its status and the optional counted address field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MacAddress<'a> {
    /// Common QMI response.
    pub status: Status,
    /// Device address as reported by DMS.
    pub address: Option<&'a [u8]>,
}

impl<'a> MacAddress<'a> {
    /// Decode a reply. This preserves both missing and zero-length addresses.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Response, GET_MAC_ADDRESS)?;
        msg.validate(&[RESPONSE], &[0x10])?;
        Ok(Self {
            status: msg.status()?,
            address: msg
                .get(0x10)?
                .map(|v| service::counted(v, 0x10, MAX_ADDRESS, 1))
                .transpose()?,
        })
    }
    /// Six-byte result of a successful transaction. The caller checks
    /// address policy, including whether a locally assigned address is valid.
    pub fn mac(self) -> Option<[u8; 6]> {
        if self.status.is_ok() {
            self.address?.try_into().ok()
        } else {
            None
        }
    }
    /// Encode a reply including its header.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(
            dst,
            Header::request(transaction, GET_MAC_ADDRESS).response(),
        )?;
        w.status(self.status)?;
        if let Some(address) = self.address {
            service::reserve_array(&mut w, 0x10, MAX_ADDRESS, 1, address.len())?
                .copy_from_slice(address);
        }
        Ok(w.finish()?)
    }
}
