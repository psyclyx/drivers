//! Version-dependent initialization, including HCI and RF extensions.
//! AOSP: nfc_main.cc, nfc_enabled. Linux: nci_core_init_rsp_1 and _2.
use crate::{Error, Info, connection::Connection};
/// Full capabilities. Interface identifiers outside the common bitmap
/// remain accessible, including vendor extensions.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Init<'a> {
    /// Capabilities common to both versions.
    pub info: Info,
    /// NCI 2 static HCI connection if supported.
    pub hci: Option<Connection>,
    /// Maximum NFC-V frame size in NCI 2.
    pub nfc_v: Option<u16>,
    /// NCI 1 maximum size for large parameters.
    pub large: Option<u16>,
    /// NCI 1 manufacturer-specific data.
    pub vendor: Option<[u8; 4]>,
    /// Interfaces and associated extensions.
    pub interfaces: Interfaces<'a>,
}
/// One RF interface.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Interface<'a> {
    /// Interface identifier.
    pub id: u8,
    /// NCI 2 interface extensions.
    pub extensions: &'a [u8],
}
/// Validated supported interfaces.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Interfaces<'a> {
    bytes: &'a [u8],
    extended: bool,
    count: u8,
}
impl<'a> Iterator for Interfaces<'a> {
    type Item = Interface<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.count == 0 {
            return None;
        }
        let (&id, tail) = self.bytes.split_first()?;
        let (extensions, rest) = if self.extended {
            crate::params::field(tail).ok()?
        } else {
            (&[][..], tail)
        };
        self.bytes = rest;
        self.count -= 1;
        Some(Interface { id, extensions })
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = usize::from(self.count);
        (n, Some(n))
    }
}
impl ExactSizeIterator for Interfaces<'_> {}
impl core::iter::FusedIterator for Interfaces<'_> {}
impl<'a> Init<'a> {
    /// Decode exactly one successful CORE_INIT_RSP including status.
    /// In NCI 2 take the manufacturer from CORE_RESET_NTF.
    pub fn parse(version: u8, manufacturer: u8, payload: &'a [u8]) -> Result<Self, Error> {
        let (&status, rest) = payload.split_first().ok_or(Error::Length)?;
        if status != 0 {
            return Err(Error::Sequence);
        }
        let (feature, rest) = rest.split_first_chunk::<4>().ok_or(Error::Length)?;
        let features = u32::from_le_bytes(*feature);
        let (params, interfaces) = match version >> 4 {
            1 => {
                let (list, params) = crate::params::field(rest)?;
                if params.len() != 11 {
                    return Err(Error::Length);
                }
                (
                    params,
                    Interfaces {
                        bytes: list,
                        count: list.len() as u8,
                        extended: false,
                    },
                )
            }
            2 => {
                let (params, list) = rest.split_at_checked(9).ok_or(Error::Length)?;
                (
                    params,
                    Interfaces {
                        bytes: list,
                        count: params[8],
                        extended: true,
                    },
                )
            }
            _ => return Err(Error::Header),
        };
        let mut bits = 0u32;
        let mut check = interfaces.clone();
        for item in check.by_ref() {
            if item.id < 32 {
                bits |= 1 << item.id;
            }
        }
        if check.count != 0 || !check.bytes.is_empty() || params[3] == 0 {
            return Err(Error::Length);
        }
        let extra = u16::from_le_bytes([params[4], params[5]]);
        let mut init = Self {
            info: Info {
                version,
                manufacturer,
                features,
                max_connections: params[0],
                routing_size: u16::from_le_bytes([params[1], params[2]]),
                max_control: params[3],
                interfaces: bits,
            },
            hci: None,
            nfc_v: None,
            large: None,
            vendor: None,
            interfaces,
        };
        if init.interfaces.extended {
            init.nfc_v = Some(u16::from_le_bytes([params[6], params[7]]));
            if features & 8 != 0 {
                init.hci = Some(Connection::new(1, params[4], params[5])?);
            }
        } else {
            init.info.manufacturer = params[6];
            init.large = Some(extra);
            init.vendor = Some([params[7], params[8], params[9], params[10]]);
        }
        Ok(init)
    }
}
