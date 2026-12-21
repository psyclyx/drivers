//! NFCEE management and action notifications.
//! Linux: nci_nfcee_discover_ntf and nci_rf_nfcee_action_ntf.
//! AOSP: nci_snd_nfcee_discover, nci_proc_ee_management_{rsp,ntf}.
use crate::{
    Command, Error, op,
    params::{self, List},
};

/// NFCEE_DISCOVER requests use an explicit action only in NCI 1.
pub const fn discover(version: u8, enable: bool) -> Result<Command<'static>, Error> {
    let data: &[u8] = match (version >> 4, enable) {
        (1, true) => &[1],
        (1, false) => &[0],
        (2, true) => &[],
        _ => return Err(Error::Header),
    };
    Command::new(op::EE_DISCOVER, data)
}
/// NFCEE_MODE_SET_CMD parameters. NCI 2 requires a subsequent
/// NFCEE_MODE_SET_NTF status before treating a successful change as complete.
pub const fn mode(id: u8, active: bool) -> [u8; 2] {
    [id, active as u8]
}

/// NFCEE_DISCOVER_NTF.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Environment<'a> {
    /// Controller-assigned environment identifier.
    pub id: u8,
    /// Connection state, including vendor extensions.
    pub status: u8,
    /// Supported interface identifiers.
    pub interfaces: &'a [u8],
    /// Supplementary information TLVs.
    pub information: List<'a>,
}
impl<'a> Environment<'a> {
    /// Check both the interface count and the TLV count.
    pub fn parse(data: &'a [u8]) -> Result<Self, Error> {
        let (&[id, status], tail) = data.split_first_chunk::<2>().ok_or(Error::Length)?;
        let (interfaces, tail) = params::field(tail)?;
        let information = List::counted(tail)?;
        Ok(Self {
            id,
            status,
            interfaces,
            information,
        })
    }
    /// ATR bytes from supplementary information if present.
    pub fn atr(&self) -> Option<&'a [u8]> {
        self.information.clone().lookup(1)
    }
    /// HCI host ID, exactly one byte when present.
    pub fn host_id(&self) -> Result<Option<u8>, Error> {
        match self.information.clone().lookup(0xa0) {
            None => Ok(None),
            Some(&[id]) => Ok(Some(id)),
            _ => Err(Error::Length),
        }
    }
}
/// RF_NFCEE_ACTION_NTF. Keep selected application identifiers and
/// related action data out of logs.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Action<'a> {
    /// Environment performing the action.
    pub id: u8,
    /// Raw trigger identifier.
    pub trigger: u8,
    /// Trigger-specific data.
    pub data: &'a [u8],
}
impl<'a> Action<'a> {
    /// Validate the complete trigger field.
    pub fn parse(data: &'a [u8]) -> Result<Self, Error> {
        let (&[id, trigger], tail) = data.split_first_chunk::<2>().ok_or(Error::Length)?;
        let (data, rest) = params::field(tail)?;
        if !rest.is_empty() {
            return Err(Error::Length);
        }
        Ok(Self { id, trigger, data })
    }
}
