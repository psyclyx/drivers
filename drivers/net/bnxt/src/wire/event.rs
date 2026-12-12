//! Firmware async events as data (`hsi.h` `ASYNC_EVENT_CMPL_EVENT_ID_*`
//! and their data words; `bnxt.c` `bnxt_async_event_process()`,
//! `bnxt_async_events_arr[]`).

use super::cmpl::AsyncCmpl;

/// `ASYNC_EVENT_CMPL_EVENT_ID_*` this driver names.
pub mod id {
    /// `LINK_STATUS_CHANGE`.
    pub const LINK_STATUS_CHANGE: u16 = 0x0;
    /// `LINK_SPEED_CHANGE`.
    pub const LINK_SPEED_CHANGE: u16 = 0x2;
    /// `PORT_CONN_NOT_ALLOWED`.
    pub const PORT_CONN_NOT_ALLOWED: u16 = 0x4;
    /// `LINK_SPEED_CFG_CHANGE`.
    pub const LINK_SPEED_CFG_CHANGE: u16 = 0x6;
    /// `PORT_PHY_CFG_CHANGE`.
    pub const PORT_PHY_CFG_CHANGE: u16 = 0x7;
    /// `RESET_NOTIFY`.
    pub const RESET_NOTIFY: u16 = 0x8;
    /// `ERROR_RECOVERY`.
    pub const ERROR_RECOVERY: u16 = 0x9;
    /// `PF_DRVR_UNLOAD`.
    pub const PF_DRVR_UNLOAD: u16 = 0x20;
    /// `VF_CFG_CHANGE`.
    pub const VF_CFG_CHANGE: u16 = 0x33;
    /// `DEBUG_NOTIFICATION`.
    pub const DEBUG_NOTIFICATION: u16 = 0x37;
}

/// The events this driver registers for (Linux `bnxt_async_events_arr[]`
/// minus the PTP, ring-monitor, echo and debug-buffer ones it does not
/// handle; `ERROR_RECOVERY` only with the capability).
pub const REGISTERED: [u16; 9] = [
    id::LINK_STATUS_CHANGE,
    id::LINK_SPEED_CHANGE,
    id::PF_DRVR_UNLOAD,
    id::PORT_CONN_NOT_ALLOWED,
    id::VF_CFG_CHANGE,
    id::LINK_SPEED_CFG_CHANGE,
    id::PORT_PHY_CFG_CHANGE,
    id::RESET_NOTIFY,
    id::ERROR_RECOVERY,
];

/// RESET_NOTIFY reason codes (`..._EVENT_DATA1_REASON_CODE_*`, bits 8..15).
pub mod reset_reason {
    /// `MANAGEMENT_RESET_REQUEST`.
    pub const MANAGEMENT: u8 = 0x1;
    /// `FW_EXCEPTION_FATAL`.
    pub const FW_EXCEPTION_FATAL: u8 = 0x2;
    /// `FW_EXCEPTION_NON_FATAL`.
    pub const FW_EXCEPTION_NON_FATAL: u8 = 0x3;
    /// `FAST_RESET`.
    pub const FAST_RESET: u8 = 0x4;
    /// `FW_ACTIVATION`.
    pub const FW_ACTIVATION: u8 = 0x5;
}

/// `BNXT_DFLT_FW_RST_MIN_DSECS`.
pub const DFLT_FW_RST_MIN_DSECS: u16 = 20;
/// `BNXT_DFLT_FW_RST_MAX_DSECS`.
pub const DFLT_FW_RST_MAX_DSECS: u16 = 60;

/// An async event, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AsyncEvent {
    /// The link went up or down, changed speed, or its configuration
    /// changed: query it again (`BNXT_LINK_CHNG_SP_EVENT`).
    Link {
        /// The event id.
        id: u16,
        /// LINK_STATUS_CHANGE's `LINK_CHANGE` bit (up), when that is the id.
        up: Option<bool>,
    },
    /// The firmware will reset (`RESET_NOTIFY`).
    ResetNotify {
        /// `REASON_CODE`.
        reason: u8,
        /// `FW_EXCEPTION_FATAL`.
        fatal: bool,
        /// `FW_ACTIVATION`.
        activation: bool,
        /// Minimum wait before the firmware is back, deciseconds
        /// (`timestamp_lo`, default 2 s).
        min_dsecs: u16,
        /// Maximum wait, deciseconds (`timestamp_hi`, default 6 s).
        max_dsecs: u16,
    },
    /// The firmware turned the driver's recovery watchdog on or off
    /// (`ERROR_RECOVERY`).
    ErrorRecovery {
        /// `RECOVERY_ENABLED`.
        enabled: bool,
        /// `MASTER_FUNC`: this function performs the reset.
        primary: bool,
    },
    /// The PF driver unloaded (`PF_DRVR_UNLOAD`).
    PfDriverUnload,
    /// The port's module is not allowed (`PORT_CONN_NOT_ALLOWED`).
    PortConnNotAllowed {
        /// `port_id` (data1 bits 0..15).
        port: u16,
    },
    /// Anything else, raw.
    Other(AsyncCmpl),
}

impl AsyncEvent {
    /// Decode (pure).
    #[must_use]
    pub const fn decode(c: &AsyncCmpl) -> Self {
        match c.event_id {
            id::LINK_STATUS_CHANGE => Self::Link {
                id: c.event_id,
                up: Some(c.data1 & 1 != 0),
            },
            id::LINK_SPEED_CHANGE | id::LINK_SPEED_CFG_CHANGE | id::PORT_PHY_CFG_CHANGE => {
                Self::Link {
                    id: c.event_id,
                    up: None,
                }
            }
            id::RESET_NOTIFY => {
                let reason = ((c.data1 >> 8) & 0xff) as u8;
                Self::ResetNotify {
                    reason,
                    fatal: reason == reset_reason::FW_EXCEPTION_FATAL,
                    activation: reason == reset_reason::FW_ACTIVATION,
                    min_dsecs: if c.timestamp_lo == 0 {
                        DFLT_FW_RST_MIN_DSECS
                    } else {
                        c.timestamp_lo as u16
                    },
                    max_dsecs: if c.timestamp_hi == 0 {
                        DFLT_FW_RST_MAX_DSECS
                    } else {
                        c.timestamp_hi
                    },
                }
            }
            id::ERROR_RECOVERY => Self::ErrorRecovery {
                enabled: c.data1 & 0x2 != 0,
                primary: c.data1 & 0x1 != 0,
            },
            id::PF_DRVR_UNLOAD => Self::PfDriverUnload,
            id::PORT_CONN_NOT_ALLOWED => Self::PortConnNotAllowed {
                port: c.data1 as u16,
            },
            _ => Self::Other(*c),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ev(event_id: u16, data1: u32, lo: u8, hi: u16) -> AsyncCmpl {
        AsyncCmpl {
            event_id,
            data1,
            data2: 0,
            timestamp_lo: lo,
            timestamp_hi: hi,
        }
    }

    #[test]
    fn reset_notify_defaults_and_reasons() {
        assert_eq!(
            AsyncEvent::decode(&ev(id::RESET_NOTIFY, 0x0200, 0, 0)),
            AsyncEvent::ResetNotify {
                reason: 2,
                fatal: true,
                activation: false,
                min_dsecs: 20,
                max_dsecs: 60
            }
        );
        let AsyncEvent::ResetNotify {
            activation,
            min_dsecs,
            max_dsecs,
            ..
        } = AsyncEvent::decode(&ev(id::RESET_NOTIFY, 0x0500, 5, 100))
        else {
            panic!()
        };
        assert!(activation);
        assert_eq!((min_dsecs, max_dsecs), (5, 100));
    }

    #[test]
    fn link_and_recovery() {
        assert_eq!(
            AsyncEvent::decode(&ev(id::LINK_STATUS_CHANGE, 1, 0, 0)),
            AsyncEvent::Link {
                id: 0,
                up: Some(true)
            }
        );
        assert_eq!(
            AsyncEvent::decode(&ev(id::ERROR_RECOVERY, 3, 0, 0)),
            AsyncEvent::ErrorRecovery {
                enabled: true,
                primary: true
            }
        );
        assert!(matches!(
            AsyncEvent::decode(&ev(0x40, 0, 0, 0)),
            AsyncEvent::Other(_)
        ));
    }
}
