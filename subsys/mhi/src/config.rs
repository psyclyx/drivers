//! What a controller driver tells the MHI core about its device: plain
//! `const` tables of channels and event rings (`struct
//! mhi_channel_config`, `struct mhi_event_config`, `struct
//! mhi_controller_config` of `include/linux/mhi.h`), checked the way
//! `parse_ch_cfg()`/`parse_ev_cfg()` check them, and the firmware load
//! type (`enum mhi_fw_load_type`, `mhi_fw_load_type_get()` in `boot.c`).
//!
//! ```
//! use mhi::config::{ChannelConfig, ControllerConfig, Dir, ErType, EventConfig, ee_mask};
//!
//! // ath11k's QCA6390 table (`ath11k/mhi.c`).
//! const CHANNELS: &[ChannelConfig] = &[
//!     ChannelConfig { num: 20, name: "IPCR", num_elements: 64, event_ring: 1, dir: Dir::ToDevice, ee_mask: ee_mask::AMSS, ..ChannelConfig::DEFAULT },
//!     ChannelConfig { num: 21, name: "IPCR", num_elements: 64, event_ring: 1, dir: Dir::FromDevice, ee_mask: ee_mask::AMSS, ..ChannelConfig::DEFAULT },
//! ];
//! const EVENTS: &[EventConfig] = &[
//!     EventConfig { num_elements: 32, irq: 1, data_type: ErType::Ctrl, ..EventConfig::DEFAULT },
//!     EventConfig { num_elements: 256, irq_moderation_ms: 1, irq: 2, ..EventConfig::DEFAULT },
//! ];
//! const QCA6390: ControllerConfig = ControllerConfig {
//!     max_channels: 128, timeout_ms: 2000, ready_timeout_ms: None, buf_len: 8192, m2_no_db: false,
//!     channels: CHANNELS, events: EVENTS,
//! };
//! assert!(QCA6390.validate().is_ok());
//! ```

use crate::error::{Invalid, Unsupported};
use crate::wire::Ee;

/// `enum mhi_ch_ee_mask`: the EEs a channel may be used in.
pub mod ee_mask {
    use crate::wire::Ee;
    /// `MHI_CH_EE_PBL`.
    pub const PBL: u32 = Ee::PBL.mask();
    /// `MHI_CH_EE_SBL`.
    pub const SBL: u32 = Ee::SBL.mask();
    /// `MHI_CH_EE_AMSS`.
    pub const AMSS: u32 = Ee::AMSS.mask();
    /// `MHI_CH_EE_RDDM`.
    pub const RDDM: u32 = Ee::RDDM.mask();
    /// `MHI_CH_EE_PTHRU`.
    pub const PTHRU: u32 = Ee::PTHRU.mask();
    /// `MHI_CH_EE_WFW`.
    pub const WFW: u32 = Ee::WFW.mask();
    /// `MHI_CH_EE_EDL`.
    pub const EDL: u32 = Ee::EDL.mask();
}

/// A channel's direction (`enum dma_data_direction` of the config; its
/// `chtype` when the config leaves `type` unset).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dir {
    /// `DMA_TO_DEVICE`: uplink, host to device.
    ToDevice,
    /// `DMA_FROM_DEVICE`: downlink, device to host.
    FromDevice,
}

impl Dir {
    /// The channel context `chtype` (`MHI_CH_TYPE_OUTBOUND`/`INBOUND`).
    #[must_use]
    pub const fn chtype(self) -> u32 {
        match self {
            Self::ToDevice => crate::wire::types::chtype::OUTBOUND,
            Self::FromDevice => crate::wire::types::chtype::INBOUND,
        }
    }
}

/// `enum mhi_db_brst_mode`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DbMode {
    /// `MHI_DB_BRST_DISABLE`: ring the doorbell on every update.
    Disable = 2,
    /// `MHI_DB_BRST_ENABLE`: ring once, then only after the device asks
    /// (`MHI_EV_CC_OOB`/`DB_MODE`).
    Enable = 3,
}

/// `enum mhi_er_data_type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ErType {
    /// `MHI_ER_DATA`: client data only.
    Data,
    /// `MHI_ER_CTRL`: MHI control (state, EE, command completions) and data.
    Ctrl,
}

/// `struct mhi_channel_config`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChannelConfig {
    /// `num`: the channel number (`< max_channels`).
    pub num: u32,
    /// `name` (what clients match on: "IPCR", "QMI", ..).
    pub name: &'static str,
    /// `num_elements`: transfer ring elements.
    pub num_elements: u32,
    /// `event_ring`: the event ring its completions arrive on.
    pub event_ring: u32,
    /// `dir`.
    pub dir: Dir,
    /// `ee_mask` ([`ee_mask`]).
    pub ee_mask: u32,
    /// `pollcfg`.
    pub pollcfg: u32,
    /// `doorbell`.
    pub doorbell: DbMode,
    /// `lpm_notify`.
    pub lpm_notify: bool,
    /// `offload_channel` (not supported: the core manages every ring).
    pub offload: bool,
    /// `doorbell_mode_switch`.
    pub doorbell_mode_switch: bool,
    /// `wake_capable`.
    pub wake_capable: bool,
}

impl ChannelConfig {
    /// Every field zero or off, burst mode disabled; fill the rest with
    /// struct update syntax.
    pub const DEFAULT: Self = Self {
        num: 0,
        name: "",
        num_elements: 0,
        event_ring: 0,
        dir: Dir::ToDevice,
        ee_mask: 0,
        pollcfg: 0,
        doorbell: DbMode::Disable,
        lpm_notify: false,
        offload: false,
        doorbell_mode_switch: false,
        wake_capable: false,
    };
}

/// `struct mhi_event_config`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EventConfig {
    /// `num_elements`.
    pub num_elements: u32,
    /// `irq_moderation_ms` (the context's `INTMODT`).
    pub irq_moderation_ms: u32,
    /// `irq`: the MSI vector (the context's `msivec`).
    pub irq: u32,
    /// `channel`: a dedicated channel, or `None` (`U32_MAX`).
    pub channel: Option<u32>,
    /// `mode`.
    pub mode: DbMode,
    /// `data_type`.
    pub data_type: ErType,
    /// `hardware_event`.
    pub hardware: bool,
    /// `client_managed`.
    pub client_managed: bool,
    /// `offload_channel` (not supported).
    pub offload: bool,
}

impl EventConfig {
    /// A software data ring, burst mode disabled, no moderation.
    pub const DEFAULT: Self = Self {
        num_elements: 0,
        irq_moderation_ms: 0,
        irq: 0,
        channel: None,
        mode: DbMode::Disable,
        data_type: ErType::Data,
        hardware: false,
        client_managed: false,
        offload: false,
    };
}

/// `struct mhi_controller_config`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControllerConfig {
    /// `max_channels`: the channel context array length.
    pub max_channels: u32,
    /// `timeout_ms`: Linux's bound for every MHI wait.
    pub timeout_ms: u32,
    /// `ready_timeout_ms`: a longer bound for READY and mission mode.
    pub ready_timeout_ms: Option<u32>,
    /// `buf_len`: the default client buffer length.
    pub buf_len: u32,
    /// `m2_no_db`: the device must be out of M2 before any doorbell but the
    /// wake one is written.
    pub m2_no_db: bool,
    /// `ch_cfg`.
    pub channels: &'static [ChannelConfig],
    /// `event_cfg`.
    pub events: &'static [EventConfig],
}

impl ControllerConfig {
    /// `parse_ch_cfg()` and `parse_ev_cfg()`: every channel numbered below
    /// `max_channels`, with elements and an existing event ring; every
    /// event ring with elements (at least two) and a valid dedicated
    /// channel; no offload rings (the core would not manage them).
    pub const fn validate(&self) -> Result<(), crate::Error> {
        let mut i = 0;
        while i < self.channels.len() {
            let c = &self.channels[i];
            if c.num >= self.max_channels || c.num >= 256 {
                return Err(crate::Error::Invalid(Invalid::ChannelNumber {
                    chan: c.num,
                    max: self.max_channels,
                }));
            }
            if c.num_elements < 2 {
                return Err(crate::Error::Invalid(Invalid::NoElements { ring: c.num }));
            }
            if c.event_ring as usize >= self.events.len() {
                return Err(crate::Error::Invalid(Invalid::EventRing {
                    chan: c.num,
                    ring: c.event_ring,
                }));
            }
            if c.offload {
                return Err(crate::Error::Unsupported(Unsupported::Offload));
            }
            i += 1;
        }
        let mut i = 0;
        while i < self.events.len() {
            let e = &self.events[i];
            if e.num_elements < 2 {
                return Err(crate::Error::Invalid(Invalid::NoElements {
                    ring: i as u32,
                }));
            }
            if let Some(ch) = e.channel
                && ch >= self.max_channels
            {
                return Err(crate::Error::Invalid(Invalid::ChannelNumber {
                    chan: ch,
                    max: self.max_channels,
                }));
            }
            if e.offload {
                return Err(crate::Error::Unsupported(Unsupported::Offload));
            }
            i += 1;
        }
        Ok(())
    }

    /// `hw_ev_rings`: event rings marked `hardware_event`.
    #[must_use]
    pub const fn hw_event_rings(&self) -> u32 {
        let mut n = 0;
        let mut i = 0;
        while i < self.events.len() {
            if self.events[i].hardware {
                n += 1;
            }
            i += 1;
        }
        n
    }

    /// The configured channel `num`, if any.
    #[must_use]
    pub const fn channel(&self, num: u32) -> Option<&ChannelConfig> {
        let mut i = 0;
        while i < self.channels.len() {
            if self.channels[i].num == num {
                return Some(&self.channels[i]);
            }
            i += 1;
        }
        None
    }
}

/// `enum mhi_fw_load_type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FwLoad {
    /// `MHI_FW_LOAD_BHI`: the whole image over BHI in PBL.
    Bhi,
    /// `MHI_FW_LOAD_BHIE`: the whole image over BHIe in PBL.
    Bhie,
    /// `MHI_FW_LOAD_FBC`: the SBL over BHI in PBL, then the image over
    /// BHIe once the device reports SBL (`fbc_download`).
    Fbc,
}

impl FwLoad {
    /// `mhi_fw_load_type_get()`.
    #[must_use]
    pub const fn of(fbc_download: bool, seg_len: u32) -> Self {
        if fbc_download {
            Self::Fbc
        } else if seg_len != 0 {
            Self::Bhie
        } else {
            Self::Bhi
        }
    }
    /// Does this load use BHIe at all?
    #[must_use]
    pub const fn uses_bhie(self) -> bool {
        !matches!(self, Self::Bhi)
    }
}

/// May channel `c` be used in EE `ee`? (`BIT(mhi_cntrl->ee) & mhi_chan->ee_mask`)
#[must_use]
pub const fn channel_allowed(c: &ChannelConfig, ee: Ee) -> bool {
    c.ee_mask & ee.mask() != 0
}

#[cfg(test)]
mod tests {
    use super::*;

    const CH: &[ChannelConfig] = &[ChannelConfig {
        num: 20,
        num_elements: 4,
        event_ring: 1,
        ..ChannelConfig::DEFAULT
    }];
    const EV: &[EventConfig] = &[
        EventConfig {
            num_elements: 4,
            data_type: ErType::Ctrl,
            ..EventConfig::DEFAULT
        },
        EventConfig {
            num_elements: 4,
            hardware: true,
            ..EventConfig::DEFAULT
        },
    ];

    #[test]
    fn validates_like_parse_cfg() {
        let ok = ControllerConfig {
            max_channels: 30,
            timeout_ms: 1,
            ready_timeout_ms: None,
            buf_len: 0,
            m2_no_db: false,
            channels: CH,
            events: EV,
        };
        assert!(ok.validate().is_ok());
        assert_eq!(ok.hw_event_rings(), 1);
        assert!(ok.channel(20).is_some() && ok.channel(21).is_none());
        let bad = ControllerConfig {
            max_channels: 20,
            ..ok
        };
        assert!(matches!(
            bad.validate(),
            Err(crate::Error::Invalid(Invalid::ChannelNumber {
                chan: 20,
                max: 20
            }))
        ));
        let bad = ControllerConfig {
            events: &EV[..1],
            ..ok
        };
        assert!(bad.validate().is_err());
        assert_eq!(FwLoad::of(true, 0), FwLoad::Fbc);
        assert_eq!(FwLoad::of(false, 4096), FwLoad::Bhie);
        assert_eq!(FwLoad::of(false, 0), FwLoad::Bhi);
        assert!(!channel_allowed(&CH[0], Ee::PBL));
    }
}
