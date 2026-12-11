//! Configuration: every bound, fixed delay and retry count the core uses,
//! with Linux's values, and the enumeration policy switches
//! (`old_scheme_first`, `use_both_schemes`, `CONFIG_USB_FEW_INIT_RETRIES`).
//!
//! The USB core has no PCI identity of its own, so there is no
//! `Config::for_pci`; the host controller underneath has one. A kernel uses
//! [`Config::LINUX`] as is; tests shorten the timeouts.

use core::time::Duration;

use hw::Bound;
use hw::time::ms;

use crate::quirks::Quirks;

/// Every bounded wait and fixed delay, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// A standard GET request (`USB_CTRL_GET_TIMEOUT`, 5 s).
    pub ctrl_get: Duration,
    /// A standard SET request (`USB_CTRL_SET_TIMEOUT`, 5 s).
    pub ctrl_set: Duration,
    /// The first device-descriptor read (`initial_descriptor_timeout`, 5 s).
    pub initial_descriptor: Duration,
    /// SET_ADDRESS (`USB_CTRL_SET_TIMEOUT`, 5 s).
    pub set_address: Duration,
    /// SET_ADDRESS with `SHORT_SET_ADDRESS_REQ_TIMEOUT`
    /// (`USB_SHORT_SET_ADDRESS_REQ_TIMEOUT`, 500 ms).
    pub set_address_short: Duration,
    /// GET_STATUS of a hub or port (`USB_STS_TIMEOUT`, 1 s).
    pub hub_status: Duration,
    /// SET/CLEAR_FEATURE of a hub or port (1 s in `set_port_feature`).
    pub port_feature: Duration,
    /// CLEAR_TT_BUFFER (1 s in `hub_clear_tt_buffer`).
    pub tt_clear: Duration,
    /// Connection debounce: give up after `HUB_DEBOUNCE_TIMEOUT` (2000 ms),
    /// looking every `HUB_DEBOUNCE_STEP` (25 ms).
    pub debounce: Bound,
    /// Debounce stability requirement (`HUB_DEBOUNCE_STABLE`, 100 ms).
    pub debounce_stable: Duration,
    /// First wait after asserting reset on a root port
    /// (`HUB_ROOT_RESET_TIME`, 60 ms).
    pub root_reset: Duration,
    /// First wait after asserting reset on an external hub port
    /// (`HUB_SHORT_RESET_TIME`, 10 ms).
    pub short_reset: Duration,
    /// First wait after a warm (BH) reset (`HUB_BH_RESET_TIME`, 50 ms).
    pub bh_reset: Duration,
    /// Reset poll step after two short waits, and the first wait for a
    /// low-speed device (`HUB_LONG_RESET_TIME`, 200 ms).
    pub long_reset: Duration,
    /// Reset must complete within this (`HUB_RESET_TIMEOUT`, 800 ms).
    pub reset_timeout: Duration,
    /// Recovery after a reset: TRSTRCY 10 ms plus 40 extra (`hub_port_reset`).
    pub reset_recovery: Duration,
    /// Recovery with `USB_PORT_QUIRK_FAST_ENUM` (10 ms).
    pub reset_recovery_fast: Duration,
    /// Extra recovery for a hub with `HUB_SLOW_RESET` (100 ms).
    pub hub_slow_reset_extra: Duration,
    /// Let SET_ADDRESS settle (`hub_port_init`: `msleep(10)`).
    pub set_address_settle: Duration,
    /// Between GET_DESCRIPTOR attempts (`hub_port_init`: `msleep(100)`).
    pub descriptor_retry_gap: Duration,
    /// Between SET_ADDRESS attempts (`msleep(200)`).
    pub set_address_retry_gap: Duration,
    /// `DELAY_INIT` before the configuration read (200 ms).
    pub delay_init_config: Duration,
    /// `DELAY_INIT` after `hub_port_init` (2000 ms).
    pub delay_init_connect: Duration,
    /// Minimum power-on-to-power-good wait for an external hub
    /// (`hub_power_on_good_delay`, 100 ms).
    pub power_good_min: Duration,
    /// Cool-down after a port over-current change (`port_event`, 100 ms).
    pub port_overcurrent_cooldown: Duration,
    /// Cool-down after a hub over-current change (`hub_event`, 500 ms).
    pub hub_overcurrent_cooldown: Duration,
    /// Wait for an SS.Inactive link to detect disconnect (`port_event`,
    /// 20 ms, `DETECT_DISCONNECT_TRIES` times).
    pub inactive_link_detect: Duration,
    /// `DELAY_CTRL_MSG`: pause after every control message (`usb_control_msg`, 200 ms).
    pub delay_ctrl_msg: Duration,
    /// Polling interval for host completions while a transfer is
    /// outstanding (an interrupt-driven host wakes the future itself).
    pub event_poll: Duration,
    /// Polling interval for a hub's status-change endpoint when the host
    /// has no interrupt transfer running for it.
    pub hub_poll: Duration,
    /// One mass-storage command, CBW to CSW (the SCSI disk command
    /// timeout `SD_TIMEOUT`, 30 s, which is what bounds a BOT transfer in
    /// Linux: `usb_stor_msg_common` itself waits forever).
    pub storage_command: Duration,
    /// GET_MAX_LUN (`usb_stor_Bulk_max_lun`: `10*HZ`).
    pub storage_max_lun: Duration,
    /// Settle time after a Bulk-Only Mass Storage Reset before the halts
    /// are cleared (`usb_stor_reset_common`: `HZ*6`).
    pub storage_reset_settle: Duration,
    /// `US_FL_GO_SLOW`: pause before the data stage
    /// (`usb_stor_Bulk_transport`: `udelay(125)`).
    pub storage_go_slow: Duration,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        ctrl_get: Duration::from_secs(5),
        ctrl_set: Duration::from_secs(5),
        initial_descriptor: Duration::from_secs(5),
        set_address: Duration::from_secs(5),
        set_address_short: Duration::from_millis(500),
        hub_status: Duration::from_secs(1),
        port_feature: Duration::from_secs(1),
        tt_clear: Duration::from_secs(1),
        debounce: Bound::new(ms(2000), ms(25)),
        debounce_stable: Duration::from_millis(100),
        root_reset: Duration::from_millis(60),
        short_reset: Duration::from_millis(10),
        bh_reset: Duration::from_millis(50),
        long_reset: Duration::from_millis(200),
        reset_timeout: Duration::from_millis(800),
        reset_recovery: Duration::from_millis(50),
        reset_recovery_fast: Duration::from_millis(10),
        hub_slow_reset_extra: Duration::from_millis(100),
        set_address_settle: Duration::from_millis(10),
        descriptor_retry_gap: Duration::from_millis(100),
        set_address_retry_gap: Duration::from_millis(200),
        delay_init_config: Duration::from_millis(200),
        delay_init_connect: Duration::from_millis(2000),
        power_good_min: Duration::from_millis(100),
        port_overcurrent_cooldown: Duration::from_millis(100),
        hub_overcurrent_cooldown: Duration::from_millis(500),
        inactive_link_detect: Duration::from_millis(20),
        delay_ctrl_msg: Duration::from_millis(200),
        event_poll: Duration::from_micros(100),
        hub_poll: Duration::from_millis(1),
        storage_command: Duration::from_secs(30),
        storage_max_lun: Duration::from_secs(10),
        storage_reset_settle: Duration::from_secs(6),
        storage_go_slow: Duration::from_micros(125),
    };
}

/// Retry counts (`hub.c`: the normal set and the
/// `CONFIG_USB_FEW_INIT_RETRIES` set).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `PORT_RESET_TRIES`.
    pub port_reset: u8,
    /// `SET_ADDRESS_TRIES`.
    pub set_address: u8,
    /// `GET_DESCRIPTOR_TRIES`.
    pub get_descriptor: u8,
    /// `GET_MAXPACKET0_TRIES`.
    pub get_maxpacket0: u8,
    /// `PORT_INIT_TRIES`.
    pub port_init: u8,
    /// `DETECT_DISCONNECT_TRIES`.
    pub detect_disconnect: u8,
    /// `USB_STS_RETRIES`: GET_STATUS retries on timeout or stall.
    pub status: u8,
    /// `usb_get_descriptor`'s attempts (3).
    pub descriptor_read: u8,
    /// `get_hub_descriptor`'s attempts (3).
    pub hub_descriptor: u8,
    /// `hid_get_class_descriptor`'s attempts (4).
    pub class_descriptor: u8,
    /// Consecutive failed status-change transfers before a hub is marked
    /// for reset (`hub_irq`: `if ((++hub->nerrors < 10) || hub->error)`).
    pub hub_irq_errors: u8,
}

impl Retries {
    /// Without `CONFIG_USB_FEW_INIT_RETRIES`.
    pub const LINUX: Self = Self {
        port_reset: 5,
        set_address: 2,
        get_descriptor: 2,
        get_maxpacket0: 3,
        port_init: 4,
        detect_disconnect: 5,
        status: 5,
        descriptor_read: 3,
        hub_descriptor: 3,
        class_descriptor: 4,
        hub_irq_errors: 10,
    };
    /// With `CONFIG_USB_FEW_INIT_RETRIES`.
    pub const FEW: Self = Self {
        port_reset: 2,
        set_address: 1,
        get_descriptor: 1,
        get_maxpacket0: 1,
        ..Self::LINUX
    };
}

/// Enumeration policy switches.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EnumPolicy {
    /// Module parameter `old_scheme_first`: start with SET_ADDRESS, not
    /// the 64-byte descriptor read (default `false`).
    pub old_scheme_first: bool,
    /// Module parameter `use_both_schemes`: switch scheme for the second
    /// half of the retries (default `true`).
    pub use_both_schemes: bool,
    /// `CONFIG_USB_DEFAULT_PERSIST`.
    pub default_persist: bool,
    /// The host has the AMD Yangtze resume bug (`hcd->amd_resume_bug`).
    pub amd_resume_bug: bool,
    /// The dynamic quirk list entry (`quirks=` module parameter) to XOR in.
    pub dynamic_quirks: Quirks,
}

impl EnumPolicy {
    /// Linux's defaults.
    pub const LINUX: Self = Self {
        old_scheme_first: false,
        use_both_schemes: true,
        default_persist: true,
        amd_resume_bug: false,
        dynamic_quirks: Quirks::NONE,
    };

    /// Linux `use_new_scheme`: USB 3 devices never use it ("has been seen
    /// to cause enumeration failures"); otherwise the first half of
    /// `port_init` retries uses the preferred scheme and the second half
    /// the other one when `use_both_schemes`. `port_old_scheme` is
    /// `USB_PORT_QUIRK_OLD_SCHEME`.
    #[must_use]
    pub const fn use_new_scheme(
        &self,
        superspeed: bool,
        retry: u8,
        port_init_tries: u8,
        port_old_scheme: bool,
    ) -> bool {
        if superspeed {
            return false;
        }
        let old_first = self.old_scheme_first || port_old_scheme;
        if self.use_both_schemes && retry >= port_init_tries.div_ceil(2) {
            old_first
        } else {
            !old_first
        }
    }
}

/// Per-port quirks (`USB_PORT_QUIRK_*` in `include/linux/usb.h`), set by
/// firmware or sysfs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct PortQuirks {
    /// `USB_PORT_QUIRK_OLD_SCHEME`.
    pub old_scheme: bool,
    /// `USB_PORT_QUIRK_FAST_ENUM`: 10 ms reset recovery.
    pub fast_enum: bool,
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Wait bounds and delays.
    pub timeouts: Timeouts,
    /// Retry counts.
    pub retries: Retries,
    /// Enumeration policy.
    pub policy: EnumPolicy,
}

impl Config {
    /// Linux's defaults.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
        retries: Retries::LINUX,
        policy: EnumPolicy::LINUX,
    };
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scheme_selection_matches_hub_c() {
        let p = EnumPolicy::LINUX;
        // 4 tries: 0,1 new scheme; 2,3 old scheme.
        assert!(p.use_new_scheme(false, 0, 4, false));
        assert!(p.use_new_scheme(false, 1, 4, false));
        assert!(!p.use_new_scheme(false, 2, 4, false));
        assert!(!p.use_new_scheme(false, 3, 4, false));
        // SuperSpeed never.
        assert!(!p.use_new_scheme(true, 0, 4, false));
        // old_scheme_first flips the halves.
        let o = EnumPolicy {
            old_scheme_first: true,
            ..p
        };
        assert!(!o.use_new_scheme(false, 0, 4, false));
        assert!(o.use_new_scheme(false, 2, 4, false));
        // Port quirk does the same.
        assert!(!p.use_new_scheme(false, 0, 4, true));
        // Without use_both_schemes the first scheme is used throughout.
        let s = EnumPolicy {
            use_both_schemes: false,
            ..p
        };
        assert!(s.use_new_scheme(false, 3, 4, false));
        assert_eq!(Retries::FEW.port_reset, 2);
        assert_eq!(Retries::FEW.port_init, 4);
        assert_eq!(Timeouts::LINUX.reset_recovery, Duration::from_millis(50));
    }
}
