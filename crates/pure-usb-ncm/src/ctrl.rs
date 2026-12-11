//! Configuration: every bound and fixed delay with Linux's value, the
//! size limits, and the flags Linux's device table selects.
//!
//! A USB function has no PCI identity, so there is no `Config::for_pci`.
//! Linux's table (`cdc_devs[]`) is keyed on the USB vendor/product ids
//! and the interface; [`Config::for_usb`] is the analogue: it fills a
//! `Config` from that key the way `for_pci` does from a PCI id, and is
//! `None` where Linux's table does not bind.

use core::time::Duration;

use pure_usb::wire::ch9::InterfaceDescriptor;

use crate::negotiate::Limits;
use crate::quirks::{self, CDC_NCM_INFO, DriverInfo, NcmFlags};

/// Every bounded wait and fixed delay, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Timeouts {
    /// A class GET request (`usbnet_read_cmd`: `USB_CTRL_GET_TIMEOUT`, 5 s).
    pub ctrl_get: Duration,
    /// A class SET request (`usbnet_write_cmd`: `USB_CTRL_SET_TIMEOUT`, 5 s).
    pub ctrl_set: Duration,
    /// The pause between `cdc_ncm_init` and selecting the data
    /// altsetting (`usleep_range(10000, 20000)`: "some firmwares need a
    /// pause here", Sierra Wireless MC7455).
    pub init_settle: Duration,
    /// The tx coalescing timer (`CDC_NCM_TIMER_INTERVAL_USEC`, 400 µs):
    /// how long a caller lets a partly filled NTB wait for more frames.
    /// Linux re-arms it `Limits::tx_timer_pending` times while fewer than
    /// `Limits::restart_timer_datagrams` frames are queued.
    pub tx_timer: Duration,
    /// The pause before resubmitting after a bus error (`THROTTLE_JIFFIES`,
    /// `HZ/8`: 125 ms).
    pub throttle: Duration,
    /// Cancelling the endpoints at stop (`usbnet_terminate_urbs` waits
    /// for the unlinks; bounded here by the HCD's command timeout).
    pub cancel: Duration,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        ctrl_get: Duration::from_secs(5),
        ctrl_set: Duration::from_secs(5),
        init_settle: Duration::from_millis(10),
        tx_timer: Duration::from_micros(400),
        throttle: Duration::from_millis(125),
        cancel: Duration::from_secs(5),
    };
}

impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The USB core's configuration (control-message pauses, polling,
    /// SET_INTERFACE and CLEAR_HALT bounds).
    pub usb: pure_usb::Config,
    /// This driver's waits and delays.
    pub timeouts: Timeouts,
    /// Linux's size limits.
    pub limits: Limits,
    /// The `driver_info` Linux's table selected.
    pub info: DriverInfo,
    /// CDC-NCM driver flags (`drvflags`; `cdc_ncm_bind` passes 0, the
    /// Huawei and MBIM front-ends set them).
    pub flags: NcmFlags,
    /// Module parameter `prefer_mbim`: refuse a dual NCM/MBIM function so
    /// an MBIM driver can take it. Linux defaults it to true when
    /// `CONFIG_USB_NET_CDC_MBIM` is built; this workspace has no MBIM
    /// driver, so the default here is false and the NCM altsetting is used.
    pub prefer_mbim: bool,
    /// A requested rx NTB size (sysfs `rx_max`); `None`: Linux's initial
    /// `min(CDC_NCM_NTB_DEF_SIZE_RX, dwNtbInMaxSize)`.
    pub rx_max: Option<u32>,
    /// A requested tx NTB size (sysfs `tx_max`); `None`: Linux's initial
    /// `min(CDC_NCM_NTB_DEF_SIZE_TX, dwNtbOutMaxSize)`.
    pub tx_max: Option<u32>,
}

impl Config {
    /// Linux's defaults for a generic CDC-NCM function (`cdc_ncm_info`).
    pub const LINUX: Self = Self {
        usb: pure_usb::Config::LINUX,
        timeouts: Timeouts::LINUX,
        limits: Limits::LINUX,
        info: CDC_NCM_INFO,
        flags: NcmFlags::NONE,
        prefer_mbim: false,
        rx_max: None,
        tx_max: None,
    };

    /// Linux's defaults for the function at `intf` of device
    /// `vendor:product`, keyed as `cdc_devs[]` is; `None` when the table
    /// does not bind it.
    #[must_use]
    pub fn for_usb(vendor: u16, product: u16, intf: &InterfaceDescriptor) -> Option<Self> {
        quirks::driver_info(vendor, product, intf).map(|info| Self {
            info,
            ..Self::LINUX
        })
    }
}

impl Default for Config {
    fn default() -> Self {
        Self::LINUX
    }
}
