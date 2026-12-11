//! Configuration: every bound and fixed delay with Linux's value, the
//! size limits, the flags Linux's device table selects, and the values
//! those flags resolve to at attach ([`Params`]).
//!
//! A USB function has no PCI identity, so there is no `Config::for_pci`.
//! Linux's table (`cdc_devs[]`) is keyed on the USB vendor/product ids
//! and the interface; [`Config::for_usb`] is the analogue: it fills a
//! `Config` from that key the way `for_pci` does from a PCI id, and is
//! `None` where Linux's table does not bind.

use core::time::Duration;

use hw::time::{ms, s, us};
use usb::wire::ch9::InterfaceDescriptor;

use crate::negotiate::Limits;
use crate::quirks::{self, CDC_NCM_INFO, DriverInfo, FilterPolicy, InfoFlags, NcmFlags};
use crate::wire::NtbFormat;

/// Every bound and fixed delay, with Linux's values. None of them is a
/// polled wait: the bounds are handed to the USB core (control messages)
/// or the host (cancels), which poll under them.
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
    /// Cancelling transfers and resetting a halted endpoint
    /// (`usbnet_terminate_urbs` waits for the unlinks; bounded here by
    /// the HCD's command timeout).
    pub cancel: Duration,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        ctrl_get: s(5),
        ctrl_set: s(5),
        init_settle: ms(10),
        tx_timer: us(400),
        throttle: ms(125),
        cancel: s(5),
    };
}

/// What the table's flags select, resolved once at attach
/// ([`Params::resolve`]); the driver reads these values, never the flags.
/// [`Config::info`] and [`Config::flags`] stay for display and
/// cross-reference with Linux.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Params {
    /// Toggle the data altsetting at bind to reset the function (not
    /// `CDC_MBIM_FLAG_AVOID_ALTSETTING_TOGGLE`).
    pub toggle_altsetting: bool,
    /// The NTB format asked for when the function offers both
    /// (`CDC_NCM_FLAG_PREFER_NTB32`; "use ndp16 by default").
    pub preferred_format: NtbFormat,
    /// Put the NDP after the datagrams (`CDC_NCM_FLAG_NDP_TO_END`).
    pub ndp_to_end: bool,
    /// End a packet-aligned NTB with a zero-length packet
    /// (`FLAG_SEND_ZLP` → `URB_ZERO_PACKET`) instead of padding it.
    pub zero_packet: bool,
    /// Carrier comes from the notification endpoint, which must exist
    /// (`FLAG_LINK_INTR`); otherwise the carrier is on from open.
    pub link_intr: bool,
    /// How the packet filter is set (`driver_info.set_rx_mode`).
    pub filter: FilterPolicy,
}

impl Params {
    /// The values `info` and `flags` select.
    #[must_use]
    pub const fn resolve(info: &DriverInfo, flags: NcmFlags) -> Self {
        Self {
            toggle_altsetting: !flags.contains(NcmFlags::AVOID_ALTSETTING_TOGGLE),
            preferred_format: if flags.contains(NcmFlags::PREFER_NTB32) {
                NtbFormat::Ntb32
            } else {
                NtbFormat::Ntb16
            },
            ndp_to_end: flags.contains(NcmFlags::NDP_TO_END),
            zero_packet: info.flags.contains(InfoFlags::SEND_ZLP),
            link_intr: info.flags.contains(InfoFlags::LINK_INTR),
            filter: info.filter,
        }
    }
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The USB core's configuration (control-message pauses, polling,
    /// SET_INTERFACE and CLEAR_HALT bounds).
    pub usb: usb::Config,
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
        usb: usb::Config::LINUX,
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

    /// The values this configuration's table flags select.
    #[must_use]
    pub const fn params(&self) -> Params {
        Params::resolve(&self.info, self.flags)
    }
}
