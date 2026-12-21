//! Host topology and remote wake policy.
//! linux: `xhci-exynos.c` xhci_exynos_allow_suspend_by_descriptor,
//! xhci_exynos_scan_roothub and xhci_exynos_set_port.
use usb::{
    config::Configuration,
    wire::ch9::{ConfigDescriptor, Speed, class},
};

/// Port in the host snapshot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Port {
    /// Both root hubs empty.
    Empty,
    /// Directly attached low, full or high speed device.
    Usb2,
    /// Directly attached SuperSpeed or faster device.
    Usb3,
    /// A hub, possibly with downstream children.
    Hub,
    /// Billboard function of an alternate-mode accessory.
    Billboard,
}

/// One configured peripheral. Include all descendants of external hubs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Peripheral {
    /// Kind and speed.
    pub port: Port,
    /// At least one audio interface.
    pub audio: bool,
    /// Device and caller policy allow autosuspend.
    pub autosuspend: bool,
}
impl Peripheral {
    /// Examine all interfaces in the active configuration. A trusted
    /// caller may whitelist additional devices. Truncation prevents
    /// automatic suspension by descriptor.
    #[must_use]
    pub fn configured<const I: usize, const E: usize, const R: usize>(
        speed: Speed,
        device_class: u8,
        cfg: &Configuration<I, E, R>,
        exception: bool,
    ) -> Self {
        let hub = device_class == class::HUB || cfg.find_class(class::HUB).is_some();
        let audio = cfg.find_class(1).is_some();
        let port = if hub {
            Port::Hub
        } else if device_class == 0x11 || cfg.find_class(0x11).is_some() {
            Port::Billboard
        } else if speed.is_superspeed() {
            Port::Usb3
        } else {
            Port::Usb2
        };
        let remote = cfg.desc.attributes & ConfigDescriptor::ATT_WAKEUP != 0;
        Self {
            port,
            audio,
            autosuspend: exception || ((hub || audio) && remote && cfg.overflow == 0),
        }
    }
}

/// Aggregate for one controller. Recompute on attach, detach and
/// configuration changes. Root devices determine PHY use. Descendants
/// contribute to the shared wake lock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Topology {
    ports: u8,
    blocks_sleep: bool,
    audio: bool,
    root_audio: bool,
}
impl Topology {
    /// No configured peripherals.
    pub const EMPTY: Self = Self {
        ports: 0,
        blocks_sleep: false,
        audio: false,
        root_audio: false,
    };
    /// Account for one configured peripheral. Set `direct` if its
    /// parent is a root hub.
    pub fn add(&mut self, device: Peripheral, direct: bool) {
        self.blocks_sleep |= !device.autosuspend;
        self.audio |= device.audio;
        if direct {
            self.ports |= 1 << device.port as u8;
            self.root_audio |= device.audio;
        }
    }
    const fn has(self, port: Port) -> bool {
        self.ports & (1 << port as u8) != 0
    }
    /// No child blocks retention.
    #[must_use]
    pub const fn autosuspend(self) -> bool {
        !self.blocks_sleep
    }
    /// Power off the unused SuperSpeed root port only with USB2
    /// peripherals and no other root users.
    #[must_use]
    pub const fn usb2_only(self) -> bool {
        self.ports == 1 << Port::Usb2 as u8
    }
    /// Audio on USB2 alone can release an unshared combo PHY.
    #[must_use]
    pub const fn drop_pipe(self) -> bool {
        self.usb2_only() && self.root_audio
    }
    /// All attached peripherals allow processor sleep, and a direct
    /// or downstream audio device is present. The remote audio owner
    /// must confirm actual activity and retained DMA separately.
    #[must_use]
    pub const fn allows_offload(self) -> bool {
        self.autosuspend()
            && self.audio
            && (self.has(Port::Usb2) || self.has(Port::Usb3) || self.has(Port::Hub))
    }
    /// Request HS wake assistance for hubs or USB2 peripherals.
    #[must_use]
    pub const fn hs_wake(self) -> bool {
        self.has(Port::Usb2) || self.has(Port::Hub)
    }
}

/// Remote wake assistance for retained suspend. The provider configures
/// these lines on the PHY and routes their interrupts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Wake {
    /// High-speed link assist.
    pub hs: bool,
    /// U3 assist and optional overlap detection.
    pub u3: Option<bool>,
}
impl Wake {
    /// No PHY assistance.
    pub const NONE: Self = Self {
        hs: false,
        u3: None,
    };
    /// Host HS policy plus a caller-selected U3 detector.
    #[must_use]
    pub const fn host(topology: Topology, u3: Option<bool>) -> Self {
        Self {
            hs: topology.hs_wake(),
            u3,
        }
    }
}
