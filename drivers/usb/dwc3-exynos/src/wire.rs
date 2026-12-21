//! IP revision ranges, connector allocation and xHCI handoff.
use crate::{Invalid, Result};
use dp::{Lanes, alt::Pin};
use usb::wire::ch9::Speed;
use usb_pd::typec::Orientation;

/// DMA aperture of this integration. Apply to control and payload mappings.
pub const DMA_BITS: u8 = 36;

/// Core revision relevant to the Exynos integration.
/// linux: `core-exynos.h` and `dwc3-exynos.c` dwc3_core_config.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Version {
    /// GSNPSID of a DWC_usb3 core.
    Dwc3(u32),
    /// VER_NUMBER of a DWC_usb31 core.
    Dwc31(u32),
}
impl Version {
    /// Identify the supported IP families.
    #[must_use]
    pub const fn parse(id: u32, number: u32) -> Option<Self> {
        match id >> 16 {
            0x5533 => Some(Self::Dwc3(id)),
            0x3331 => Some(Self::Dwc31(number)),
            _ => None,
        }
    }
    /// USB 3.0 before revision 2.20a.
    #[must_use]
    pub const fn legacy(self) -> bool {
        matches!(self,Self::Dwc3(v) if v<0x5533_220a)
    }
    /// Receiver burst threshold workaround for revisions 1.90a–2.10a.
    #[must_use]
    pub const fn rx_threshold(self) -> bool {
        matches!(self, Self::Dwc3(0x5533_190a..=0x5533_210a))
    }
    /// DWC_usb31 1.70a has custom burst and link controls.
    #[must_use]
    pub const fn v170(self) -> bool {
        matches!(self, Self::Dwc31(0x3137_302a))
    }
    /// DWC_usb31 1.80a through 1.90a use the newer link and frame timings.
    #[must_use]
    pub const fn v180_190(self) -> bool {
        matches!(self, Self::Dwc31(0x3138_302a..=0x3139_302a))
    }
    /// RX detection gate in P3.
    #[must_use]
    pub const fn disable_rx_detect(self) -> bool {
        !matches!(self,Self::Dwc3(v) if v<0x5533_250a) && !self.v180_190()
    }
    /// xHCI BROKEN_PORT_PED for this core.
    /// linux: dwc3_exynos_host_init.
    #[must_use]
    pub const fn broken_ped(self) -> bool {
        match self {
            Self::Dwc3(v) | Self::Dwc31(v) => v <= 0x5533_300a,
        }
    }
}

/// USB data role.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Role {
    /// Host with an embedded xHCI.
    Host,
    /// Peripheral with gadget endpoints.
    Device,
}
impl Role {
    /// GCTL.PRTCAPDIR encoding.
    #[must_use]
    pub const fn capability(self) -> u32 {
        match self {
            Self::Host => 1,
            Self::Device => 2,
        }
    }
    /// The synthesized GHWPARAMS0.MODE permits this role.
    #[must_use]
    pub const fn supported(self, mode: u32) -> bool {
        mode == 2 || matches!((self, mode), (Self::Device, 0) | (Self::Host, 1))
    }
}

/// Debounced inputs from the external USB role owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Signals {
    /// USB host stack is ready.
    pub host_ready: bool,
    /// Host attachment.
    pub host: bool,
    /// Peripheral attachment.
    pub device: bool,
    /// Allow a data path.
    pub data: bool,
}
impl Signals {
    /// Resolve simultaneous indications in favor of a ready host.
    /// linux: `dwc3-exynos-otg.c` dwc3_exynos_set_role.
    #[must_use]
    pub const fn role(self) -> Option<Role> {
        if !self.data {
            None
        } else if self.host_ready && self.host {
            Some(Role::Host)
        } else if self.device {
            Some(Role::Device)
        } else {
            None
        }
    }
}

/// A USB role with an upper speed limit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Usb {
    /// Role of the core.
    pub role: Role,
    /// Maximum speed to expose to the transport.
    pub maximum: Speed,
}
/// Concurrent connector users. The owner must end any active DP link
/// before relinquishing or changing an assignment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Route {
    /// Active CC pin.
    pub orientation: Orientation,
    /// USB data user, if any.
    pub usb: Option<Usb>,
    /// DP Alt Mode reservation, if any.
    pub display: Option<Pin>,
}
impl Route {
    /// Convert a connector notification to the next allocation.
    #[must_use]
    pub fn resolve(
        orientation: Orientation,
        signals: Signals,
        maximum: Speed,
        display: Option<Pin>,
    ) -> Option<Self> {
        let usb = signals.role().map(|role| Usb { role, maximum });
        if usb.is_none() && display.is_none() {
            None
        } else {
            Some(Self {
                orientation,
                usb,
                display,
            })
        }
    }
    /// Reject empty allocations and low-speed-only operation.
    pub fn validate(self) -> Result<()> {
        if self.usb.is_none() && self.display.is_none() {
            return Err(Invalid::Empty.into());
        }
        if matches!(
            self.usb,
            Some(Usb {
                maximum: Speed::Low,
                ..
            })
        ) {
            return Err(Invalid::Speed.into());
        }
        Ok(())
    }
    /// A four-lane display takes both SuperSpeed pairs.
    #[must_use]
    pub const fn four(self) -> bool {
        matches!(self.display,Some(p) if matches!(p.lanes(),Lanes::Four))
    }
    /// USB settings after applying connector constraints.
    #[must_use]
    pub const fn effective(self) -> Option<Usb> {
        match self.usb {
            Some(mut u) => {
                if self.four() && u.maximum.is_superspeed() {
                    u.maximum = Speed::High;
                }
                Some(u)
            }
            None => None,
        }
    }
    /// Temporary route for a DP Configure or Exit transition. Retain
    /// the USB2 role and orientation with no active SuperSpeed or DP
    /// lanes. A display-only owner releases the wrapper completely.
    /// Keep the original route for use after the peer acknowledges.
    /// Stop display traffic before applying this route and isolate SBU
    /// separately before sending the mode command.
    #[must_use]
    pub const fn isolated(self) -> Option<Self> {
        let Some(mut usb) = self.usb else { return None };
        if usb.maximum.is_superspeed() {
            usb.maximum = Speed::High;
        }
        Some(Self {
            orientation: self.orientation,
            usb: Some(usb),
            display: None,
        })
    }
    /// Whether the combo PHY must be present.
    #[must_use]
    pub const fn pipe(self) -> bool {
        self.display.is_some() || matches!(self.usb,Some(usb) if usb.maximum.is_superspeed())
    }
    /// Conditions for changing role or speed without disturbing the PHY.
    #[must_use]
    pub fn same_transport(self, other: Self) -> bool {
        self.orientation == other.orientation && self.effective() == other.effective()
    }
}

/// xHCI platform hints. The caller combines them with its generic DWC3
/// host handoff and supplies the actual host resources.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Host {
    /// DMA address width, including coherent allocations.
    pub dma_bits: u8,
    /// Ignore the port enable bit on affected controllers.
    pub broken_port_ped: bool,
    /// Host permits USB3 link power management.
    pub usb3_lpm: bool,
    /// Disable USB2 hardware LPM.
    pub disable_usb2_lpm: bool,
}
