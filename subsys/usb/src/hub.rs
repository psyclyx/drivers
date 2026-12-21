//! The hub driver (`drivers/usb/core/hub.c`): the root hub and external
//! hubs through one [`Hub`] value, with the port operations the
//! enumeration code and the event loop need.
//!
//! Linux drives the root hub through the same class requests as an
//! external hub (`rh_call_control` intercepts them); here the two kinds
//! are the two arms of [`HubKind`]: a root port goes to
//! [`HostController::root_port_status`] / [`HostController::root_port_op`],
//! an external port to GET_STATUS / SET_FEATURE / CLEAR_FEATURE control
//! transfers on the hub device. Everything above that (debounce, reset,
//! power, over-current, the warm-reset rules) is one copy.
//!
//! What is deliberately not here: the hub's workqueue, autosuspend,
//! wakeup, LEDs, OTG. The event loop's *decisions* are here
//! (`port_event`, `hub_event`); the loop that calls them belongs to the
//! kernel.

use core::time::Duration;
use hw::Hal;

use hw::{DmaBuffer, Segment, log};

use crate::ctrl::{Config, PortQuirks};
use crate::enumerate::Device;
use crate::error::{BadHub, DISCONNECTED, Error, ErrorExt, Fault, Result, Wait};
use crate::host::{DeviceHandle, HostController, HubInfo, PortOp, Topology, TransferError};
use crate::lpm::{self, Usb3Lpm};
use crate::quirks::{HubQuirks, Quirks, hub_quirks};
use crate::wire::ch9::{EndpointDescriptor, SetupPacket, Speed, class, device_status};
use crate::wire::hub::{
    self as hubwire, HubCharacteristics, HubDescriptor, HubProtocol, HubStatus, PortChange,
    PortStatus, hub_feature, link_state, port_feature, port_status_type,
};

/// Which hub this is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HubKind {
    /// The host controller's root hub.
    Root,
    /// An external hub, addressed on the bus.
    External {
        /// The hub device.
        dev: DeviceHandle,
        /// Its interface number (for SET_INTERFACE on multi-TT hubs).
        interface: u8,
    },
}

/// Transaction translator information (`struct usb_tt`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Tt {
    /// Multi-TT (one per port).
    pub multi: bool,
    /// Think time in nanoseconds.
    pub think_time_ns: u16,
}

/// A hub: root or external.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Hub {
    /// Root or external.
    pub kind: HubKind,
    /// The hub descriptor (synthesised for the root hub as
    /// `xhci_hub_descriptor` does).
    pub descriptor: HubDescriptor,
    /// `bDeviceProtocol` (external hubs; `FullSpeedOrNoTt` for the root).
    pub protocol: HubProtocol,
    /// Speed of the hub device itself (`Speed::High` for the root hub,
    /// unused there: root ports are typed individually).
    pub speed: Speed,
    /// The hub device's topology.
    pub topology: Topology,
    /// `hdev->level`: 0 for the root hub.
    pub level: u8,
    /// The hub's TT when it is a high-speed hub (`hub->tt.hub != NULL`).
    pub tt: Option<Tt>,
    /// Accumulated `hdev->hub_delay` for children's SET_ISOCH_DELAY.
    pub hub_delay_ns: u32,
    /// The hub device's quirks (`HUB_SLOW_RESET` matters here).
    pub quirks: Quirks,
    /// Hub driver quirks.
    pub hub_quirks: HubQuirks,
    /// Current each child may draw (`hub->mA_per_port`).
    pub ma_per_port: u16,
    /// Bus-powered (`hub->limited_power`).
    pub limited_power: bool,
    /// The hub device's LPM state (for its children's parameters).
    pub lpm_capable: bool,
    /// The hub device's U1/U2 parameters.
    pub lpm: Usb3Lpm,
    /// The hub's own U1/U2 exit latencies from its BOS (µs).
    pub exit_latencies: (u8, u16),
    /// The status-change interrupt endpoint (external hubs).
    pub status_endpoint: Option<EndpointDescriptor>,
    /// Slot acquired by an incomplete `port_init` or `port_connect`.
    /// Keep this hub and all transfer buffers alive through cancellation.
    /// [`Self::release_pending`] completes the cleanup.
    pub pending: Option<DeviceHandle>,
    /// Ports with a child the caller has told us about (bit `n` = port `n`).
    pub attached: u32,
    /// Ports a warm reset was requested for (`hub->warm_reset_bits`).
    pub warm_reset_bits: u32,
    /// Ports whose device was removed by software (`hub->removed_bits`).
    pub removed_bits: u32,
    /// Consecutive status-change transfer errors (`hub->nerrors`).
    pub nerrors: u8,
    /// The hub needs a reset (`hub->error`).
    pub error: bool,
    /// Per-port firmware quirks.
    pub port_quirks: PortQuirks,
}

/// What `port_event` decided for one port.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PortEvent {
    /// The status after the change bits were handled.
    pub status: PortStatus,
    /// The change bits as read.
    pub change: PortChange,
    /// The caller should run `port_connect` (a connect change, an
    /// enable change on a disabled port with a device, a warm reset that
    /// did not end in disconnect).
    pub connect_change: bool,
    /// The port's over-current count went up and the ports were
    /// re-powered.
    pub over_current: bool,
    /// The over-current condition persisted after the cool-down.
    pub over_current_persists: bool,
    /// A warm reset was performed on an SS.Inactive/Compliance port.
    pub warm_reset: bool,
    /// The port's device must be reset and re-verified
    /// (`usb_reset_device`: "do warm reset, full device").
    pub reset_device: bool,
}

/// What a completed status-change transfer means ([`Hub::irq`], Linux
/// `hub_irq`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HubIrq {
    /// Ports or the hub changed: bit 0 is the hub, bit `n` port `n`. Run
    /// [`Hub::hub_event`] / [`Hub::port_event`] for them and resubmit.
    Changed(u64),
    /// A transfer error below the threshold: resubmit, nothing else.
    Resubmit,
    /// Too many errors in a row: the hub is marked for reset
    /// (`hub->error`). Reset it, then resubmit.
    Reset,
    /// Cancelled, or the hub or host is gone: do not resubmit.
    Stop,
}

/// What `hub_event` decided for the hub's own status change.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HubEvent {
    /// Local power changed; `limited_power` follows it.
    pub local_power_changed: bool,
    /// An over-current change was handled (cool-down + re-power).
    pub over_current: bool,
    /// Over-current persists.
    pub over_current_persists: bool,
}

impl Hub {
    /// The root hub of `host`, described the way `xhci_hub_descriptor`
    /// would: no power switching unless the controller has PPC (unknown
    /// here, so `INDV_PORT_LPSM` which only adds harmless SET_FEATURE
    /// writes), per-port over-current, `bPwrOn2PwrGood` 10 (20 ms).
    #[must_use]
    pub fn root<HC: HostController>(host: &HC) -> Self {
        let ports = host.root_ports().min(HubDescriptor::MAX_CHILDREN);
        Self {
            kind: HubKind::Root,
            descriptor: HubDescriptor {
                num_ports: ports,
                characteristics: HubCharacteristics(
                    HubCharacteristics::INDV_PORT_LPSM | HubCharacteristics::INDV_PORT_OCPM,
                ),
                power_on_to_power_good: 10,
                hub_controller_current: 0,
                device_removable: 0,
                hub_hdr_dec_lat: 0,
                hub_delay: 0,
                superspeed: false,
            },
            protocol: HubProtocol::FullSpeedOrNoTt,
            speed: Speed::High,
            topology: Topology::default(),
            level: 0,
            tt: None,
            hub_delay_ns: 0,
            quirks: Quirks::NONE,
            hub_quirks: HubQuirks::NONE,
            // xHCI root hubs: 500 mA (900 for USB 3) per port, not limited.
            ma_per_port: 500,
            limited_power: false,
            lpm_capable: true,
            lpm: Usb3Lpm::default(),
            exit_latencies: (0, 0),
            status_endpoint: None,
            pending: None,
            attached: 0,
            warm_reset_bits: 0,
            removed_bits: 0,
            nerrors: 0,
            error: false,
            port_quirks: PortQuirks::default(),
        }
    }

    /// Finish releasing a partially enumerated device after a cancelled
    /// attempt or failed Disable Slot. Safe to retry on the same hub and
    /// host. If the HCD requires a reset, retain the buffers until it is
    /// quiescent and rebuild the hub with the new host.
    pub async fn release_pending<HC: HostController, H: Hal>(
        &mut self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
    ) -> Result<()> {
        if let Some(handle) = self.pending {
            match host
                .disable_device(hal, handle, cfg.timeouts.ctrl_set)
                .await
            {
                Ok(()) | Err(TransferError::Disconnected) => self.pending = None,
                Err(e) => return Err(e.during(Wait::DisableDevice)),
            }
        }
        Ok(())
    }

    pub(crate) fn check_port(&self, port: u8) -> Result<()> {
        if port == 0 || port > self.ports() || port > HubDescriptor::MAX_CHILDREN {
            Err(crate::error::Invalid::Port(port).into())
        } else {
            Ok(())
        }
    }

    /// Is this the root hub?
    #[inline]
    #[must_use]
    pub const fn is_root(&self) -> bool {
        matches!(self.kind, HubKind::Root)
    }

    /// Ports.
    #[inline]
    #[must_use]
    pub const fn ports(&self) -> u8 {
        self.descriptor.num_ports
    }

    /// `hub_is_superspeed(hdev)` for the hub, or the port's protocol on
    /// the root hub (xHCI root ports are USB 2 or USB 3 individually).
    #[must_use]
    pub fn port_is_superspeed<HC: HostController>(&self, host: &HC, port: u8) -> bool {
        match self.kind {
            HubKind::Root => host.root_port_is_usb3(port),
            HubKind::External { .. } => self.protocol == HubProtocol::SuperSpeed,
        }
    }

    /// `hub_is_port_power_switchable`.
    #[inline]
    #[must_use]
    pub const fn port_power_switchable(&self) -> bool {
        self.descriptor.characteristics.port_power_switchable()
    }

    /// `hub_power_on_good_delay`.
    #[must_use]
    pub fn power_on_good_delay(&self, cfg: &Config) -> Duration {
        let d = Duration::from_millis(u64::from(self.descriptor.power_on_to_power_good) * 2);
        if self.is_root() {
            d
        } else {
            d.max(cfg.timeouts.power_good_min)
        }
    }

    /// The topology a device on `port` of this hub gets.
    #[must_use]
    pub fn child_topology<HC: HostController>(
        &self,
        _host: &HC,
        port: u8,
        child_speed: Speed,
    ) -> Topology {
        match self.kind {
            HubKind::Root => Topology::root(port),
            HubKind::External { dev, .. } => self.topology.child(
                dev,
                port,
                child_speed,
                self.tt
                    .filter(|_| self.speed == Speed::High)
                    .map(|t| t.multi),
            ),
        }
    }

    // ------------------------------------------------------------------
    // Class requests.
    // ------------------------------------------------------------------

    #[allow(clippy::too_many_arguments)]
    async fn hub_control<HC: HostController, H: Hal>(
        &self,
        host: &mut HC,
        hal: &H,
        dev: DeviceHandle,
        setup: SetupPacket,
        data: Option<Segment>,
        timeout: Duration,
        what: Wait,
    ) -> Result<u32> {
        host.control(hal, dev, setup, data, timeout)
            .await
            .map_err(|e| e.during(what))
    }

    /// `usb_hub_port_status`: the port's status and change words. On an
    /// external hub a timeout or stall is retried `USB_STS_RETRIES` times
    /// (`get_port_status`); a short reply is `-EIO`.
    pub async fn port_status<HC: HostController, H: Hal, D: DmaBuffer>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        scratch: &mut D,
        port: u8,
    ) -> Result<(PortStatus, PortChange)> {
        self.check_port(port)?;
        match self.kind {
            HubKind::Root => host.root_port_status(port).ok_or(Error::Gone),
            HubKind::External { dev, .. } => {
                crate::enumerate::check_scratch(scratch, 4)?;
                let setup = hubwire::get_port_status(port, port_status_type::PORT_STATUS, 4);
                let mut last = Err(Error::Timeout {
                    waiting_for: Wait::PortStatus,
                    timeout: hw::Timeout::new(cfg.timeouts.hub_status),
                });
                for _ in 0..cfg.retries.status {
                    let r = self
                        .hub_control(
                            host,
                            hal,
                            dev,
                            setup,
                            Some(Segment::new(scratch.bus_addr(), 4)),
                            cfg.timeouts.hub_status,
                            Wait::PortStatus,
                        )
                        .await;
                    match r {
                        Ok(n) if n >= 4 => {
                            scratch.sync_for_cpu(0, 4);
                            let b = hw::DmaBytes(&*scratch);
                            return hubwire::parse_port_status(&b).ok_or(Error::from(
                                crate::error::Protocol::ShortDescriptor {
                                    need: 4,
                                    got: n as u16,
                                },
                            ));
                        }
                        Ok(n) => {
                            return Err(Error::from(crate::error::Protocol::ShortDescriptor {
                                need: 4,
                                got: n as u16,
                            }));
                        }
                        Err(e) if e.is_timeout() || e.is_stall() => last = Err(e),
                        Err(e) => return Err(e),
                    }
                }
                last
            }
        }
    }

    /// `get_hub_status` + `hub_hub_status`.
    pub async fn hub_status<HC: HostController, H: Hal, D: DmaBuffer>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        scratch: &mut D,
    ) -> Result<HubStatus> {
        let HubKind::External { dev, .. } = self.kind else {
            return Ok(HubStatus::default());
        };
        crate::enumerate::check_scratch(scratch, 4)?;
        let mut last = Err(Error::Timeout {
            waiting_for: Wait::HubStatus,
            timeout: hw::Timeout::new(cfg.timeouts.hub_status),
        });
        for _ in 0..cfg.retries.status {
            let r = self
                .hub_control(
                    host,
                    hal,
                    dev,
                    hubwire::get_hub_status(),
                    Some(Segment::new(scratch.bus_addr(), 4)),
                    cfg.timeouts.hub_status,
                    Wait::HubStatus,
                )
                .await;
            match r {
                Ok(n) if n >= 4 => {
                    scratch.sync_for_cpu(0, 4);
                    return HubStatus::parse(&hw::DmaBytes(&*scratch)).ok_or(Error::from(
                        crate::error::Protocol::ShortDescriptor { need: 4, got: 4 },
                    ));
                }
                Ok(n) => {
                    return Err(Error::from(crate::error::Protocol::ShortDescriptor {
                        need: 4,
                        got: n as u16,
                    }));
                }
                Err(e) if e.is_timeout() || e.is_stall() => last = Err(e),
                Err(e) => return Err(e),
            }
        }
        last
    }

    /// `set_port_feature` / `usb_clear_port_feature` /
    /// `hub_set_port_link_state`.
    pub async fn port_op<HC: HostController, H: Hal>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        port: u8,
        op: PortOp,
    ) -> Result<()> {
        self.check_port(port)?;
        match self.kind {
            HubKind::Root => host
                .root_port_op(port, op)
                .map_err(|e| e.during(Wait::PortFeature)),
            HubKind::External { dev, .. } => {
                let setup = match op {
                    PortOp::Set(f) => hubwire::set_port_feature(port, f),
                    PortOp::Clear(f) => hubwire::clear_port_feature(port, f),
                    PortOp::LinkState(ls) => hubwire::set_port_link_state(port, ls),
                };
                self.hub_control(
                    host,
                    hal,
                    dev,
                    setup,
                    None,
                    cfg.timeouts.port_feature,
                    Wait::PortFeature,
                )
                .await
                .map(drop)
            }
        }
    }

    /// `clear_hub_feature`.
    pub async fn clear_hub_feature<HC: HostController, H: Hal>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        feature: u16,
    ) -> Result<()> {
        let HubKind::External { dev, .. } = self.kind else {
            return Ok(());
        };
        self.hub_control(
            host,
            hal,
            dev,
            hubwire::clear_hub_feature(feature),
            None,
            cfg.timeouts.port_feature,
            Wait::PortFeature,
        )
        .await
        .map(drop)
    }

    /// `hub_clear_tt_buffer` clears both directions for a control endpoint.
    /// Supply the downstream port. A single-TT hub always selects TT 1.
    pub async fn clear_tt_buffer<HC: HostController, H: Hal>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        devinfo: u16,
        tt_port: u16,
    ) -> Result<()> {
        let HubKind::External { dev, .. } = self.kind else {
            return Ok(());
        };
        if tt_port == 0 || tt_port > u16::from(self.ports()) {
            return Err(crate::error::Unsupported::TransactionTranslator.into());
        }
        let tt_port = match self.tt {
            Some(tt) if tt.multi => tt_port,
            Some(_) => 1,
            None => return Err(crate::error::Unsupported::TransactionTranslator.into()),
        };
        if devinfo & (0x3 << 11) == 0 {
            self.hub_control(
                host,
                hal,
                dev,
                hubwire::clear_tt_buffer(devinfo ^ 0x8000, tt_port),
                None,
                cfg.timeouts.tt_clear,
                Wait::PortFeature,
            )
            .await?;
        }
        self.hub_control(
            host,
            hal,
            dev,
            hubwire::clear_tt_buffer(devinfo, tt_port),
            None,
            cfg.timeouts.tt_clear,
            Wait::PortFeature,
        )
        .await
        .map(drop)
    }

    // ------------------------------------------------------------------
    // Power.
    // ------------------------------------------------------------------

    /// `hub_power_on`: SET_FEATURE(PORT_POWER) on every port (Linux sends
    /// them even to non-switchable hubs: "the ports won't work unless we
    /// send these messages"), then the power-good delay if asked.
    pub async fn power_on<HC: HostController, H: Hal>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        do_delay: bool,
    ) -> Result<()> {
        for port in 1..=self.ports() {
            self.port_op(host, hal, cfg, port, PortOp::Set(port_feature::POWER))
                .await?;
        }
        if do_delay {
            hal.sleep(self.power_on_good_delay(cfg)).await;
        }
        Ok(())
    }

    /// `usb_hub_set_port_power` for one port.
    pub async fn set_port_power<HC: HostController, H: Hal>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        port: u8,
        on: bool,
    ) -> Result<()> {
        let op = if on {
            PortOp::Set(port_feature::POWER)
        } else {
            PortOp::Clear(port_feature::POWER)
        };
        self.port_op(host, hal, cfg, port, op).await
    }

    // ------------------------------------------------------------------
    // Probe and activation of an external hub.
    // ------------------------------------------------------------------

    /// `hub_descriptor_is_sane`: subclass 0 or 1, exactly one endpoint,
    /// interrupt IN.
    #[must_use]
    pub fn interface_is_sane(sub_class: u8, endpoints: &[EndpointDescriptor]) -> bool {
        (sub_class == 0 || sub_class == 1) && endpoints.len() == 1 && endpoints[0].is_int_in()
    }

    /// `hub_probe` + `hub_configure` for an enumerated, configured hub
    /// device: read the hub descriptor (three tries), check the port
    /// count, accumulate the hub delay, decode the characteristics and
    /// TT (a multi-TT hub gets SET_INTERFACE(0, 1)), read the device
    /// status for the power budget, the hub status, tell the host it is a
    /// hub (`update_hub_device`), and return the hub ready for
    /// [`activate`](Self::activate). `parent` is the hub it hangs off.
    #[allow(clippy::too_many_arguments)]
    pub async fn configure<HC: HostController, H: Hal, D: DmaBuffer>(
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        scratch: &mut D,
        dev: &Device,
        parent: &Hub,
        interface: u8,
        interface_sub_class: u8,
        endpoints: &[EndpointDescriptor],
        config_self_powered: bool,
    ) -> Result<Self> {
        // linux: hub_probe rejects a hub at MAX_TOPO_LEVEL.
        if dev.level > Topology::MAX_DEPTH || dev.topology.depth >= Topology::MAX_DEPTH {
            return Err(crate::error::Unsupported::Topology.into());
        }
        if !Self::interface_is_sane(interface_sub_class, endpoints) {
            return Err(BadHub::BadInterface.into());
        }
        let protocol = HubProtocol::from_raw(dev.descriptor.protocol);
        let superspeed = protocol == HubProtocol::SuperSpeed;
        let handle = dev.handle;
        // get_hub_descriptor: SS hubs must return exactly 12 bytes; USB 2
        // hubs at least 9 and enough for DeviceRemovable.
        let size: u16 = if superspeed { 12 } else { 7 + 2 * 4 };
        crate::enumerate::check_scratch(scratch, usize::from(size))?;
        let mut descriptor = None;
        for _ in 0..cfg.retries.hub_descriptor {
            let n = host
                .control(
                    hal,
                    handle,
                    hubwire::get_hub_descriptor(superspeed, size),
                    Some(Segment::new(scratch.bus_addr(), u32::from(size))),
                    cfg.timeouts.ctrl_get,
                )
                .await;
            match n {
                Ok(n) => {
                    scratch.sync_for_cpu(0, size as usize);
                    let b = hw::DmaBytes(&*scratch);
                    if let Some(d) = HubDescriptor::parse(&b, n as usize) {
                        if !superspeed || n == 12 {
                            descriptor = Some(d);
                            break;
                        }
                    } else if !superspeed && n as usize >= HubDescriptor::NONVAR_SIZE + 2 {
                        return Err(BadHub::BadDescriptor.into());
                    }
                }
                Err(TransferError::Disconnected) => return Err(DISCONNECTED),
                Err(TransferError::ControllerGone) => return Err(Error::Gone),
                Err(_) => {}
            }
        }
        let descriptor = descriptor.ok_or(Error::from(BadHub::BadDescriptor))?;
        let maxchild = if superspeed {
            HubDescriptor::SS_MAX_PORTS
        } else {
            HubDescriptor::MAX_CHILDREN
        };
        if descriptor.num_ports > maxchild {
            return Err(BadHub::TooManyPorts(descriptor.num_ports).into());
        }
        if descriptor.num_ports == 0 {
            return Err(BadHub::NoPorts.into());
        }
        let hub_delay_ns = if superspeed {
            lpm::hub_delay_ns(descriptor.hub_delay, parent.hub_delay_ns)
        } else {
            0
        };
        log!(hal, Info, "hub {} port(s) detected", descriptor.num_ports);
        let chars = descriptor.characteristics;
        let (unit_load, full_load): (u16, u16) = if superspeed { (150, 900) } else { (100, 500) };
        // TT setup by protocol (hub_configure switch on bDeviceProtocol).
        let mut tt = None;
        match protocol {
            HubProtocol::SingleTt => {
                tt = Some(Tt {
                    multi: false,
                    think_time_ns: chars.tt_think_time_ns(),
                });
            }
            HubProtocol::MultiTt => {
                let multi = host
                    .control(
                        hal,
                        handle,
                        SetupPacket::set_interface(interface, 1),
                        None,
                        cfg.timeouts.ctrl_set,
                    )
                    .await
                    .is_ok();
                if !multi {
                    log!(hal, Warn, "hub using single TT (SET_INTERFACE failed)");
                }
                tt = Some(Tt {
                    multi,
                    think_time_ns: chars.tt_think_time_ns(),
                });
            }
            HubProtocol::FullSpeedOrNoTt | HubProtocol::SuperSpeed => {}
            HubProtocol::Other(p) => log!(hal, Debug, "unrecognized hub protocol {p}"),
        }
        // Linux only reports a think time for protocol != 0 at the 8-bit
        // setting; the other settings are reported regardless. The HCD
        // only uses it for a TT hub, so storing it in `tt` is equivalent.
        // Power budget (usb_get_std_status).
        let n = host
            .control(
                hal,
                handle,
                SetupPacket::get_device_status(),
                Some(Segment::new(scratch.bus_addr(), 2)),
                cfg.timeouts.ctrl_get,
            )
            .await
            .map_err(|e| e.during(Wait::DeviceStatus))?;
        if n < 2 {
            return Err(Error::from(crate::error::Protocol::ShortDescriptor {
                need: 2,
                got: n as u16,
            }));
        }
        scratch.sync_for_cpu(0, 2);
        let devstat = scratch.read_u16_le(0);
        let (ma_per_port, limited_power) = if devstat & device_status::SELF_POWERED == 0 {
            let remaining = i32::from(dev.bus_ma) - i32::from(descriptor.hub_controller_current);
            if remaining < i32::from(descriptor.num_ports) * i32::from(unit_load) {
                log!(
                    hal,
                    Warn,
                    "hub: insufficient power available to use all downstream ports"
                );
            }
            (unit_load, true)
        } else {
            (full_load, false)
        };
        let mut hub = Self {
            kind: HubKind::External {
                dev: handle,
                interface,
            },
            descriptor,
            protocol,
            speed: dev.speed,
            topology: dev.topology,
            level: dev.level,
            tt,
            hub_delay_ns,
            quirks: dev.quirks,
            hub_quirks: hub_quirks(dev.descriptor.vendor_id, dev.descriptor.product_id),
            ma_per_port,
            limited_power,
            lpm_capable: dev.lpm_capable,
            lpm: dev.lpm,
            exit_latencies: dev.exit_latencies,
            status_endpoint: Some(endpoints[0]),
            pending: None,
            attached: 0,
            warm_reset_bits: 0,
            removed_bits: 0,
            nerrors: 0,
            error: false,
            port_quirks: PortQuirks::default(),
        };
        // hub_hub_status: local power / over-current reports.
        let hs = hub.hub_status(host, hal, cfg, scratch).await?;
        if config_self_powered {
            log!(
                hal,
                Debug,
                "hub local power source is {}",
                if hs.status & HubStatus::LOCAL_POWER != 0 {
                    "lost (inactive)"
                } else {
                    "good"
                }
            );
        }
        if chars.0 & HubCharacteristics::OCPM == 0 && hs.status & HubStatus::OVERCURRENT != 0 {
            log!(hal, Warn, "hub over-current condition exists");
        }
        // update_hub_device.
        host.update_hub_device(
            hal,
            handle,
            HubInfo {
                num_ports: descriptor.num_ports,
                multi_tt: tt.is_some_and(|t| t.multi),
                tt_think_time_ns: tt.map_or(0, |t| t.think_time_ns),
            },
            cfg.timeouts.ctrl_set,
        )
        .await
        .map_err(|e| e.during(Wait::ConfigureEndpoints))?;
        hub.status_endpoint = Some(endpoints[0]);
        Ok(hub)
    }

    /// `hub_activate(HUB_INIT)` through `init3`: SET_HUB_DEPTH for an
    /// external SuperSpeed hub, power on every port and wait the
    /// power-good delay, then look at each port: disable enabled ports
    /// (USB 2 only; USB 3 ports enable themselves), clear the change bits,
    /// and return the mask of ports that need attention from the event
    /// loop (`hub->change_bits`: connected, over-current, or a device
    /// whose power session is gone). If any change bits were cleared the
    /// debounce-stable wait is taken once for all ports.
    pub async fn activate<HC: HostController, H: Hal, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        scratch: &mut D,
    ) -> Result<u32> {
        if self.ports() > HubDescriptor::MAX_CHILDREN {
            return Err(BadHub::TooManyPorts(self.ports()).into());
        }
        if let HubKind::External { dev, .. } = self.kind
            && self.protocol == HubProtocol::SuperSpeed
        {
            let depth = u16::from(self.level.saturating_sub(1));
            if let Err(e) = self
                .hub_control(
                    host,
                    hal,
                    dev,
                    hubwire::set_hub_depth(depth),
                    None,
                    cfg.timeouts.ctrl_set,
                    Wait::HubDepth,
                )
                .await
            {
                if e.is_gone() {
                    return Err(e);
                }
                log!(hal, Error, "set hub depth failed");
            }
        }
        self.power_on(host, hal, cfg, true).await?;
        let mut change_bits = 0u32;
        let mut need_debounce_delay = false;
        for port in 1..=self.ports() {
            let (mut status, change) = self.port_status(host, hal, cfg, scratch, port).await?;
            let ss = self.port_is_superspeed(host, port);
            let has_child = self.attached & (1 << port) != 0;
            // After initialisation every port should be disabled.
            if status.enabled() {
                status.0 &= !PortStatus::ENABLE;
                if !ss {
                    self.port_op(host, hal, cfg, port, PortOp::Clear(port_feature::ENABLE))
                        .await?;
                }
            }
            if ss && status.link_state() == link_state::POLLING {
                need_debounce_delay = true;
            }
            for (bit, feat) in [
                (PortChange::CONNECTION, port_feature::C_CONNECTION),
                (PortChange::ENABLE, port_feature::C_ENABLE),
                (PortChange::RESET, port_feature::C_RESET),
            ] {
                if change.any(bit) {
                    need_debounce_delay = true;
                    self.port_op(host, hal, cfg, port, PortOp::Clear(feat))
                        .await?;
                }
            }
            if ss && change.any(PortChange::BH_RESET) {
                need_debounce_delay = true;
                self.port_op(
                    host,
                    hal,
                    cfg,
                    port,
                    PortOp::Clear(port_feature::C_BH_PORT_RESET),
                )
                .await?;
            }
            if !status.connected() || change.any(PortChange::CONNECTION) {
                self.removed_bits &= !(1 << port);
            }
            // With a child, this is not a resume: its power session is gone.
            if has_child
                || status.connected()
                || change.any(PortChange::CONNECTION)
                || status.overcurrent()
                || change.any(PortChange::OVERCURRENT)
            {
                change_bits |= 1 << port;
            }
        }
        if need_debounce_delay {
            hal.sleep(cfg.timeouts.debounce_stable).await;
        }
        Ok(change_bits)
    }

    // ------------------------------------------------------------------
    // Debounce, reset, disable.
    // ------------------------------------------------------------------

    /// `hub_port_debounce`: poll every `debounce_step` until the
    /// connection has been stable (unchanged, no connect-change bit) for
    /// `debounce_stable`, clearing connect changes as they appear; give
    /// up after `debounce` ("connect-debounce failed"). With
    /// `must_be_connected` only a stable *connected* state counts.
    pub async fn debounce<HC: HostController, H: Hal, D: DmaBuffer>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        scratch: &mut D,
        port: u8,
        must_be_connected: bool,
    ) -> Result<PortStatus> {
        let t = &cfg.timeouts;
        let start = hal.now();
        let mut connection: Option<bool> = None;
        let mut stable = Duration::ZERO;
        let mut status;
        loop {
            let (s, change) = self.port_status(host, hal, cfg, scratch, port).await?;
            status = s;
            if !change.any(PortChange::CONNECTION) && connection == Some(s.connected()) {
                if !must_be_connected || s.connected() {
                    stable += t.debounce.poll;
                }
                if stable >= t.debounce_stable {
                    break;
                }
            } else {
                stable = Duration::ZERO;
                connection = Some(s.connected());
            }
            if change.any(PortChange::CONNECTION) {
                self.port_op(
                    host,
                    hal,
                    cfg,
                    port,
                    PortOp::Clear(port_feature::C_CONNECTION),
                )
                .await?;
            }
            if hal.now() - start >= t.debounce.limit {
                break;
            }
            hal.sleep(t.debounce.poll).await;
        }
        log!(
            hal,
            Debug,
            "port {port} debounce total {:?} stable {stable:?} status {:#x}",
            hal.now() - start,
            status.0
        );
        if stable < t.debounce_stable {
            return Err(Error::Device(Fault::DebounceFailed));
        }
        Ok(status)
    }

    /// `hub_port_wait_reset`: poll until the reset bit clears and the
    /// connection is back, switching to the long step after two short
    /// ones. `Ok(status)` means enabled and connected; the errors are
    /// Linux's: `PortNotEnabled` for `-EBUSY`, `Disconnected` for
    /// `-ENOTCONN` (also when a warm reset is now required), and a
    /// connect-change with the device still connected on a USB 2 hub is
    /// cleared and reported as `Retry` (`-EAGAIN`).
    async fn wait_reset<HC: HostController, H: Hal, D: DmaBuffer>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        scratch: &mut D,
        port: u8,
        mut delay: Duration,
    ) -> Result<ResetWait> {
        let t = &cfg.timeouts;
        let ss = self.port_is_superspeed(host, port);
        let mut delay_time = Duration::ZERO;
        let mut status = PortStatus(0);
        let mut change = PortChange(0);
        while delay_time < t.reset_timeout {
            hal.sleep(delay).await;
            (status, change) = self.port_status(host, hal, cfg, scratch, port).await?;
            if !status.in_reset() && status.connected() {
                break;
            }
            delay_time += delay;
            if delay_time >= t.short_reset * 2 {
                delay = t.long_reset;
            }
            log!(hal, Debug, "port {port} not reset yet, waiting {delay:?}");
        }
        if status.in_reset() {
            return Ok(ResetWait::Busy);
        }
        if self.warm_reset_required(status, ss, port) {
            return Ok(ResetWait::NotConnected);
        }
        if !status.connected() {
            return Ok(ResetWait::NotConnected);
        }
        if !ss && change.any(PortChange::CONNECTION) {
            self.port_op(
                host,
                hal,
                cfg,
                port,
                PortOp::Clear(port_feature::C_CONNECTION),
            )
            .await?;
            return Ok(ResetWait::Retry);
        }
        if !status.enabled() {
            return Ok(ResetWait::Busy);
        }
        Ok(ResetWait::Done(status))
    }

    /// `hub_port_warm_reset_required`.
    #[must_use]
    pub fn warm_reset_required(&self, status: PortStatus, port_superspeed: bool, port: u8) -> bool {
        if !port_superspeed || self.check_port(port).is_err() {
            return false;
        }
        if self.warm_reset_bits & (1 << port) != 0 {
            return true;
        }
        status.warm_reset_required(true)
    }

    /// `hub_port_reset`: assert PORT_RESET (or BH_PORT_RESET) up to
    /// `port_reset` times, waiting with `wait_reset`;
    /// on completion clear C_RESET (and on USB 3 C_BH_RESET,
    /// C_LINK_STATE, and C_CONNECTION when a device is being reset),
    /// escalate to a warm reset if the port landed in SS.Inactive or
    /// Compliance, then take the reset recovery (TRSTRCY 10 ms + 40, +100
    /// for `HUB_SLOW_RESET` hubs, or 10 ms with `FAST_ENUM`). Returns the
    /// port status and the device speed it implies. `device` is the HCD
    /// handle of an existing device on the port, which is told about the
    /// reset (`hcd->driver->reset_device`).
    #[allow(clippy::too_many_arguments)]
    pub async fn reset_port<HC: HostController, H: Hal, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        scratch: &mut D,
        port: u8,
        mut delay: Duration,
        mut warm: bool,
        device: Option<DeviceHandle>,
    ) -> Result<(PortStatus, Speed)> {
        self.check_port(port)?;
        let ss = self.port_is_superspeed(host, port);
        if !ss {
            if warm {
                return Err(crate::error::Invalid::Port(port).into());
            }
        } else if !warm
            && let Ok((status, _)) = self.port_status(host, hal, cfg, scratch, port).await
            && self.warm_reset_required(status, ss, port)
        {
            warm = true;
        }
        self.warm_reset_bits &= !(1 << port);
        let mut outcome: Result<PortStatus> = Err(Error::Device(Fault::PortNotEnabled));
        let tries = cfg.retries.port_reset;
        for i in 0..tries {
            let feat = if warm {
                port_feature::BH_PORT_RESET
            } else {
                port_feature::RESET
            };
            let r = match self.port_op(host, hal, cfg, port, PortOp::Set(feat)).await {
                Err(e) if e.is_gone() => Err(e),
                Err(e) => {
                    log!(
                        hal,
                        Error,
                        "port {port} cannot {}reset: {e}",
                        if warm { "warm " } else { "" }
                    );
                    Err(e)
                }
                Ok(()) => match self
                    .wait_reset(host, hal, cfg, scratch, port, delay)
                    .await?
                {
                    ResetWait::Done(s) => Ok(s),
                    ResetWait::NotConnected => Err(DISCONNECTED),
                    ResetWait::Busy => Err(Error::Device(Fault::PortNotEnabled)),
                    ResetWait::Retry => Err(Error::Device(Fault::DebounceFailed)),
                },
            };
            let final_try = i + 1 == tries;
            let done_or_gone = matches!(
                r,
                Ok(_) | Err(Error::Device(Fault::Disconnected) | Error::Gone)
            ) || (matches!(r, Err(Error::Device(Fault::PortNotEnabled)))
                && final_try);
            if done_or_gone {
                outcome = r;
                self.port_op(host, hal, cfg, port, PortOp::Clear(port_feature::C_RESET))
                    .await?;
                if !ss {
                    break;
                }
                self.port_op(
                    host,
                    hal,
                    cfg,
                    port,
                    PortOp::Clear(port_feature::C_BH_PORT_RESET),
                )
                .await?;
                self.port_op(
                    host,
                    hal,
                    cfg,
                    port,
                    PortOp::Clear(port_feature::C_LINK_STATE),
                )
                .await?;
                if device.is_some() {
                    self.port_op(
                        host,
                        hal,
                        cfg,
                        port,
                        PortOp::Clear(port_feature::C_CONNECTION),
                    )
                    .await?;
                }
                let Ok((status, _)) = self.port_status(host, hal, cfg, scratch, port).await else {
                    break;
                };
                if !self.warm_reset_required(status, ss, port) {
                    break;
                }
                // Hot or warm reset failed: SS.Inactive / Compliance Mode.
                if !warm {
                    log!(hal, Debug, "port {port} hot reset failed, warm reset");
                    warm = true;
                }
            }
            log!(
                hal,
                Debug,
                "port {port} not enabled, trying {}reset again...",
                if warm { "warm " } else { "" }
            );
            delay = cfg.timeouts.long_reset;
        }
        let status = match outcome {
            Ok(s) => s,
            Err(Error::Device(Fault::PortNotEnabled)) => {
                log!(
                    hal,
                    Error,
                    "port {port}: Cannot enable. Maybe the USB cable is bad?"
                );
                return Err(Error::Device(Fault::PortNotEnabled));
            }
            Err(e) => return Err(e),
        };
        // Reset recovery.
        let recovery = if self.port_quirks.fast_enum {
            cfg.timeouts.reset_recovery_fast
        } else {
            let mut r = cfg.timeouts.reset_recovery;
            if self.quirks.contains(Quirks::HUB_SLOW_RESET) {
                r += cfg.timeouts.hub_slow_reset_extra;
            }
            r
        };
        hal.sleep(recovery).await;
        if let Some(dev) = device {
            // The HCD treats an already-Default slot as reset. Do not
            // address it while a different reset failure is unresolved.
            host.reset_device(hal, dev, cfg.timeouts.ctrl_set)
                .await
                .map_err(|e| e.during(Wait::ResetDevice))?;
        }
        Ok((status, status.speed(ss)))
    }

    /// `hub_port_disable`: USB 3 ports are put in U3 (after the
    /// `hub_usb3_port_prepare_disable` link-state check), USB 2 ports have
    /// PORT_ENABLE cleared. Nothing is sent when the hub is in error.
    pub async fn disable_port<HC: HostController, H: Hal>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        port: u8,
    ) -> Result<()> {
        self.check_port(port)?;
        if self.error {
            return Ok(());
        }
        let r = if self.port_is_superspeed(host, port) {
            self.port_op(host, hal, cfg, port, PortOp::LinkState(link_state::U3))
                .await
        } else {
            self.port_op(host, hal, cfg, port, PortOp::Clear(port_feature::ENABLE))
                .await
        };
        match r {
            Err(e) if !e.is_gone() => {
                log!(hal, Error, "port {port} cannot disable: {e}");
                Err(e)
            }
            r => r,
        }
    }

    // ------------------------------------------------------------------
    // Events.
    // ------------------------------------------------------------------

    /// `port_event` for one port, up to the point where
    /// `hub_port_connect_change` would run (the caller does that with
    /// `enumerate::port_connect` when `connect_change` is set). Handles
    /// and clears every change bit, the over-current cool-down, and the
    /// SS.Inactive/Compliance warm-reset rule. `connect_change_pending`
    /// is the port's bit in `hub->change_bits` from [`activate`](Self::activate).
    pub async fn port_event<HC: HostController, H: Hal, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        scratch: &mut D,
        port: u8,
        connect_change_pending: bool,
    ) -> Result<PortEvent> {
        self.check_port(port)?;
        let has_child = self.attached & (1 << port) != 0;
        let ss = self.port_is_superspeed(host, port);
        let (mut status, change) = self.port_status(host, hal, cfg, scratch, port).await?;
        let mut ev = PortEvent {
            status,
            change,
            connect_change: connect_change_pending,
            ..PortEvent::default()
        };
        if change.any(PortChange::CONNECTION) {
            self.port_op(
                host,
                hal,
                cfg,
                port,
                PortOp::Clear(port_feature::C_CONNECTION),
            )
            .await?;
            ev.connect_change = true;
        }
        if change.any(PortChange::ENABLE) {
            self.port_op(host, hal, cfg, port, PortOp::Clear(port_feature::C_ENABLE))
                .await?;
            // EMI: the hub disabled a device; re-enable it by re-enumerating.
            if !status.enabled() && !ev.connect_change && has_child {
                log!(
                    hal,
                    Error,
                    "port {port} disabled by hub (EMI?), re-enabling..."
                );
                ev.connect_change = true;
            }
        }
        if change.any(PortChange::OVERCURRENT) {
            ev.over_current = true;
            self.port_op(
                host,
                hal,
                cfg,
                port,
                PortOp::Clear(port_feature::C_OVER_CURRENT),
            )
            .await?;
            hal.sleep(cfg.timeouts.port_overcurrent_cooldown).await;
            self.power_on(host, hal, cfg, true).await?;
            let (s, _) = self.port_status(host, hal, cfg, scratch, port).await?;
            if s.overcurrent() {
                log!(hal, Error, "port {port} over-current condition");
                ev.over_current_persists = true;
            }
        }
        if change.any(PortChange::RESET) {
            self.port_op(host, hal, cfg, port, PortOp::Clear(port_feature::C_RESET))
                .await?;
        }
        if ss {
            if change.any(PortChange::BH_RESET) {
                self.port_op(
                    host,
                    hal,
                    cfg,
                    port,
                    PortOp::Clear(port_feature::C_BH_PORT_RESET),
                )
                .await?;
            }
            if change.any(PortChange::LINK_STATE) {
                self.port_op(
                    host,
                    hal,
                    cfg,
                    port,
                    PortOp::Clear(port_feature::C_LINK_STATE),
                )
                .await?;
            }
            if change.any(PortChange::CONFIG_ERROR) {
                log!(hal, Warn, "port {port} config error");
                self.port_op(
                    host,
                    hal,
                    cfg,
                    port,
                    PortOp::Clear(port_feature::C_CONFIG_ERROR),
                )
                .await?;
            }
        }
        // SS.Inactive: wait for the disconnect-detect timer when a device
        // is attached, else warm reset the port.
        let mut tries = 0u8;
        while self.warm_reset_required(status, ss, port) {
            if tries < cfg.retries.detect_disconnect && has_child {
                tries += 1;
                hal.sleep(cfg.timeouts.inactive_link_detect).await;
                (status, _) = self.port_status(host, hal, cfg, scratch, port).await?;
                log!(
                    hal,
                    Debug,
                    "port {port} wait for inactive link disconnect detect"
                );
                continue;
            } else if !has_child || !status.connected() {
                log!(hal, Debug, "port {port} do warm reset, port only");
                ev.warm_reset = true;
                match self
                    .reset_port(
                        host,
                        hal,
                        cfg,
                        scratch,
                        port,
                        cfg.timeouts.bh_reset,
                        true,
                        None,
                    )
                    .await
                {
                    Err(Error::Device(Fault::Disconnected)) if !has_child => {
                        ev.connect_change = false;
                    }
                    Err(e) if e.is_gone() => return Err(e),
                    Err(_) => {
                        self.disable_port(host, hal, cfg, port).await?;
                    }
                    Ok(_) => {}
                }
            } else {
                log!(hal, Debug, "port {port} do warm reset, full device");
                ev.reset_device = true;
                ev.connect_change = false;
            }
            break;
        }
        ev.status = status;
        Ok(ev)
    }

    /// `hub_event`'s hub-status half: for bit 0 of the status-change
    /// bitmap, read the hub status and handle local-power and
    /// over-current changes (500 ms cool-down, then power on again).
    pub async fn hub_event<HC: HostController, H: Hal, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        scratch: &mut D,
    ) -> Result<HubEvent> {
        let mut ev = HubEvent::default();
        let hs = self.hub_status(host, hal, cfg, scratch).await?;
        if hs.change & HubStatus::C_LOCAL_POWER != 0 {
            ev.local_power_changed = true;
            self.clear_hub_feature(host, hal, cfg, hub_feature::C_LOCAL_POWER)
                .await?;
            self.limited_power = hs.status & HubStatus::LOCAL_POWER != 0;
        }
        if hs.change & HubStatus::C_OVERCURRENT != 0 {
            ev.over_current = true;
            self.clear_hub_feature(host, hal, cfg, hub_feature::C_OVER_CURRENT)
                .await?;
            hal.sleep(cfg.timeouts.hub_overcurrent_cooldown).await;
            self.power_on(host, hal, cfg, true).await?;
            let hs = self.hub_status(host, hal, cfg, scratch).await?;
            if hs.status & HubStatus::OVERCURRENT != 0 {
                log!(hal, Error, "hub over-current condition");
                ev.over_current_persists = true;
            }
        }
        Ok(ev)
    }

    /// `hub_irq`: what a completed status-change transfer means. Success
    /// resets the error count; an error counts towards
    /// `cfg.retries.hub_irq_errors` in a row, after which the hub is marked
    /// for reset (`hub->error`), which the caller does with
    /// `usb_reset_device`.
    pub fn irq(
        &mut self,
        cfg: &Config,
        result: core::result::Result<u64, TransferError>,
    ) -> HubIrq {
        match result {
            Ok(bits) => {
                self.nerrors = 0;
                HubIrq::Changed(bits)
            }
            // linux: -ENOENT, -ECONNRESET, -ESHUTDOWN: return, no resubmit.
            Err(
                TransferError::Cancelled
                | TransferError::Disconnected
                | TransferError::ControllerGone,
            ) => HubIrq::Stop,
            Err(_) => {
                self.nerrors = self.nerrors.saturating_add(1);
                if self.nerrors < cfg.retries.hub_irq_errors || self.error {
                    return HubIrq::Resubmit;
                }
                self.error = true;
                self.nerrors = 0;
                HubIrq::Reset
            }
        }
    }

    /// The caller tells the hub a device now sits on (or left) `port`.
    pub fn set_attached(&mut self, port: u8, attached: bool) {
        if self.check_port(port).is_err() {
            return;
        }
        if attached {
            self.attached |= 1 << port;
        } else {
            self.attached &= !(1 << port);
        }
    }

    /// Is the device class of this hub's descriptor a hub? (Linux checks
    /// `bDeviceClass == USB_CLASS_HUB` to apply hub-specific rules.)
    #[must_use]
    pub const fn is_hub_class(desc_class: u8) -> bool {
        desc_class == class::HUB
    }
}

/// Outcome of one `hub_port_wait_reset`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ResetWait {
    /// Enabled and connected.
    Done(PortStatus),
    /// Still in reset or not enabled (`-EBUSY`).
    Busy,
    /// Gone, or needs a warm reset (`-ENOTCONN`).
    NotConnected,
    /// Connect change on a connected USB 2 port (`-EAGAIN`).
    Retry,
}
