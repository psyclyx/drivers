//! Device enumeration (`hub.c`: `hub_port_connect`, `hub_port_init`,
//! `get_bMaxPacketSize0`, `hub_set_address`; `message.c`:
//! `usb_get_descriptor`, `usb_get_device_descriptor`, `usb_string`,
//! `usb_set_configuration`, `usb_set_interface`, `usb_clear_halt`;
//! `config.c`: `usb_get_configuration`, `usb_get_bos_descriptor`;
//! `generic.c`: `usb_choose_configuration`) as pure async functions over
//! a [`Hub`], a [`HostController`] and a caller-owned scratch buffer.
//!
//! Every data stage lands in `scratch`; the core reads it back through
//! [`DmaBytes`] and keeps only the parsed fields in [`Device`]. The caller
//! parses the configuration out of `scratch` with
//! [`crate::config::Configuration`] after [`read_configuration`].

use core::time::Duration;
use hw::Hal;

use hw::{DmaBuffer, DmaBytes, Segment, Sleep, log};

use crate::config::{Configuration, EndpointInfo as CfgEndpoint, MAX_CONFIG};
use crate::ctrl::Config;
use crate::error::{Error, ErrorExt, Fault, Protocol, Result, Wait};
use crate::host::{DeviceHandle, EndpointInfo, HostController, Topology, TransferError};
use crate::hub::Hub;
use crate::lpm::{self, Usb3Lpm};
use crate::port::{Action, PortMachine};
use crate::quirks::{Quirks, detect_quirks};
use crate::wire::bos::{BosDescriptor, BosSet};
use crate::wire::ch9::{
    ConfigDescriptor, DeviceDescriptor, EndpointDescriptor, InterfaceDescriptor, SetupPacket,
    Speed, class, descriptor, device_status, ep0_max_packet, ep0_max_packet_valid,
};
use crate::wire::string::StringDescriptor;

/// `enum usb_device_state`, the part enumeration moves through.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DeviceState {
    /// Powered, not yet reset.
    Powered,
    /// Reset, address 0.
    Default,
    /// Addressed.
    Address,
    /// Configured.
    Configured,
    /// Gone.
    NotAttached,
}

hw::staged! {
    DeviceState {
        Powered => Attached,
        Default => Reset,
        Address => Configured,
        Configured => Running,
        NotAttached => Stopped,
    }
}

/// An enumerated device: what `struct usb_device` holds that the core
/// derived itself (the HCD's state lives behind `handle`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Device {
    /// The HCD's handle.
    pub handle: DeviceHandle,
    /// Bus address (`devnum`).
    pub address: u8,
    /// Speed.
    pub speed: Speed,
    /// Where it sits.
    pub topology: Topology,
    /// `udev->level`: 1 for a root-port device.
    pub level: u8,
    /// The device descriptor.
    pub descriptor: DeviceDescriptor,
    /// Endpoint 0 max packet in bytes.
    pub ep0_max_packet: u16,
    /// Quirks (`usb_detect_quirks`).
    pub quirks: Quirks,
    /// Current available from the port (`udev->bus_mA`).
    pub bus_ma: u16,
    /// State.
    pub state: DeviceState,
    /// The BOS set, when `bcdUSB >= 0x0201` and it was read.
    pub bos: Option<BosSet>,
    /// `udev->lpm_capable`.
    pub lpm_capable: bool,
    /// `udev->u1_params`/`u2_params`.
    pub lpm: Usb3Lpm,
    /// The device's U1/U2 exit latencies from its BOS (µs).
    pub exit_latencies: (u8, u16),
    /// `udev->lpm_devinit_allow`: SET_SEL succeeded.
    pub lpm_devinit_allow: bool,
    /// `udev->hub_delay` used for SET_ISOCH_DELAY.
    pub hub_delay_ns: u32,
    /// `udev->usb2_hw_lpm_allowed`.
    pub usb2_hw_lpm_allowed: bool,
    /// The configuration value selected, 0 when unconfigured.
    pub configuration: u8,
    /// `udev->string_langid`: the language id for strings, `None` until
    /// descriptor 0 was read, `Some(0)` meaning strings are unusable.
    pub string_langid: Option<u16>,
    /// USB-PERSIST applies.
    pub persist_enabled: bool,
}

impl Device {
    /// Is it a hub by device class?
    #[inline]
    #[must_use]
    pub const fn is_hub(&self) -> bool {
        self.descriptor.class == class::HUB
    }
}

pub(crate) fn check_scratch(scratch: &impl DmaBuffer, need: usize) -> Result<()> {
    let have = scratch.len();
    if need > have {
        return Err(crate::error::Invalid::BufferTooSmall { need, have }.into());
    }
    Ok(())
}

/// `usb_control_msg` with the `DELAY_CTRL_MSG` pause.
#[allow(clippy::too_many_arguments)]
pub async fn control_msg<HC: HostController, H: Hal>(
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    dev: &Device,
    setup: SetupPacket,
    data: Option<Segment>,
    timeout: Duration,
    what: Wait,
) -> Result<u32> {
    if !crate::host::control_fits(setup, data) {
        return Err(TransferError::Unsupported.during(what));
    }
    let r = host
        .control(hal, dev.handle, setup, data, timeout)
        .await
        .and_then(|n| {
            if n <= u32::from(setup.length) {
                Ok(n)
            } else {
                Err(TransferError::Babble)
            }
        })
        .map_err(|e| e.during(what));
    if dev.quirks.contains(Quirks::DELAY_CTRL_MSG) {
        hal.sleep(cfg.timeouts.delay_ctrl_msg).await;
    }
    r
}

/// `usb_get_descriptor`: up to three attempts; "retry on length 0 or
/// error; some devices are flakey", and on a reply whose type byte is
/// wrong (`-ENODATA`). A timeout is returned at once.
#[allow(clippy::too_many_arguments)]
pub async fn get_descriptor<HC: HostController, H: Hal, D: DmaBuffer>(
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    dev: &Device,
    scratch: &mut D,
    desc_type: u8,
    index: u8,
    size: u16,
    what: Wait,
) -> Result<u32> {
    check_scratch(scratch, usize::from(size))?;
    scratch.zero(0, usize::from(size));
    scratch.sync_for_device(0, usize::from(size));
    let setup = SetupPacket::get_descriptor(desc_type, index, 0, size);
    let mut result: Result<u32> = Err(Error::from(Protocol::NoMaxPacket0));
    for _ in 0..cfg.retries.descriptor_read {
        result = control_msg(
            host,
            hal,
            cfg,
            dev,
            setup,
            Some(Segment::new(scratch.bus_addr(), u32::from(size))),
            cfg.timeouts.ctrl_get,
            what,
        )
        .await;
        match result {
            Ok(0) => {}
            Ok(n) => {
                scratch.sync_for_cpu(0, n as usize);
                let got = if n > 1 { scratch.read_u8(1) } else { desc_type };
                if n <= 1 || got == desc_type {
                    return Ok(n);
                }
                result = Err(Error::from(Protocol::WrongDescriptorType {
                    expected: desc_type,
                    got,
                }));
            }
            Err(e) if e.is_timeout() || e.is_gone() => return Err(e),
            Err(_) => {}
        }
    }
    result
}

/// `get_bMaxPacketSize0`: read `size` (8 or 64) bytes of the device
/// descriptor on the default address up to `get_maxpacket0` times,
/// accepting only `bMaxPacketSize0` of 8, 16, 32, 64 or 9 with a DEVICE
/// type byte (`-EPROTO` otherwise). On the first attempt a timeout on a
/// high-speed-or-faster device returns at once ("they need a second
/// reset").
async fn get_max_packet_size0<HC: HostController, H: Hal, D: DmaBuffer>(
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    dev: &Device,
    scratch: &mut D,
    size: u16,
    first_time: bool,
) -> Result<u8> {
    check_scratch(scratch, usize::from(size))?;
    let mut rc: Result<u8> = Err(Error::from(Protocol::NoMaxPacket0));
    for _ in 0..cfg.retries.get_maxpacket0 {
        scratch.zero(0, usize::from(size));
        scratch.sync_for_device(0, usize::from(size));
        let r = control_msg(
            host,
            hal,
            cfg,
            dev,
            SetupPacket::get_descriptor(descriptor::DEVICE, 0, 0, size),
            Some(Segment::new(scratch.bus_addr(), u32::from(size))),
            cfg.timeouts.initial_descriptor,
            Wait::DeviceDescriptorFirst,
        )
        .await;
        scratch.sync_for_cpu(0, 8);
        let ty = scratch.read_u8(1);
        let maxp0 = scratch.read_u8(7);
        rc = match maxp0 {
            8 | 16 | 32 | 64 | 9 if ty == descriptor::DEVICE => Ok(maxp0),
            _ => match r {
                Ok(_) => Err(Error::from(Protocol::NoMaxPacket0)),
                Err(e) => Err(e),
            },
        };
        if rc.is_ok()
            || (rc.as_ref().is_err_and(Error::is_timeout) && first_time && dev.speed > Speed::Full)
        {
            break;
        }
    }
    rc
}

/// `hub_port_init`: reset the port, give the device an address and read
/// its descriptor, following Linux's new/old scheme ordering, retries
/// and fix-ups. `retry` is the `hub_port_connect` attempt number (picks
/// the scheme); `existing` is the device being reset and re-verified
/// (`usb_reset_and_verify_device`), `None` for a new one. Returns the
/// device in the Address state. Failed attempts release newly allocated
/// slots. After cancellation use [`Hub::release_pending`] or keep the same
/// hub for a retry, which does this before starting a new attempt.
#[allow(clippy::too_many_arguments)]
pub async fn port_init<HC: HostController, H: Hal, D: DmaBuffer>(
    hub: &mut Hub,
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    scratch: &mut D,
    port: u8,
    retry: u8,
    existing: Option<&Device>,
) -> Result<Device> {
    let t = &cfg.timeouts;
    hub.check_port(port)?;
    hub.release_pending(host, hal, cfg).await?;
    check_scratch(scratch, DeviceDescriptor::SIZE)?;
    let mut delay = t.short_reset;
    if hub.is_root() {
        delay = t.root_reset;
    }
    let old_speed = existing.map(|d| d.speed);
    if old_speed == Some(Speed::Low) {
        // "Some low speed devices have problems with the quick delay".
        delay = t.long_reset;
    }
    let initial = existing.is_none();
    let (_, speed) = hub
        .reset_port(
            host,
            hal,
            cfg,
            scratch,
            port,
            delay,
            false,
            existing.map(|d| d.handle),
        )
        .await?;
    // Don't allow speed changes at reset, except usb 3.0 to faster.
    if let Some(old) = old_speed
        && old != speed
        && !(old == Speed::Super && speed > old)
    {
        log!(hal, Debug, "device reset changed speed!");
        return Err(Protocol::SpeedChanged.into());
    }
    let ep0_maxp = match existing {
        Some(d) => d.ep0_max_packet,
        None => speed.ep0_initial_max_packet(),
    };
    log!(
        hal,
        Info,
        "{} {} USB device on port {port}",
        if initial { "new" } else { "reset" },
        speed.name()
    );
    // TT records.
    let topology = hub.child_topology(host, port, speed);
    if !topology.valid() || hub.level != topology.depth {
        return Err(crate::error::Unsupported::Topology.into());
    }
    if initial
        && speed != Speed::High
        && hub.speed == Speed::High
        && !hub.is_root()
        && topology.tt.is_none()
    {
        log!(hal, Error, "parent hub has no TT");
        return Err(crate::error::Unsupported::TransactionTranslator.into());
    }
    let do_new_scheme = cfg.policy.use_new_scheme(
        speed.is_superspeed(),
        retry,
        cfg.retries.port_init,
        hub.port_quirks.old_scheme,
    );

    if do_new_scheme {
        check_scratch(scratch, 64)?;
    }
    // The HCD's device: allocate for a new one (usb_alloc_dev ->
    // xhci_alloc_dev), reuse the handle for a reset.
    let handle = match existing {
        Some(d) => d.handle,
        None => host
            .enable_device(hal, topology, speed, t.ctrl_set)
            .await
            .map_err(|e| e.during(Wait::EnableDevice))?,
    };
    let dev = Device {
        handle,
        address: 0,
        speed,
        topology,
        level: hub.level + 1,
        descriptor: existing.map_or_else(DeviceDescriptor::default, |d| d.descriptor),
        ep0_max_packet: ep0_maxp,
        quirks: existing.map_or(Quirks::NONE, |d| d.quirks),
        bus_ma: hub.ma_per_port,
        state: DeviceState::Default,
        bos: None,
        lpm_capable: false,
        lpm: Usb3Lpm::default(),
        exit_latencies: (0, 0),
        lpm_devinit_allow: false,
        hub_delay_ns: 0,
        usb2_hw_lpm_allowed: false,
        configuration: 0,
        string_langid: None,
        persist_enabled: false,
    };
    if initial {
        hub.pending = Some(handle);
    }
    let result = finish_init(
        hub,
        host,
        hal,
        cfg,
        scratch,
        dev,
        existing,
        port,
        delay,
        do_new_scheme,
    )
    .await;
    if result.is_err() {
        hub.release_pending(host, hal, cfg).await?;
    } else {
        hub.pending = None;
    }
    result
}

// linux: hub_port_init() from the first GET_DESCRIPTOR through BOS.
// The caller retains the slot until every stage has succeeded.
#[allow(clippy::too_many_arguments)]
async fn finish_init<HC: HostController, H: Hal, D: DmaBuffer>(
    hub: &mut Hub,
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    scratch: &mut D,
    mut dev: Device,
    existing: Option<&Device>,
    port: u8,
    delay: Duration,
    do_new_scheme: bool,
) -> Result<Device> {
    let t = &cfg.timeouts;
    let handle = dev.handle;
    let speed = dev.speed;
    let ep0_maxp = dev.ep0_max_packet;

    let mut maxp0: u8 = 0;
    let mut result: Result<()> = Ok(());
    'retries: for retries in 0..cfg.retries.get_descriptor {
        if retries > 0 {
            hal.sleep(t.descriptor_retry_gap).await;
        }
        if do_new_scheme {
            // hub_enable_device: xHCI Address Device with BSR.
            host.address_device_bsr(hal, handle, t.ctrl_set)
                .await
                .map_err(|e| e.during(Wait::EnableDevice))?;
            let r = get_max_packet_size0(host, hal, cfg, &dev, scratch, 64, retries == 0).await;
            if let Ok(m) = r
                && let Some(d) = existing
                && m != d.descriptor.max_packet_size0
            {
                log!(hal, Error, "device reset changed ep0 maxpacket size!");
                return Err(Protocol::SpeedChanged.into());
            }
            let (_, reset_speed) = hub
                .reset_port(host, hal, cfg, scratch, port, delay, false, Some(handle))
                .await?;
            if reset_speed != speed {
                log!(hal, Debug, "device reset changed speed!");
                return Err(Protocol::SpeedChanged.into());
            }
            match r {
                Ok(m) => maxp0 = m,
                Err(e) => {
                    if !e.is_gone() {
                        log!(hal, Error, "device descriptor read/64, error {e}");
                    }
                    result = Err(e);
                    continue 'retries;
                }
            }
        }
        // linux: hub_set_address() returns immediately in USB_STATE_ADDRESS.
        // A retried old-scheme GET_DESCRIPTOR uses the existing address.
        if dev.state != DeviceState::Address {
            let addr_timeout = if hub.quirks.contains(Quirks::SHORT_SET_ADDRESS_REQ_TIMEOUT) {
                t.set_address_short
            } else {
                t.set_address
            };
            let mut addr: Result<u8> = Err(Error::from(Protocol::AddressRejected));
            for op in 0..cfg.retries.set_address {
                if op > 0 {
                    hal.sleep(t.set_address_retry_gap).await;
                }
                addr = host
                    .address_device(hal, handle, addr_timeout)
                    .await
                    .map_err(|e| e.during(Wait::SetAddress));
                if addr.is_ok() {
                    break;
                }
            }
            match addr {
                Ok(a) => {
                    dev.address = a;
                    hw::lifecycle::enter(hal, &mut dev.state, DeviceState::Address);
                }
                Err(e) => {
                    if !e.is_gone() {
                        log!(hal, Error, "device not accepting address, error {e}");
                    }
                    return Err(e);
                }
            }
        }
        if speed.is_superspeed() {
            log!(
                hal,
                Info,
                "new SuperSpeed{} USB device address {}",
                if speed == Speed::SuperPlus {
                    " Plus"
                } else {
                    ""
                },
                dev.address
            );
        }
        // Let SET_ADDRESS settle.
        hal.sleep(t.set_address_settle).await;
        if do_new_scheme {
            result = Ok(());
            break 'retries;
        }
        match get_max_packet_size0(host, hal, cfg, &dev, scratch, 8, retries == 0).await {
            Err(e) => {
                if !e.is_gone() {
                    log!(hal, Error, "device descriptor read/8, error {e}");
                }
                result = Err(e);
            }
            Ok(m) => {
                if let Some(d) = existing
                    && m != d.descriptor.max_packet_size0
                {
                    log!(hal, Error, "device reset changed ep0 maxpacket size!");
                    return Err(Protocol::SpeedChanged.into());
                }
                maxp0 = m;
                dev.hub_delay_ns = hub.hub_delay_ns.min(lpm::TP_TRANSMISSION_DELAY_MAX_NS);
                // usb_set_isoch_delay: SuperSpeed non-hub devices.
                if speed.is_superspeed()
                    && !dev.is_hub()
                    && let Err(e) = control_msg(
                        host,
                        hal,
                        cfg,
                        &dev,
                        SetupPacket::set_isoch_delay(dev.hub_delay_ns as u16),
                        None,
                        t.ctrl_set,
                        Wait::SetIsochDelay,
                    )
                    .await
                {
                    log!(hal, Debug, "failed set isoch delay, error {e}");
                }
                result = Ok(());
                break 'retries;
            }
        }
    }
    result?;

    // Check the ep0 maxpacket guess and correct it if necessary.
    let i = ep0_max_packet(maxp0, speed);
    if ep0_maxp == i {
        // Guess was right.
    } else if ep0_max_packet_valid(i, speed) && speed != Speed::Low {
        if speed == Speed::Full {
            log!(hal, Debug, "ep0 maxpacket = {i}");
        } else {
            log!(hal, Warn, "using ep0 maxpacket: {i}");
        }
        dev.ep0_max_packet = i;
        host.set_ep0_max_packet(hal, handle, i, t.ctrl_set)
            .await
            .map_err(|e| e.during(Wait::Ep0MaxPacket))?;
    } else {
        log!(hal, Error, "invalid ep0 maxpacket: {maxp0}");
        return Err(Protocol::InvalidEp0MaxPacket(maxp0).into());
    }

    // The full device descriptor (usb_get_device_descriptor).
    let n = get_descriptor(
        host,
        hal,
        cfg,
        &dev,
        scratch,
        descriptor::DEVICE,
        0,
        DeviceDescriptor::SIZE as u16,
        Wait::DeviceDescriptor,
    )
    .await
    .inspect_err(|e| {
        if !e.is_gone() {
            log!(hal, Error, "device descriptor read/all, error {e}");
        }
    })?;
    if n as usize != DeviceDescriptor::SIZE {
        return Err(Protocol::ShortDescriptor {
            need: DeviceDescriptor::SIZE as u16,
            got: n as u16,
        }
        .into());
    }
    let dd =
        DeviceDescriptor::parse(&DmaBytes(&*scratch)).ok_or(Protocol::WrongDescriptorType {
            expected: descriptor::DEVICE,
            got: scratch.read_u8(1),
        })?;
    dev.descriptor = dd;
    // A SuperSpeed port with a USB 2 device descriptor: warm reset it.
    if speed.is_superspeed() && dd.usb_version < 0x0300 {
        log!(
            hal,
            Error,
            "got a wrong device descriptor, warm reset device"
        );
        let r = hub
            .reset_port(
                host,
                hal,
                cfg,
                scratch,
                port,
                t.bh_reset,
                true,
                Some(handle),
            )
            .await;
        // linux: hub_port_init() discards the warm reset result.
        hw::ignore(hal, Wait::ResetDevice, r.map(drop));
        return Err(Protocol::NotReallySuperSpeed.into());
    }
    dev.quirks = detect_quirks(
        dd.vendor_id,
        dd.product_id,
        cfg.policy.amd_resume_bug && dev.level == 1,
        cfg.policy.dynamic_quirks,
    );
    dev.persist_enabled =
        crate::quirks::persist_enabled(dev.quirks, dev.is_hub(), cfg.policy.default_persist);
    if !dev.quirks.is_empty() {
        log!(hal, Debug, "quirks for this device: {:?}", dev.quirks);
    }
    // BOS and LPM.
    if dd.usb_version >= 0x0201 {
        match get_bos(host, hal, cfg, &dev, scratch).await {
            Ok(Some(bos)) => {
                dev.bos = Some(bos);
                dev.lpm_capable = lpm::supports_lpm(
                    dev.quirks,
                    speed,
                    Some(&bos),
                    (!hub.is_root()).then_some(hub.lpm_capable),
                );
                if let Some(ss) = bos.ss_cap {
                    dev.exit_latencies = (ss.u1_dev_exit_lat, ss.u2_dev_exit_lat);
                }
                if !hub.is_root()
                    && let Some(p) = lpm::parameters(
                        dev.lpm_capable,
                        speed,
                        dev.exit_latencies.0,
                        dev.exit_latencies.1,
                        hub.exit_latencies.0,
                        hub.exit_latencies.1,
                        hub.lpm,
                        &hub.descriptor,
                        u32::from(hub.level),
                        hub.level == 1,
                    )
                {
                    dev.lpm = p;
                    // usb_req_set_sel.
                    if dev.lpm_capable
                        && speed.is_superspeed()
                        && let Some(payload) = lpm::set_sel_payload(&p)
                    {
                        scratch.write_bytes(0, &payload);
                        scratch.sync_for_device(0, 6);
                        let r = control_msg(
                            host,
                            hal,
                            cfg,
                            &dev,
                            SetupPacket::set_sel(),
                            Some(Segment::new(scratch.bus_addr(), 6)),
                            t.ctrl_set,
                            Wait::SetSel,
                        )
                        .await;
                        dev.lpm_devinit_allow = r.is_ok();
                    }
                }
            }
            Err(e) if e.is_gone() => return Err(e),
            Ok(None) | Err(_) => {}
        }
    }
    dev.usb2_hw_lpm_allowed = lpm::usb2_hw_lpm_allowed(
        matches!(speed, Speed::High | Speed::Full) && dev.bos.is_some(),
        dev.bos.as_ref(),
        lpm::ConnectType::Unknown,
    );
    Ok(dev)
}

/// `usb_get_bos_descriptor`: the 5-byte header, then the whole set.
/// `Ok(None)` with `NO_BOS`, when the device cannot answer, or when the
/// set is too short (`-ENOMSG` in Linux, which the caller ignores).
pub async fn get_bos<HC: HostController, H: Hal, D: DmaBuffer>(
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    dev: &Device,
    scratch: &mut D,
) -> Result<Option<BosSet>> {
    if dev.quirks.contains(Quirks::NO_BOS) {
        log!(hal, Debug, "skipping BOS descriptor");
        return Ok(None);
    }
    let n = match get_descriptor(
        host,
        hal,
        cfg,
        dev,
        scratch,
        descriptor::BOS,
        0,
        BosDescriptor::SIZE as u16,
        Wait::BosDescriptor,
    )
    .await
    {
        Ok(n) => n,
        Err(e) if e.is_gone() => return Err(e),
        Err(_) => {
            log!(
                hal,
                Warn,
                "unable to get BOS descriptor or descriptor too short"
            );
            return Ok(None);
        }
    };
    let Some(hdr) = (n as usize >= BosDescriptor::SIZE)
        .then(|| BosDescriptor::parse(&DmaBytes(&*scratch)))
        .flatten()
    else {
        log!(
            hal,
            Warn,
            "unable to get BOS descriptor or descriptor too short"
        );
        return Ok(None);
    };
    let total = hdr.total_length;
    if usize::from(total) < BosDescriptor::SIZE {
        return Err(Protocol::ShortDescriptor {
            need: 5,
            got: total,
        }
        .into());
    }
    let total = total.min(scratch.len().min(0xffff) as u16);
    let n = get_descriptor(
        host,
        hal,
        cfg,
        dev,
        scratch,
        descriptor::BOS,
        0,
        total,
        Wait::BosDescriptor,
    )
    .await?;
    if n < u32::from(total) {
        log!(hal, Warn, "unable to get BOS descriptor set");
        return Ok(None);
    }
    Ok(BosSet::parse(&DmaBytes(&*scratch)))
}

/// What `hub_port_connect` returns.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Connect {
    /// A device was enumerated to the Address state.
    Device(Device),
    /// Nothing is connected (or the debounce failed, or the device was
    /// marked removed); the port was left powered.
    Nothing,
}

/// `hub_port_connect` for a port with a connect or enable change: debounce,
/// then up to `port_init` attempts of [`port_init`], power-cycling the
/// port halfway through; after success the `DELAY_INIT` pause and the
/// bus-powered-hub check. The caller has already disconnected any device
/// that was on the port.
///
/// This is the async wrapper over [`PortMachine`]: it performs each
/// [`Action`] in turn (port reads, change clears, sleeps until the
/// machine's deadlines, attempts, power steps). An event loop that must
/// not hold the host for the 2 s debounce drives the machine itself.
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
pub async fn port_connect<HC: HostController, H: Hal, D: DmaBuffer>(
    hub: &mut Hub,
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    scratch: &mut D,
    port: u8,
    status: crate::wire::hub::PortStatus,
    change: crate::wire::hub::PortChange,
) -> Result<Connect> {
    use crate::host::PortOp;
    use crate::wire::hub::{PortChange, PortStatus, port_feature};
    let t = &cfg.timeouts;
    hub.check_port(port)?;
    hub.release_pending(host, hal, cfg).await?;
    if !status.connected() || change.any(PortChange::CONNECTION) {
        hub.removed_bits &= !(1 << port);
    }
    let ss = hub.port_is_superspeed(host, port);
    let unit_load: u16 = if ss { 150 } else { 100 };
    let (mut pm, mut action) =
        PortMachine::connect(hal.now(), cfg, hub.power_on_good_delay(cfg), status, change);
    let clear_csc = PortOp::Clear(port_feature::C_CONNECTION);
    let mut last = Error::Device(Fault::EnumerationFailed);
    loop {
        action = match action {
            Action::Poll {
                at,
                clear_connect_change,
            } => {
                let r = async {
                    if clear_connect_change {
                        hub.port_op(host, hal, cfg, port, clear_csc).await?;
                    }
                    sleep_until(hal, at, false).await;
                    hub.port_status(host, hal, cfg, scratch, port).await
                }
                .await;
                match r {
                    Ok((s, c)) => pm.on_status(hal.now(), s, c),
                    Err(e) if e.is_gone() => return Err(e),
                    // linux: hub_port_debounce() returns the error and
                    // hub_port_connect() treats it as a failed debounce.
                    Err(_) => Action::Settled {
                        status: PortStatus(0),
                        debounce_failed: true,
                        clear_connect_change: false,
                    },
                }
            }
            Action::Settled {
                status,
                debounce_failed,
                clear_connect_change,
            } => {
                if clear_connect_change {
                    match hub.port_op(host, hal, cfg, port, clear_csc).await {
                        Err(e) if e.is_gone() => return Err(e),
                        r => hw::ignore(hal, Wait::PortFeature, r),
                    }
                }
                if debounce_failed {
                    log!(hal, Error, "port {port} connect-debounce failed");
                }
                if !status.connected() || hub.removed_bits & (1 << port) != 0 {
                    pm.stop();
                    // Switch power back on if the port lost it (a reset root hub).
                    if hub.port_power_switchable() && !status.powered(ss) {
                        hub.set_port_power(host, hal, cfg, port, true).await?;
                    }
                    if status.enabled() {
                        hub.disable_port(host, hal, cfg, port).await?;
                    }
                    return Ok(Connect::Nothing);
                }
                pm.start()
            }
            Action::Init { attempt } => {
                match port_init(hub, host, hal, cfg, scratch, port, attempt, None).await {
                    Ok(mut dev) => {
                        hub.pending = Some(dev.handle);
                        if dev.quirks.contains(Quirks::DELAY_INIT) {
                            hal.sleep(t.delay_init_connect).await;
                        }
                        // Consecutive bus-powered hubs aren't reliable.
                        match bus_powered_hub_check(host, hal, cfg, &dev, scratch, unit_load).await
                        {
                            Ok(()) => {
                                pm.on_init(hal.now(), true, false);
                                hw::lifecycle::enter(hal, &mut dev.state, DeviceState::Address);
                                hub.pending = None;
                                hub.set_attached(port, true);
                                return Ok(Connect::Device(dev));
                            }
                            Err(e) => {
                                hub.release_pending(host, hal, cfg).await?;
                                hub.disable_port(host, hal, cfg, port).await?;
                                if matches!(
                                    e,
                                    Error::Device(Fault::Protocol(
                                        Protocol::BusPoweredHubOnBusPower
                                    ))
                                ) {
                                    return Err(e);
                                }
                                last = e;
                                pm.on_init(hal.now(), false, true)
                            }
                        }
                    }
                    Err(e) if hub.pending.is_some() || matches!(e, Error::Invalid(_)) => {
                        return Err(e);
                    }
                    Err(e) => {
                        last = e;
                        let r = hub.disable_port(host, hal, cfg, port).await;
                        hw::ignore(hal, Wait::PortFeature, r);
                        // -ENOTCONN / -ENOTSUPP: don't retry.
                        let retry = !matches!(
                            e,
                            Error::Device(
                                Fault::Disconnected
                                    | Fault::Protocol(
                                        Protocol::NotReallySuperSpeed
                                            | Protocol::BusPoweredHubOnBusPower
                                    )
                            ) | Error::Gone
                                | Error::Unsupported(_)
                        );
                        pm.on_init(hal.now(), false, retry)
                    }
                }
            }
            Action::PowerOff { until } => {
                log!(hal, Info, "port {port} attempt power cycle");
                hub.set_port_power(host, hal, cfg, port, false).await?;
                sleep_until(hal, until, true).await;
                pm.on_power(hal.now())
            }
            Action::PowerOn { until } => {
                hub.set_port_power(host, hal, cfg, port, true).await?;
                sleep_until(hal, until, true).await;
                pm.on_power(hal.now())
            }
            Action::GiveUp | Action::Done => break,
        };
    }
    if !last.is_gone() {
        log!(hal, Error, "port {port} unable to enumerate USB device");
    }
    let r = hub.disable_port(host, hal, cfg, port).await;
    hw::ignore(hal, Wait::PortFeature, r);
    Err(if last.is_gone() {
        last
    } else {
        Error::Device(Fault::EnumerationFailed)
    })
}

/// `hub_port_connect`'s check that a bus-powered hub is not plugged into
/// a port that cannot power it (`bus_mA <= unit_load`: GET_STATUS must say
/// self-powered).
async fn bus_powered_hub_check<HC: HostController, H: Hal, D: DmaBuffer>(
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    dev: &Device,
    scratch: &mut D,
    unit_load: u16,
) -> Result<()> {
    if !(dev.is_hub() && dev.bus_ma <= unit_load) {
        return Ok(());
    }
    let n = control_msg(
        host,
        hal,
        cfg,
        dev,
        SetupPacket::get_device_status(),
        Some(Segment::new(scratch.bus_addr(), 2)),
        cfg.timeouts.ctrl_get,
        Wait::DeviceStatus,
    )
    .await
    .inspect_err(|e| log!(hal, Debug, "get status failed: {e}"))?;
    let self_powered = n >= 2 && {
        scratch.sync_for_cpu(0, 2);
        scratch.read_u16_le(0) & device_status::SELF_POWERED != 0
    };
    if !self_powered {
        log!(hal, Error, "can't connect bus-powered hub to this port");
        return Err(Protocol::BusPoweredHubOnBusPower.into());
    }
    Ok(())
}

/// Sleep until `at` on the caller's clock. `exact`: keep sleeping when
/// the sleep returns early (a fixed delay); otherwise one sleep is enough
/// (a poll: looking early is harmless).
async fn sleep_until<H: Sleep + ?Sized>(hal: &H, at: hw::Instant, exact: bool) {
    loop {
        let now = hal.now();
        if now >= at {
            return;
        }
        hal.sleep(at.since(now)).await;
        if !exact {
            return;
        }
    }
}

/// `usb_get_configuration` for configuration `index`: read 9 bytes (255
/// with `WINDOWS_CONFIG_REQ_SIZE`), then `wTotalLength` of them into
/// `scratch`, with the `DELAY_INIT` pause between. Returns the bytes in
/// `scratch` to parse. A stall on the first read is Linux's "chopping to
/// n configs" (`Protocol::NoConfigurations` when `index == 0`).
pub async fn read_configuration<HC: HostController, H: Hal, D: DmaBuffer>(
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    dev: &Device,
    scratch: &mut D,
    index: u8,
) -> Result<usize> {
    let t = &cfg.timeouts;
    let req_size: u16 = if dev.quirks.contains(Quirks::WINDOWS_CONFIG_REQ_SIZE) {
        255
    } else {
        ConfigDescriptor::SIZE as u16
    };
    let n = get_descriptor(
        host,
        hal,
        cfg,
        dev,
        scratch,
        descriptor::CONFIG,
        index,
        req_size,
        Wait::ConfigDescriptor,
    )
    .await
    .inspect_err(|e| {
        if !e.is_gone() {
            log!(
                hal,
                Error,
                "unable to read config index {index} descriptor/start: {e}"
            );
        }
    })?;
    if n < 4 {
        log!(
            hal,
            Error,
            "config index {index} descriptor too short (asked for {req_size}, got {n})"
        );
        return Err(Protocol::ShortDescriptor {
            need: 4,
            got: n as u16,
        }
        .into());
    }
    let total = scratch.read_u16_le(2);
    let length = usize::from(total).max(ConfigDescriptor::SIZE);
    if length > scratch.len() {
        return Err(crate::error::Invalid::BufferTooSmall {
            need: length,
            have: scratch.len(),
        }
        .into());
    }
    if dev.quirks.contains(Quirks::DELAY_INIT) {
        hal.sleep(t.delay_init_config).await;
    }
    if n as usize >= length {
        return Ok(length);
    }
    let n = get_descriptor(
        host,
        hal,
        cfg,
        dev,
        scratch,
        descriptor::CONFIG,
        index,
        length as u16,
        Wait::ConfigDescriptor,
    )
    .await
    .inspect_err(|e| {
        if !e.is_gone() {
            log!(
                hal,
                Error,
                "unable to read config index {index} descriptor/all"
            );
        }
    })?;
    let n = n as usize;
    if n < length {
        log!(
            hal,
            Warn,
            "config index {index} descriptor too short (expected {length}, got {n})"
        );
    }
    Ok(n.min(length))
}

/// The number of configurations to read (`usb_get_configuration`:
/// capped at `USB_MAXCONFIG`, forced to 1 with `FORCE_ONE_CONFIG`).
pub fn num_configurations(dev: &Device) -> Result<u8> {
    let mut n = dev.descriptor.num_configurations;
    if n > MAX_CONFIG {
        n = MAX_CONFIG;
    }
    if n == 0 {
        if dev.quirks.contains(Quirks::FORCE_ONE_CONFIG) {
            return Ok(1);
        }
        return Err(Protocol::NoConfigurations.into());
    }
    Ok(n)
}

/// What `usb_choose_configuration` looks at per configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConfigCandidate {
    /// bConfigurationValue.
    pub value: u8,
    /// `usb_get_max_power` in mA.
    pub max_power_ma: u16,
    /// The first interface's first altsetting, if any.
    pub first_interface: Option<InterfaceDescriptor>,
}

/// `usb_choose_configuration` (`generic.c`) with `CONFIG_USB_NET_RNDIS_HOST`
/// off: skip configurations drawing more than `bus_ma`; audio devices
/// prefer a UAC3 configuration else the first; a first RNDIS/ActiveSync
/// configuration is skipped when there are others; otherwise the first
/// configuration whose first interface is not vendor-specific wins (for a
/// non-vendor-specific device), else the first. Returns the chosen
/// `bConfigurationValue`.
#[must_use]
pub fn choose_configuration(
    device_class: u8,
    bus_ma: u16,
    candidates: &[ConfigCandidate],
) -> Option<u8> {
    let is_rndis =
        |d: &InterfaceDescriptor| d.class == class::COMM && d.sub_class == 2 && d.protocol == 0xff;
    let is_activesync =
        |d: &InterfaceDescriptor| d.class == 0xef && d.sub_class == 1 && d.protocol == 1;
    let mut best: Option<&ConfigCandidate> = None;
    let n = candidates.len();
    for (i, c) in candidates.iter().enumerate() {
        if c.max_power_ma > bus_ma {
            continue;
        }
        if let Some(d) = c.first_interface
            && d.class == 0x01
        {
            // Audio: a UAC3 config (protocol 0x30) wins; else the first.
            if d.protocol == 0x30 {
                best = Some(c);
                break;
            } else if i == 0 {
                best = Some(c);
            }
            continue;
        }
        if i == 0
            && n > 1
            && c.first_interface
                .is_some_and(|d| is_rndis(&d) || is_activesync(&d))
        {
            continue;
        }
        if device_class != class::VENDOR_SPEC
            && c.first_interface
                .is_some_and(|d| d.class != class::VENDOR_SPEC)
        {
            best = Some(c);
            break;
        } else if best.is_none() {
            best = Some(c);
        }
    }
    best.map(|c| c.value)
}

/// `usb_set_configuration`: configure the endpoints of every interface's
/// altsetting 0 on the host (`usb_hcd_alloc_bandwidth`), then send
/// SET_CONFIGURATION; the device moves to Configured. `Configuration`
/// must be `config` as parsed from the blob of the chosen descriptor.
pub async fn set_configuration<
    HC: HostController,
    H: Hal,
    const I: usize,
    const E: usize,
    const R: usize,
>(
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    dev: &mut Device,
    config: &Configuration<I, E, R>,
) -> Result<()> {
    let value = config.desc.configuration_value;
    let draw = config.desc.max_power_ma(dev.speed);
    if draw > dev.bus_ma {
        log!(
            hal,
            Warn,
            "new config #{value} exceeds power limit by {}mA",
            draw - dev.bus_ma
        );
    }
    let mut eps: [EndpointInfo; E] = [EndpointInfo {
        desc: EndpointDescriptor::default(),
        companion: None,
    }; E];
    let mut n = 0;
    for e in config.endpoints() {
        if e.altsetting == 0 && n < E {
            eps[n] = to_host_ep(e);
            n += 1;
        }
    }
    host.configure_endpoints(hal, dev.handle, &eps[..n], cfg.timeouts.ctrl_set)
        .await
        .map_err(|e| e.during(Wait::ConfigureEndpoints))?;
    let r = control_msg(
        host,
        hal,
        cfg,
        dev,
        SetupPacket::set_configuration(value),
        None,
        cfg.timeouts.ctrl_set,
        Wait::SetConfiguration,
    )
    .await;
    match r {
        Ok(_) => {
            dev.configuration = value;
            hw::lifecycle::enter(hal, &mut dev.state, DeviceState::Configured);
            Ok(())
        }
        Err(e) => {
            // "All the old state is gone": drop the endpoints again.
            // linux: usb_set_configuration() drops the bandwidth again and
            // ignores the result.
            let r = host
                .configure_endpoints(hal, dev.handle, &[], cfg.timeouts.ctrl_set)
                .await;
            hw::ignore(hal, Wait::ConfigureEndpoints, r);
            dev.configuration = 0;
            hw::lifecycle::enter(hal, &mut dev.state, DeviceState::Address);
            Err(e)
        }
    }
}

/// The parse context for `dev`'s configuration descriptors.
#[must_use]
pub const fn parse_context(dev: &Device) -> crate::config::ParseContext {
    crate::config::ParseContext {
        speed: dev.speed,
        bcd_usb: dev.descriptor.usb_version,
        quirks: dev.quirks,
        vendor_id: dev.descriptor.vendor_id,
        product_id: dev.descriptor.product_id,
    }
}

/// `usb_new_device` from `usb_enumerate_device` to the generic driver's
/// `usb_set_configuration`: read every configuration
/// (`usb_get_configuration`), pick one with [`choose_configuration`],
/// read it again into `scratch`, parse it and [`set_configuration`].
/// On return `scratch` holds the chosen blob, so the byte ranges in the
/// returned [`Configuration`] (class descriptors) are valid until the
/// caller reuses it. `Protocol::NoConfigurations` when none is usable
/// ("no configuration chosen from N choices").
///
/// The caller picks the sizes: `I` interfaces, `E` endpoints and `R` raw
/// bytes kept ([`Configuration::raw`]; a large UAC2 device needs more
/// than [`RAW_DEFAULT`](crate::config::RAW_DEFAULT), and
/// [`Configuration::raw_complete`] says whether `R` sufficed).
pub async fn configure<
    HC: HostController,
    H: Hal,
    D: DmaBuffer,
    const I: usize,
    const E: usize,
    const R: usize,
>(
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    dev: &mut Device,
    scratch: &mut D,
) -> Result<Configuration<I, E, R>> {
    let n = num_configurations(dev)?;
    let ctx = parse_context(dev);
    let mut cands = [ConfigCandidate {
        value: 0,
        max_power_ma: 0,
        first_interface: None,
    }; MAX_CONFIG as usize];
    let mut found = 0usize;
    let mut indices = [0u8; MAX_CONFIG as usize];
    for index in 0..n {
        let len = match read_configuration(host, hal, cfg, dev, scratch, index).await {
            Ok(len) => len,
            Err(e) if e.is_gone() => return Err(e),
            // "chopping to N config(s)".
            Err(_) => break,
        };
        let Ok(c) = Configuration::<I, E>::parse(&DmaBytes(&*scratch), len, ctx) else {
            log!(hal, Warn, "config index {index} did not parse, skipping");
            continue;
        };
        cands[found] = ConfigCandidate {
            value: c.desc.configuration_value,
            max_power_ma: c.desc.max_power_ma(dev.speed),
            first_interface: c.interfaces().first().map(|i| i.desc),
        };
        indices[found] = index;
        found += 1;
    }
    let Some(value) = choose_configuration(dev.descriptor.class, dev.bus_ma, &cands[..found])
    else {
        log!(hal, Error, "no configuration chosen from {found} choices");
        return Err(Protocol::NoConfigurations.into());
    };
    let pick = cands[..found]
        .iter()
        .position(|c| c.value == value)
        .unwrap_or(0);
    let len = read_configuration(host, hal, cfg, dev, scratch, indices[pick]).await?;
    let config = Configuration::<I, E, R>::parse(&DmaBytes(&*scratch), len, ctx)
        .map_err(|_| Error::from(Protocol::InvalidConfiguration))?;
    set_configuration(host, hal, cfg, dev, &config).await?;
    Ok(config)
}

fn to_host_ep(e: &CfgEndpoint) -> EndpointInfo {
    EndpointInfo {
        desc: e.desc,
        companion: e.companion,
    }
}

/// `usb_set_interface`: refuse with `NO_SET_INTF` (Linux skips the
/// request and returns success only when `alternate == 0`... it returns
/// `-EPIPE` otherwise), reconfigure the host with the other interfaces'
/// current endpoints plus this altsetting's, then SET_INTERFACE.
/// `current` is the altsetting each interface is on, indexed like
/// `config.interfaces()` by interface number (`None` = altsetting 0).
#[allow(clippy::too_many_arguments)]
pub async fn set_interface<
    HC: HostController,
    H: Hal,
    const I: usize,
    const E: usize,
    const R: usize,
>(
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    dev: &Device,
    config: &Configuration<I, E, R>,
    current_alts: &mut [u8; 32],
    interface: u8,
    alternate: u8,
) -> Result<()> {
    if dev.quirks.contains(Quirks::NO_SET_INTF) {
        if alternate == 0 {
            return Ok(());
        }
        return Err(TransferError::Stall.during(Wait::SetInterface));
    }
    if config.interface(interface, alternate).is_none() {
        return Err(crate::error::Invalid::Endpoint(interface).into());
    }
    let mut alts = *current_alts;
    alts[usize::from(interface) % 32] = alternate;
    let mut eps: [EndpointInfo; E] = [EndpointInfo {
        desc: EndpointDescriptor::default(),
        companion: None,
    }; E];
    let mut n = 0;
    for e in config.endpoints() {
        if e.altsetting == alts[usize::from(e.interface) % 32] && n < E {
            eps[n] = to_host_ep(e);
            n += 1;
        }
    }
    host.configure_endpoints(hal, dev.handle, &eps[..n], cfg.timeouts.ctrl_set)
        .await
        .map_err(|e| e.during(Wait::ConfigureEndpoints))?;
    let r = control_msg(
        host,
        hal,
        cfg,
        dev,
        SetupPacket::set_interface(interface, alternate),
        None,
        cfg.timeouts.ctrl_set,
        Wait::SetInterface,
    )
    .await;
    match r {
        // A stall from a device with one altsetting is tolerated
        // ("usb_set_interface: -EPIPE on a single-altsetting interface").
        Err(e) if e.is_stall() && alternate == 0 => {}
        Err(e) => return Err(e),
        Ok(_) => {}
    }
    *current_alts = alts;
    Ok(())
}

/// `usb_clear_halt`: CLEAR_FEATURE(ENDPOINT_HALT) on the device, then the
/// host's endpoint reset (`usb_reset_endpoint`).
pub async fn clear_halt<HC: HostController, H: Hal>(
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    dev: &Device,
    endpoint: u8,
) -> Result<()> {
    control_msg(
        host,
        hal,
        cfg,
        dev,
        SetupPacket::clear_endpoint_halt(endpoint),
        None,
        cfg.timeouts.ctrl_set,
        Wait::ClearHalt,
    )
    .await?;
    host.reset_endpoint(hal, dev.handle, endpoint, cfg.timeouts.ctrl_set)
        .await
        .map_err(|e| e.during(Wait::ClearHalt))
}

/// `usb_string`: read string `index` into `scratch` (the descriptor,
/// trimmed as `usb_string_sub` trims it) and return its length. Reads
/// descriptor 0 for the language id first (`usb_get_langid`), defaulting
/// to English when the device's table is malformed and giving up on
/// strings entirely (`string_langid = Some(0)`) when it cannot be read.
pub async fn get_string<HC: HostController, H: Hal, D: DmaBuffer>(
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    dev: &mut Device,
    scratch: &mut D,
    index: u8,
) -> Result<usize> {
    if index == 0 {
        return Err(crate::error::Invalid::Endpoint(0).into());
    }
    if dev.string_langid.is_none() {
        match string_sub(host, hal, cfg, dev, scratch, 0, 0).await {
            Ok(n) if n >= 4 => {
                scratch.sync_for_cpu(0, 4);
                dev.string_langid = Some(scratch.read_u16_le(2));
            }
            Ok(_) | Err(Error::Device(Fault::Protocol(Protocol::WrongDescriptorType { .. }))) => {
                log!(
                    hal,
                    Error,
                    "language id specifier not provided by device, defaulting to English"
                );
                dev.string_langid = Some(StringDescriptor::LANGID_ENGLISH_US);
            }
            Err(e) => {
                log!(hal, Info, "string descriptor 0 read error: {e}");
                dev.string_langid = Some(0);
                return Err(e);
            }
        }
    }
    let langid = dev.string_langid.unwrap_or(0);
    if langid == 0 {
        return Err(TransferError::Stall.during(Wait::StringDescriptor));
    }
    string_sub(host, hal, cfg, dev, scratch, langid, index).await
}

/// `usb_string_sub`: try 255 bytes (unless `STRING_FETCH_255`), then the
/// length byte and exactly that many; trim to `bLength` and an even
/// count.
async fn string_sub<HC: HostController, H: Hal, D: DmaBuffer>(
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    dev: &Device,
    scratch: &mut D,
    langid: u16,
    index: u8,
) -> Result<usize> {
    let mut rc: Result<u32> = Err(TransferError::Stall.during(Wait::StringDescriptor));
    if !dev.quirks.contains(Quirks::STRING_FETCH_255) {
        rc = get_string_raw(host, hal, cfg, dev, scratch, langid, index, 255).await;
    }
    if rc.as_ref().is_ok_and(|n| *n < 2) || rc.is_err() {
        rc = get_string_raw(host, hal, cfg, dev, scratch, langid, index, 2).await;
        if rc == Ok(2) {
            scratch.sync_for_cpu(0, 2);
            let len = u16::from(scratch.read_u8(0));
            rc = get_string_raw(host, hal, cfg, dev, scratch, langid, index, len).await;
        }
    }
    let n = rc? as usize;
    if n < 2 {
        return Err(Protocol::ShortDescriptor {
            need: 2,
            got: n as u16,
        }
        .into());
    }
    scratch.sync_for_cpu(0, n);
    let mut rc = n;
    let blen = usize::from(scratch.read_u8(0));
    if blen < rc {
        rc = blen;
    }
    rc -= rc & 1;
    if rc < 2 {
        return Err(Protocol::ShortDescriptor {
            need: 2,
            got: rc as u16,
        }
        .into());
    }
    Ok(rc)
}

/// `usb_get_string`: three attempts, retrying on a zero-length reply or a
/// stall, and on a wrong type byte (`-ENODATA`).
#[allow(clippy::too_many_arguments)]
async fn get_string_raw<HC: HostController, H: Hal, D: DmaBuffer>(
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    dev: &Device,
    scratch: &mut D,
    langid: u16,
    index: u8,
    size: u16,
) -> Result<u32> {
    let size = size.min(scratch.len().min(255) as u16);
    if size == 0 {
        return Err(crate::error::Invalid::BufferTooSmall { need: 2, have: 0 }.into());
    }
    let mut result: Result<u32> = Err(Error::from(Protocol::ShortDescriptor { need: 2, got: 0 }));
    for _ in 0..cfg.retries.descriptor_read {
        result = control_msg(
            host,
            hal,
            cfg,
            dev,
            SetupPacket::get_descriptor(descriptor::STRING, index, langid, size),
            Some(Segment::new(scratch.bus_addr(), u32::from(size))),
            cfg.timeouts.ctrl_get,
            Wait::StringDescriptor,
        )
        .await;
        match result {
            Ok(0) => {}
            Err(e) if e.is_stall() => {}
            Err(e) => return Err(e),
            Ok(n) => {
                scratch.sync_for_cpu(0, n as usize);
                if n <= 1 || scratch.read_u8(1) == descriptor::STRING {
                    return Ok(n);
                }
                result = Err(Protocol::WrongDescriptorType {
                    expected: descriptor::STRING,
                    got: scratch.read_u8(1),
                }
                .into());
            }
        }
    }
    result
}

/// `usb_disconnect` as the core sees it: release the HCD's device and
/// forget the port's child. Release the slot's buffers only on success.
/// A failed Disable Slot leaves the handle and attached bit for retry.
pub async fn disconnect<HC: HostController, H: Hal>(
    hub: &mut Hub,
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    dev: &mut Device,
) -> Result<()> {
    let port = if hub.is_root() {
        dev.topology.root_port
    } else {
        dev.topology.parent_port
    };
    hub.check_port(port)?;
    host.disable_device(hal, dev.handle, cfg.timeouts.ctrl_set)
        .await
        .map_err(|e| e.during(Wait::DisableDevice))?;
    hw::lifecycle::enter(hal, &mut dev.state, DeviceState::NotAttached);
    hub.set_attached(port, false);
    Ok(())
}

/// Linux `descriptors_changed`'s device-descriptor half: did the device
/// descriptor change across a reset (`usb_reset_and_verify_device`
/// re-enumerates when it did)?
#[must_use]
pub fn device_descriptor_changed(old: &DeviceDescriptor, new: &DeviceDescriptor) -> bool {
    old != new
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cand(value: u8, power: u16, class: u8, sub: u8, proto: u8) -> ConfigCandidate {
        ConfigCandidate {
            value,
            max_power_ma: power,
            first_interface: Some(InterfaceDescriptor {
                class,
                sub_class: sub,
                protocol: proto,
                ..InterfaceDescriptor::default()
            }),
        }
    }

    #[test]
    fn choose_configuration_rules() {
        // Vendor-specific first, class second: the class config wins.
        let c = [cand(1, 100, 0xff, 0, 0), cand(2, 100, 8, 6, 0x50)];
        assert_eq!(choose_configuration(0, 500, &c), Some(2));
        // Over the power budget: skipped.
        let c = [cand(1, 900, 8, 6, 0x50), cand(2, 100, 8, 6, 0x50)];
        assert_eq!(choose_configuration(0, 500, &c), Some(2));
        // All vendor-specific: the first.
        let c = [cand(1, 100, 0xff, 0, 0), cand(2, 100, 0xff, 0, 0)];
        assert_eq!(choose_configuration(0, 500, &c), Some(1));
        // RNDIS first with another config: skipped.
        let c = [cand(1, 100, 2, 2, 0xff), cand(2, 100, 2, 6, 0)];
        assert_eq!(choose_configuration(0, 500, &c), Some(2));
        // RNDIS as the only config: taken (non-vendor class).
        let c = [cand(1, 100, 2, 2, 0xff)];
        assert_eq!(choose_configuration(0, 500, &c), Some(1));
        // Audio: UAC3 preferred over the first.
        let c = [cand(1, 100, 1, 1, 0x20), cand(2, 100, 1, 1, 0x30)];
        assert_eq!(choose_configuration(0, 500, &c), Some(2));
        let c = [cand(1, 100, 1, 1, 0x20), cand(2, 100, 1, 1, 0x20)];
        assert_eq!(choose_configuration(0, 500, &c), Some(1));
        // No interfaces at all: the first usable.
        let c = [ConfigCandidate {
            value: 3,
            max_power_ma: 0,
            first_interface: None,
        }];
        assert_eq!(choose_configuration(0, 500, &c), Some(3));
        assert_eq!(
            choose_configuration(0, 50, &[cand(1, 100, 8, 6, 0x50)]),
            None
        );
    }
}
