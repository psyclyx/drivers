//! The control path: configuration ([`Config`], [`Timeouts`],
//! [`Retries`]) and the [`Controller`], whose `async fn`s send the class
//! requests Linux sends at probe and at stream prepare
//! (`snd_usb_init_sample_rate`, `set_sample_rate_v1`,
//! `set_sample_rate_v2v3`, the clock walk, `parse_audio_format_rates_v2v3`,
//! `snd_usb_init_pitch`, `endpoint_set_interface`).
//!
//! Every request goes through the USB core's `control_msg` (so the core's
//! `DELAY_CTRL_MSG` applies) with Linux's `USB_CTRL_GET/SET_TIMEOUT`, then
//! pauses as the `CTL_MSG_DELAY*` quirks say. The only `Pending` is
//! [`Sleep::sleep`], inside the host's bounded control transfers and the
//! fixed delays of [`Timeouts`]. Nothing here polls a register, so there
//! is no [`hw::Bound`]: every bound is a transfer timeout the host enforces
//! or a fixed pause.

use core::time::Duration;

use hw::{Barrier, ByteSource as _, DmaBuffer, DmaBytes, Segment, Sleep, log};
use usb::config::Configuration;
use usb::enumerate::{self, Device};
use usb::host::{HostController, TransferError};
use usb::wire::ch9::SetupPacket;

use crate::clock::{Action, Answer, Walk, WalkPolicy};
use crate::error::{self, Error, ErrorExt as _, Invalid, Protocol, Result, Unsupported, Wait};
use crate::format::{AudioFormat, Request, find_format, fixed_rate_without_range};
use crate::function::{AudioFunction, DeviceInfo, log_skipped};
use crate::packet::{PacketSizer, SizerParams};
use crate::quirks::{AudioQuirks, quirk_flags, swap_base_rate};
use crate::wire::Uac;
use crate::wire::ac::{CX_CLOCK_SELECTOR, control_readable, control_writeable, cs};
use crate::wire::request::{self, rate_bytes_v1};
use crate::wire::stream::{RateRange, RateSet, ep_attr, range_block_len, range_count, rates_v2};

/// `USB_ID_VENDOR(chip->usb_id) == 0x0644` in `set_sample_rate_v2v3`:
/// TEAC devices need the altsetting set again when the base-rate family
/// changes.
const VENDOR_TEAC: u16 = 0x0644;

/// Every transfer bound and fixed delay, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// A class GET request (`snd_usb_ctl_msg`: `USB_CTRL_GET_TIMEOUT`, 5 s).
    pub ctrl_get: Duration,
    /// A class SET request (`USB_CTRL_SET_TIMEOUT`, 5 s).
    pub ctrl_set: Duration,
    /// First back-off of `endpoint_set_interface`'s `-EPROTO` retry
    /// (`msleep(5 * (1 << (retries - 1)))`, 5 ms doubling).
    pub set_interface_retry: Duration,
    /// `QUIRK_FLAG_IFACE_DELAY`: pause after SET_INTERFACE (50 ms).
    pub iface_delay: Duration,
    /// `QUIRK_FLAG_CTL_MSG_DELAY`: pause after a class request (20 ms).
    pub ctl_msg_delay: Duration,
    /// `QUIRK_FLAG_CTL_MSG_DELAY_1M` (1 ms).
    pub ctl_msg_delay_1m: Duration,
    /// `QUIRK_FLAG_CTL_MSG_DELAY_5M` (5 ms).
    pub ctl_msg_delay_5m: Duration,
    /// Waiting for an endpoint's packets to be cancelled
    /// (`wait_clear_urbs`, 1000 ms).
    pub cancel: Duration,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        ctrl_get: hw::time::s(5),
        ctrl_set: hw::time::s(5),
        set_interface_retry: hw::time::ms(5),
        iface_delay: hw::time::ms(50),
        ctl_msg_delay: hw::time::ms(20),
        ctl_msg_delay_1m: hw::time::ms(1),
        ctl_msg_delay_5m: hw::time::ms(5),
        cancel: hw::time::ms(1000),
    };
}

/// Every retry count, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `endpoint_set_interface`: retries of SET_INTERFACE on a
    /// transaction error (`-EPROTO`, 5).
    pub set_interface: u8,
    /// `set_sample_rate_v1`: failed rate read-backs after which the
    /// read-back is skipped (`chip->sample_rate_read_error > 2`, so 3).
    pub rate_read_errors: u8,
}

impl Retries {
    /// Linux's values.
    pub const LINUX: Self = Self {
        set_interface: 5,
        rate_read_errors: 3,
    };
}

/// The driver's configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Bounds and delays.
    pub timeouts: Timeouts,
    /// Retry counts.
    pub retries: Retries,
    /// Device quirks (`chip->quirk_flags`).
    pub quirks: AudioQuirks,
    /// Linux's `autoclock` module parameter (on): fall over to another
    /// clock-selector input when the current source is invalid.
    pub autoclock: bool,
}

impl Config {
    /// Linux's defaults for a device without quirks.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
        retries: Retries::LINUX,
        quirks: AudioQuirks::NONE,
        autoclock: true,
    };

    /// Linux's defaults for the device `vendor:product` with the given
    /// manufacturer and product strings (what `quirk_flags_table[]` is
    /// keyed on; pass `None` for a string the device does not have).
    #[must_use]
    pub fn for_usb(
        vendor: u16,
        product: u16,
        manufacturer: Option<&str>,
        product_name: Option<&str>,
    ) -> Self {
        Self {
            quirks: quirk_flags(vendor, product, manufacturer, product_name),
            ..Self::LINUX
        }
    }

    /// [`Config::for_usb`] from an enumerated device's descriptor, without
    /// strings (string-keyed rows then do not match).
    #[must_use]
    pub fn for_device(dev: &Device) -> Self {
        Self::for_usb(
            dev.descriptor.vendor_id,
            dev.descriptor.product_id,
            None,
            None,
        )
    }
}

/// The values the quirks select, resolved once at attach (the flags stay
/// in [`Config::quirks`] for display).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Params {
    /// `snd_usb_ctl_msg_quirk`: the pause after each class request
    /// (`CTL_MSG_DELAY`, else `_1M`, else `_5M`).
    pub ctl_msg_delay: Option<Duration>,
    /// `QUIRK_FLAG_IFACE_DELAY`: the pause after SET_INTERFACE.
    pub iface_delay: Option<Duration>,
}

impl Params {
    /// The values `cfg`'s quirks select from its timeouts.
    #[must_use]
    pub const fn resolve(cfg: &Config) -> Self {
        let q = cfg.quirks;
        let t = &cfg.timeouts;
        let ctl_msg_delay = if q.contains(AudioQuirks::CTL_MSG_DELAY) {
            Some(t.ctl_msg_delay)
        } else if q.contains(AudioQuirks::CTL_MSG_DELAY_1M) {
            Some(t.ctl_msg_delay_1m)
        } else if q.contains(AudioQuirks::CTL_MSG_DELAY_5M) {
            Some(t.ctl_msg_delay_5m)
        } else {
            None
        };
        Self {
            ctl_msg_delay,
            iface_delay: if q.contains(AudioQuirks::IFACE_DELAY) {
                Some(t.iface_delay)
            } else {
                None
            },
        }
    }
}

/// What the driver learned about the device at run time (Linux keeps it
/// beside the quirks in `struct snd_usb_audio`; here it is apart from the
/// configuration).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// `chip->sample_rate_read_error`: failed UAC1 rate read-backs; at
    /// [`Retries::rate_read_errors`] the read-back is skipped.
    pub sample_rate_read_errors: u8,
}

/// Everything a control-path call touches on the bus, borrowed from the
/// caller: the host, the device, the core's configuration and parsed
/// configuration (SET_INTERFACE reconfigures the host's endpoints from
/// it), the device's current altsettings (shared with other class drivers
/// on the device), and a scratch DMA buffer for data stages (at least
/// [`Bus::MIN_SCRATCH`] bytes; a UAC2 range reply is truncated to fit).
/// `R` is the configuration's raw-byte capacity (the class descriptors
/// are read from it): pick one that holds the device's whole
/// configuration, which a large UAC2 device can make several KiB.
///
/// `HC` may be `&mut XhciHost<..>`: a borrowed host is a
/// [`HostController`] too.
pub struct Bus<
    'a,
    HC,
    H,
    D,
    const I: usize,
    const E: usize,
    const R: usize = { usb::config::RAW_DEFAULT },
> {
    /// The host controller.
    pub host: &'a mut HC,
    /// The HAL.
    pub hal: &'a H,
    /// The USB core's configuration.
    pub usb: &'a usb::Config,
    /// The device.
    pub dev: &'a Device,
    /// Its active configuration.
    pub config: &'a Configuration<I, E, R>,
    /// Current altsetting per interface number.
    pub alts: &'a mut [u8; 32],
    /// Data-stage memory.
    pub scratch: &'a mut D,
}

impl<HC, H, D, const I: usize, const E: usize, const R: usize> Bus<'_, HC, H, D, I, E, R> {
    /// The smallest scratch buffer accepted (a 64-byte range reply holds
    /// five sub-ranges).
    pub const MIN_SCRATCH: usize = 64;
}

/// What [`Controller::open`] set up: the format chosen, its packet sizing
/// and the rate the device reported back.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Opened {
    /// Index into [`AudioFunction::formats`].
    pub index: usize,
    /// The format.
    pub format: AudioFormat,
    /// The request it satisfies.
    pub request: Request,
    /// Bytes per frame.
    pub frame_bytes: u32,
    /// Packet sizing for the data endpoint.
    pub sizer: PacketSizer,
    /// The rate the device reads back, when it said.
    pub device_rate: Option<u32>,
}

/// The bound audio function, its configuration, the values its quirks
/// select, and what was learned at run time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Controller {
    function: AudioFunction,
    cfg: Config,
    params: Params,
    detected: Detected,
}

impl Controller {
    /// Attach: wrap a parsed function with its configuration and resolve
    /// the quirks' values. Touches nothing.
    #[must_use]
    pub const fn new(function: AudioFunction, cfg: Config) -> Self {
        Self {
            function,
            params: Params::resolve(&cfg),
            cfg,
            detected: Detected {
                sample_rate_read_errors: 0,
            },
        }
    }

    /// Attach to the `n`th audio function of `dev`'s configuration
    /// ([`AudioFunction::parse`] over its raw bytes). Touches nothing.
    pub fn attach<const I: usize, const E: usize, const R: usize>(
        config: &Configuration<I, E, R>,
        dev: &Device,
        cfg: Config,
        n: usize,
    ) -> Result<Self> {
        let info = DeviceInfo {
            speed: dev.speed,
            id: crate::format::UsbId::new(dev.descriptor.vendor_id, dev.descriptor.product_id),
            quirks: cfg.quirks,
        };
        AudioFunction::parse(config, info, n).map(|f| Self::new(f, cfg))
    }

    /// The function.
    #[must_use]
    pub const fn function(&self) -> &AudioFunction {
        &self.function
    }
    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The quirks.
    #[must_use]
    pub const fn quirks(&self) -> AudioQuirks {
        self.cfg.quirks
    }
    /// The values the quirks select.
    #[must_use]
    pub const fn params(&self) -> &Params {
        &self.params
    }
    /// What was learned at run time.
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The timeouts.
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }

    async fn ctl_msg<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        setup: SetupPacket,
        out: &[u8],
        what: Wait,
    ) -> Result<u32> {
        let len = usize::from(setup.length);
        if bus.scratch.len() < len.max(Bus::<HC, H, D, I, E>::MIN_SCRATCH) {
            return Err(Invalid::BufferTooSmall {
                need: len.max(Bus::<HC, H, D, I, E>::MIN_SCRATCH),
                have: bus.scratch.len(),
            }
            .into());
        }
        if !setup.is_in() && !out.is_empty() {
            bus.scratch.write_bytes(0, out);
            bus.scratch.sync_for_device(0, out.len());
        }
        let data = (len > 0).then(|| Segment::new(bus.scratch.bus_addr(), len as u32));
        let timeout = if setup.is_in() {
            self.cfg.timeouts.ctrl_get
        } else {
            self.cfg.timeouts.ctrl_set
        };
        let r = enumerate::control_msg(
            bus.host,
            bus.hal,
            bus.usb,
            bus.dev,
            setup,
            data,
            timeout,
            usb::Wait::ClassRequest,
        )
        .await
        .map_err(|e| error::usb(what, e));
        if setup.is_in() && len > 0 {
            bus.scratch.sync_for_cpu(0, len);
        }
        // snd_usb_ctl_msg_quirk.
        if let Some(p) = self.params.ctl_msg_delay {
            bus.hal.sleep(p).await;
        }
        r
    }

    fn scratch_u8<D: DmaBuffer>(scratch: &D) -> u8 {
        DmaBytes(scratch).u8_at(0)
    }

    /// `endpoint_set_interface` / `usb_set_interface`: SET_INTERFACE with
    /// the host's endpoint reconfiguration, retried on a transaction
    /// error with Linux's back-off, then the `IFACE_DELAY` pause.
    pub async fn set_interface<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        interface: u8,
        alt: u8,
    ) -> Result<()> {
        let mut retries = 0u8;
        loop {
            let r = enumerate::set_interface(
                bus.host, bus.hal, bus.usb, bus.dev, bus.config, bus.alts, interface, alt,
            )
            .await;
            match r {
                Ok(()) => break,
                Err(usb::Error::Device(usb::Fault::Transfer {
                    error: TransferError::TransactionError,
                    ..
                })) if retries < self.cfg.retries.set_interface => {
                    retries += 1;
                    let factor = 1u32.checked_shl(u32::from(retries - 1)).unwrap_or(u32::MAX);
                    let back_off = self.cfg.timeouts.set_interface_retry.saturating_mul(factor);
                    bus.hal.sleep(back_off).await;
                }
                Err(e) => {
                    log!(
                        bus.hal,
                        Error,
                        "{interface}:{alt}: usb_set_interface failed ({e})"
                    );
                    return Err(error::usb(Wait::SetInterface, e));
                }
            }
        }
        if let Some(d) = self.params.iface_delay {
            bus.hal.sleep(d).await;
        }
        Ok(())
    }

    /// `snd_usb_clock_find_source`: drive the [`Walk`] from format
    /// `index`'s terminal clock, answering its requests on the bus.
    pub async fn find_clock<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        index: usize,
        validate: bool,
    ) -> Result<u8> {
        let fmt = self.function.formats()[index];
        let ctrl_if = self.function.control_interface;
        let policy = WalkPolicy {
            validate,
            autoclock: self.cfg.autoclock,
            skip_selector: self.cfg.quirks.contains(AudioQuirks::SKIP_CLOCK_SELECTOR),
            single_rate: !fmt.rates.continuous && fmt.rates.count() == 1,
            terminal_clock: fmt.clock,
        };
        let graph = self.function.clocks;
        let mut walk = Walk::new(fmt.clock, policy);
        let mut answer = Answer::Start;
        loop {
            match walk.next(&graph, answer) {
                Action::Done(r) => {
                    if let Err(e) = r {
                        log!(bus.hal, Warn, "clock walk from {}: {e:?}", fmt.clock);
                    }
                    return r.map_err(Error::from);
                }
                Action::GetSelector { selector } => {
                    if let Some(s) = graph.selector(selector)
                        && !control_readable(u32::from(s.controls), CX_CLOCK_SELECTOR)
                    {
                        log!(
                            bus.hal,
                            Warn,
                            "clock selector control is not readable, id {selector}"
                        );
                    }
                    let r = self
                        .ctl_msg(
                            bus,
                            request::v2_get_cur(ctrl_if, selector, CX_CLOCK_SELECTOR, 1),
                            &[],
                            Wait::ClockSelector,
                        )
                        .await;
                    answer = match r {
                        Ok(n) if n >= 1 => Answer::Selector(Some(Self::scratch_u8(bus.scratch))),
                        Err(e) if e.is_gone() => return Err(e),
                        _ => Answer::Selector(None),
                    };
                }
                Action::SetSelector { selector, pin } => {
                    // uac_clock_selector_set_val: write, then read back.
                    let w = self
                        .ctl_msg(
                            bus,
                            request::v2_set_cur(ctrl_if, selector, CX_CLOCK_SELECTOR, 1),
                            &[pin],
                            Wait::ClockSelector,
                        )
                        .await;
                    let ok = match w {
                        Ok(1) => {
                            let r = self
                                .ctl_msg(
                                    bus,
                                    request::v2_get_cur(ctrl_if, selector, CX_CLOCK_SELECTOR, 1),
                                    &[],
                                    Wait::ClockSelector,
                                )
                                .await;
                            match r {
                                Ok(n) if n >= 1 => Self::scratch_u8(bus.scratch) == pin,
                                Err(e) if e.is_gone() => return Err(e),
                                _ => false,
                            }
                        }
                        Err(e) if e.is_gone() => return Err(e),
                        _ => false,
                    };
                    if !ok {
                        log!(
                            bus.hal,
                            Error,
                            "setting selector (id {selector}) to {pin} failed"
                        );
                    }
                    answer = Answer::Set(ok);
                }
                Action::CheckValid { source } => {
                    answer = Answer::Valid(self.clock_valid_raw(bus, source).await?);
                }
            }
        }
    }

    /// GET_CUR(CLOCK_VALID): `Ok(None)` when the request failed.
    async fn clock_valid_raw<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        source: u8,
    ) -> Result<Option<bool>> {
        let r = self
            .ctl_msg(
                bus,
                request::v2_get_cur(self.function.control_interface, source, cs::CLOCK_VALID, 1),
                &[],
                Wait::ClockValid,
            )
            .await;
        match r {
            Ok(n) if n >= 1 => Ok(Some(Self::scratch_u8(bus.scratch) != 0)),
            Err(e) if e.is_gone() => Err(e),
            _ => {
                log!(bus.hal, Warn, "cannot get clock validity for id {source}");
                Ok(None)
            }
        }
    }

    /// `uac_clock_source_is_valid` (with the single-rate fallback).
    async fn clock_source_is_valid<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        fmt: &AudioFormat,
        source: u8,
    ) -> Result<bool> {
        let Some(cs_desc) = self.function.clocks.source(source) else {
            return Ok(false);
        };
        if !control_readable(u32::from(cs_desc.controls), cs::CLOCK_VALID) {
            return Ok(true);
        }
        Ok(match self.clock_valid_raw(bus, source).await? {
            Some(true) => true,
            Some(false) => {
                !fmt.rates.continuous
                    && fmt.rates.count() == 1
                    && fmt.clock == cs_desc.clock_id
                    && !cs_desc.is_external()
            }
            None => false,
        })
    }

    /// `get_sample_rate_v2v3`: GET_CUR(SAM_FREQ) of `clock`, 0 on failure.
    async fn get_rate_v2<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        clock: u8,
    ) -> Result<u32> {
        let r = self
            .ctl_msg(
                bus,
                request::v2_get_cur(self.function.control_interface, clock, cs::SAM_FREQ, 4),
                &[],
                Wait::ClockRate,
            )
            .await;
        match r {
            Ok(n) if n >= 4 => Ok(DmaBytes(&*bus.scratch).u32_at(0)),
            Err(e) if e.is_gone() => Err(e),
            _ => Ok(0),
        }
    }

    /// `snd_usb_set_sample_rate_v2v3`: SET_CUR(SAM_FREQ) on `clock` when
    /// writeable, then read it back. `Ok(0)` when the clock is read-only.
    async fn set_rate_v2<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        clock: u8,
        rate: u32,
    ) -> Result<u32> {
        let Some(cs_desc) = self.function.clocks.source(clock) else {
            return Ok(0);
        };
        if !control_writeable(u32::from(cs_desc.controls), cs::SAM_FREQ) {
            return Ok(0);
        }
        let rate = if self.cfg.quirks.contains(AudioQuirks::SWAP_RATES) {
            swap_base_rate(rate)
        } else {
            rate
        };
        self.ctl_msg(
            bus,
            request::v2_set_cur(self.function.control_interface, clock, cs::SAM_FREQ, 4),
            &rate.to_le_bytes(),
            Wait::ClockRate,
        )
        .await?;
        self.get_rate_v2(bus, clock).await
    }

    /// `set_sample_rate_v1`: SET_CUR(SAMPLING_FREQ) on the data endpoint
    /// when it has the control, then read it back unless the device is
    /// known not to answer. Returns the rate read back.
    async fn set_rate_v1<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        fmt: &AudioFormat,
        rate: u32,
    ) -> Result<Option<u32>> {
        if fmt.attributes & ep_attr::SAMPLE_RATE == 0 {
            return Ok(None);
        }
        if let Err(e) = self
            .ctl_msg(
                bus,
                request::v1_set_rate(fmt.endpoint),
                &rate_bytes_v1(rate),
                Wait::EndpointRate,
            )
            .await
        {
            log!(
                bus.hal,
                Error,
                "{}:{}: cannot set freq {rate} to ep {:#x}",
                fmt.interface,
                fmt.altsetting,
                fmt.endpoint
            );
            return Err(e);
        }
        if self.cfg.quirks.contains(AudioQuirks::GET_SAMPLE_RATE)
            || self.detected.sample_rate_read_errors >= self.cfg.retries.rate_read_errors
        {
            return Ok(None);
        }
        match self
            .ctl_msg(
                bus,
                request::v1_get_rate(fmt.endpoint),
                &[],
                Wait::EndpointRate,
            )
            .await
        {
            Ok(n) if n >= 3 => {}
            Err(e) if e.is_gone() => return Err(e),
            _ => {
                // "some devices don't support reading".
                self.detected.sample_rate_read_errors =
                    self.detected.sample_rate_read_errors.saturating_add(1);
                return Ok(None);
            }
        }
        let crate_ = request::rate_from_v1(&DmaBytes(&*bus.scratch));
        if crate_ == 0 {
            log!(
                bus.hal,
                Info,
                "failed to read current rate; disabling the check"
            );
            self.detected.sample_rate_read_errors = self.cfg.retries.rate_read_errors;
            return Ok(None);
        }
        if crate_ != rate {
            log!(
                bus.hal,
                Warn,
                "current rate {crate_} is different from the runtime rate {rate}"
            );
        }
        Ok(Some(crate_))
    }

    /// `set_sample_rate_v2v3`: find a valid clock (or any clock), skip the
    /// write when it already runs at `rate` (unless `ALWAYS_SET_RATE`),
    /// set and read back, then require the clock to be valid. Returns the
    /// rate the clock reports.
    async fn set_rate_v2v3<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        index: usize,
        rate: u32,
    ) -> Result<Option<u32>> {
        let fmt = self.function.formats()[index];
        let clock = match self.find_clock(bus, index, true).await {
            Ok(c) => c,
            Err(e) if e.is_gone() => return Err(e),
            Err(_) => {
                let c = self.find_clock(bus, index, false).await;
                if self.cfg.quirks.contains(AudioQuirks::IGNORE_CLOCK_SOURCE) {
                    return Ok(None);
                }
                c?
            }
        };
        let mut prev = 0;
        let mut cur;
        if self.cfg.quirks.contains(AudioQuirks::ALWAYS_SET_RATE) || {
            prev = self.get_rate_v2(bus, clock).await?;
            prev != rate
        } {
            cur = match self.set_rate_v2(bus, clock, rate).await {
                Ok(c) => c,
                Err(e) => {
                    log!(
                        bus.hal,
                        Error,
                        "{}:{}: cannot set freq {rate} (v2/v3): {e}",
                        fmt.interface,
                        fmt.altsetting
                    );
                    return Err(e);
                }
            };
            if cur == 0 {
                cur = prev;
            }
            if cur != rate {
                log!(
                    bus.hal,
                    Debug,
                    "{}:{}: freq mismatch: req {rate}, clock runs @{cur}",
                    fmt.interface,
                    fmt.altsetting
                );
            }
            // TEAC devices need the interface set when the base rate family
            // changes.
            if self.function.info.id.vendor == VENDOR_TEAC
                && rate.is_multiple_of(48000) != prev.is_multiple_of(48000)
            {
                self.set_interface(bus, fmt.interface, fmt.altsetting)
                    .await?;
            }
        } else {
            cur = prev;
        }
        if !self.clock_source_is_valid(bus, &fmt, clock).await? {
            return Err(Protocol::Clock(crate::clock::ClockError::NotValid(clock)).into());
        }
        Ok((cur != 0).then_some(cur))
    }

    /// `snd_usb_init_sample_rate` for format `index`: UAC1 through the
    /// endpoint, UAC2 through the clock. Returns the rate the device
    /// reports back, when it does.
    pub async fn set_sample_rate<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        index: usize,
        rate: u32,
    ) -> Result<Option<u32>> {
        let fmt = self.function.formats()[index];
        log!(
            bus.hal,
            Debug,
            "{}:{} Set sample rate {rate}, clock {}",
            fmt.interface,
            fmt.altsetting,
            fmt.clock
        );
        match fmt.uac {
            Uac::V1 => self.set_rate_v1(bus, &fmt, rate).await,
            Uac::V2 => self.set_rate_v2v3(bus, index, rate).await,
        }
    }

    /// `snd_usb_init_pitch`: enable the pitch control when the endpoint
    /// has one.
    pub async fn init_pitch<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        index: usize,
    ) -> Result<()> {
        let fmt = self.function.formats()[index];
        if fmt.attributes & ep_attr::PITCH_CONTROL == 0 {
            return Ok(());
        }
        let setup = match fmt.uac {
            Uac::V1 => request::v1_set_pitch(fmt.endpoint),
            Uac::V2 => request::v2_set_pitch(),
        };
        self.ctl_msg(bus, setup, &[1], Wait::Pitch)
            .await
            .map(|_| ())
    }

    /// `parse_audio_format_rates_v2v3` for format `index`: walk to the
    /// clock source (without validation), GET_RANGE(SAM_FREQ) for the
    /// sub-range count and then the block, and decode it. A Line6 Helix or
    /// Rodecaster that refuses the range gets its fixed 48 kHz.
    pub async fn read_rates<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        index: usize,
    ) -> Result<RateSet> {
        let clock = self.find_clock(bus, index, false).await?;
        let ctrl_if = self.function.control_interface;
        let r = self
            .ctl_msg(
                bus,
                request::v2_get_range(ctrl_if, clock, cs::SAM_FREQ, 2),
                &[],
                Wait::ClockRange,
            )
            .await;
        if let Err(e) = r {
            if !e.is_gone()
                && let Some(rate) = fixed_rate_without_range(self.function.info.id)
            {
                let mut s = RateSet::EMPTY;
                s.push(RateRange::single(rate));
                return Ok(s);
            }
            log!(
                bus.hal,
                Error,
                "unable to retrieve number of sample rates (clock {clock})"
            );
            return Err(e);
        }
        let n = range_count(&DmaBytes(&*bus.scratch));
        let fit = ((bus.scratch.len() - 2) / 12).min(usize::from(u16::MAX)) as u16;
        let want = range_block_len(n.min(fit));
        let got = self
            .ctl_msg(
                bus,
                request::v2_get_range(ctrl_if, clock, cs::SAM_FREQ, want as u16),
                &[],
                Wait::ClockRange,
            )
            .await?;
        Ok(rates_v2(&DmaBytes(&*bus.scratch), got as usize))
    }

    /// Configure (Linux's probe tail, `__snd_usb_parse_audio_interface`):
    /// read every UAC2 format's rates (a format whose rates cannot be read
    /// is dropped, as Linux drops it), then per format SET_INTERFACE 0,
    /// pitch, the highest rate and the altsetting (UAC1 and
    /// `SET_IFACE_FIRST` set the altsetting first), unless
    /// `SKIP_IFACE_SETUP`; errors there are ignored as in Linux, except a
    /// vanished device. Each streaming interface ends on altsetting 0.
    pub async fn bind<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
    ) -> Result<()> {
        log_skipped(bus.hal, &self.function);
        let mut i = 0;
        while i < self.function.formats().len() {
            let fmt = self.function.formats()[i];
            if fmt.rates_pending {
                match self.read_rates(bus, i).await {
                    Ok(r) if !r.is_empty() => {
                        let f = &mut self.function.formats_mut()[i];
                        f.rates = r;
                        f.rates_pending = false;
                    }
                    Err(e) if e.is_gone() => return Err(e),
                    _ => {
                        log!(
                            bus.hal,
                            Warn,
                            "{}:{}: no usable sample rates, dropping",
                            fmt.interface,
                            fmt.altsetting
                        );
                        self.function.remove_format(i);
                        continue;
                    }
                }
            }
            if !self.cfg.quirks.contains(AudioQuirks::SKIP_IFACE_SETUP) {
                let rate = self.function.formats()[i].rate_max().unwrap_or(0);
                // linux: __snd_usb_parse_audio_interface() ignores the setup result.
                let r = self.prepare(bus, i, rate, true).await;
                ignore_unless_gone(bus.hal, Wait::FormatSetup, r)?;
            }
            i += 1;
        }
        if self.function.formats().is_empty() {
            return Err(Protocol::NoFormats.into());
        }
        let n = self.function.streaming_interfaces().len();
        for k in 0..n {
            let ifnum = self.function.streaming_interfaces()[k];
            if self.function.formats().iter().any(|f| f.interface == ifnum) {
                // linux: usb_set_interface(dev, iface, 0) at the end of probe, unchecked.
                let r = self.set_interface(bus, ifnum, 0).await;
                ignore_unless_gone(bus.hal, Wait::SetInterface, r)?;
            }
        }
        Ok(())
    }

    /// `snd_usb_endpoint_prepare`'s interface and rate setup for format
    /// `index` at `rate`: altsetting 0 first (always at probe, else only
    /// when another altsetting is active), the altsetting before the rate
    /// for UAC1 / `SET_IFACE_FIRST`, pitch, rate, the altsetting after the
    /// rate for UAC2.
    async fn prepare<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        index: usize,
        rate: u32,
        probe: bool,
    ) -> Result<Option<u32>> {
        let fmt = self.function.formats()[index];
        let iface = fmt.interface;
        if probe || bus.alts[usize::from(iface) % 32] != 0 {
            let r = self.set_interface(bus, iface, 0).await;
            if probe {
                // linux: the probe-time snd_usb_init_sample_rate() path ignores it.
                ignore_unless_gone(bus.hal, Wait::SetInterface, r)?;
            } else {
                r?;
            }
        }
        let iface_first =
            fmt.uac == Uac::V1 || self.cfg.quirks.contains(AudioQuirks::SET_IFACE_FIRST);
        if iface_first {
            self.set_interface(bus, iface, fmt.altsetting).await?;
        }
        self.init_pitch(bus, index).await?;
        let got = self.set_sample_rate(bus, index, rate).await?;
        if !iface_first {
            self.set_interface(bus, iface, fmt.altsetting).await?;
        }
        Ok(got)
    }

    /// Choose the format for `req` (`find_format`), select its altsetting
    /// and set the rate (`snd_usb_hw_params` + `snd_usb_endpoint_prepare`),
    /// and size its packets (`snd_usb_endpoint_set_params`).
    pub async fn open<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        req: Request,
    ) -> Result<Opened> {
        let index = find_format(self.function.formats(), &req).ok_or(Unsupported::Format(req))?;
        let fmt = self.function.formats()[index];
        let sb = req.format.sample_bytes().ok_or(Unsupported::Format(req))?;
        if self.cfg.quirks.contains(AudioQuirks::TX_LENGTH) {
            return Err(Unsupported::Quirk(AudioQuirks::TX_LENGTH).into());
        }
        let frame_bytes = sb * u32::from(req.channels);
        let implicit = fmt.sync.is_some_and(|s| s.implicit);
        let sizer = PacketSizer::new(SizerParams {
            speed: bus.dev.speed,
            rate: req.rate,
            datainterval: fmt.datainterval,
            maxpacksize: fmt.maxpacksize,
            frame_bytes,
            fill_max: fmt.attributes & ep_attr::FILL_MAX != 0,
            synced: fmt.sync.is_some() && !implicit,
        })
        .map_err(Invalid::Sizing)?;
        let device_rate = self.prepare(bus, index, req.rate, false).await?;
        log!(
            bus.hal,
            Info,
            "{}:{} ep {:#04x}: {} Hz, {} ch, {} bytes/frame, packets {:?} frames",
            fmt.interface,
            fmt.altsetting,
            fmt.endpoint,
            req.rate,
            req.channels,
            frame_bytes,
            sizer.packsize
        );
        Ok(Opened {
            index,
            format: fmt,
            request: req,
            frame_bytes,
            sizer,
            device_rate,
        })
    }

    /// Stop a stream (`snd_usb_endpoint_stop` + `snd_usb_endpoint_close`):
    /// cancel its data and sync endpoints' packets, then return the
    /// interface to altsetting 0 unless `IFACE_SKIP_CLOSE`.
    pub async fn close<
        HC: HostController,
        H: Sleep + Barrier + hw::Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        opened: &Opened,
    ) -> Result<()> {
        let t = self.cfg.timeouts.cancel;
        let mut eps = [
            Some(opened.format.endpoint),
            opened.format.sync.map(|s| s.endpoint),
        ];
        for ep in eps.iter_mut().filter_map(Option::take) {
            bus.host
                .cancel(bus.hal, bus.dev.handle, ep, t)
                .await
                .map_err(|e| error::transfer(Wait::Cancel, e))?;
        }
        if !self.cfg.quirks.contains(AudioQuirks::IFACE_SKIP_CLOSE) {
            self.set_interface(bus, opened.format.interface, 0).await?;
        }
        Ok(())
    }
}

/// A result Linux discards unless the device is gone: a gone device is
/// still an error; any other failure is reported as `Event::Ignored`.
fn ignore_unless_gone<H: hw::Diag + ?Sized, T>(hal: &H, what: Wait, r: Result<T>) -> Result<()> {
    match r {
        Err(e) if e.is_gone() => Err(e),
        r => {
            hw::ignore(hal, what, r);
            Ok(())
        }
    }
}
