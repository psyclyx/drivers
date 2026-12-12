//! The control path: configuration ([`Config`], [`Timeouts`]), the values
//! the quirks select ([`Params`]) and what the device taught the driver
//! ([`Detected`]), and the [`Controller`], whose `async fn`s send the
//! class requests Linux sends: control queries (`uvc_query_ctrl` with
//! its short-reply and error-code handling, `uvc_ctrl_get_flags`,
//! `uvc_ctrl_populate_cache`, `uvc_ctrl_fill_xu_info`), and stream
//! negotiation and start-up on a [`Streaming`] value (`uvc_video_init`,
//! `uvc_probe_video`, `uvc_v4l2_try_format`, `uvc_ioctl_s_parm`,
//! `uvc_video_start_streaming`, `uvc_video_stop_streaming`).
//!
//! Every request goes through the USB core's `control_msg` (so the core's
//! `DELAY_CTRL_MSG` applies) bounded by Linux's `UVC_CTRL_*_TIMEOUT`.
//! Nothing here polls a register, so there is no [`hw::Bound`]: every
//! bound is a transfer timeout the host enforces.

use core::time::Duration;

use hw::{DmaBuffer, Hal, Segment, lifecycle, log};
use usb::config::Configuration;
use usb::enumerate::{self, Device};
use usb::host::HostController;
use usb::wire::ch9::SetupPacket;

use crate::controls::{Control, ControlFlags, ControlValue, Controls, Range, fixed_flags};
use crate::error::{self, ErrorExt as _, Fault, Invalid, Protocol, Result, Unsupported, Wait};
use crate::function::{ParseInfo, VideoFunction};
use crate::negotiate::{
    self, FormatRequest, Transport, fixup_video_ctrl, interval_for, packets_per_urb, probe_for,
    select_altsetting,
};
use crate::quirks::{self, DeviceInfo, ELGATO_CAM_LINK_4K, UsbIds, UvcQuirks};
use crate::streaming::{State, Streaming};
use crate::wire::probe::{SIZE_15, StreamingControl, ctrl_size};
use crate::wire::request::{self, Query, RequestError, vc as vc_cs, vs as vs_cs};
use crate::wire::status::{Attribute, Status};
use crate::wire::{CLASS_VENDOR_SPEC, CLASS_VIDEO, FourCc, SC_VIDEOCONTROL};

/// Every transfer bound, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// A unit or terminal control request (`UVC_CTRL_CONTROL_TIMEOUT`, 5 s).
    pub control: Duration,
    /// A probe or commit request (`uvc_timeout_param`, default
    /// `UVC_CTRL_STREAMING_TIMEOUT`, 5 s).
    pub streaming: Duration,
    /// Cancelling a stream's transfers (`usb_kill_urb` waits without a
    /// bound; 1 s here).
    pub cancel: Duration,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        control: hw::time::s(5),
        streaming: hw::time::s(5),
        cancel: hw::time::s(1),
    };
}

/// The driver's configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Transfer bounds.
    pub timeouts: Timeouts,
    /// The `uvc_ids[]` row's `driver_info` (quirks, metadata, forced version).
    pub info: DeviceInfo,
    /// Linux's `nodrop` module parameter (default 1): deliver frames with
    /// errors marked as such instead of requeueing their buffers.
    pub nodrop: bool,
}

impl Config {
    /// Linux's defaults for a generic UVC device.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
        info: DeviceInfo::NONE,
        nodrop: true,
    };

    /// Linux's defaults for the device and VideoControl interface `ids`
    /// (its `uvc_ids[]` row): `None` when no row matches and Linux would
    /// not bind.
    #[must_use]
    pub fn for_usb(ids: &UsbIds) -> Option<Self> {
        quirks::device_info(ids).map(|info| Self {
            info,
            ..Self::LINUX
        })
    }

    /// [`Config::for_usb`] for the `n`th VideoControl interface of an
    /// enumerated device's configuration.
    #[must_use]
    pub fn for_function<const I: usize, const E: usize, const R: usize>(
        dev: &Device,
        config: &Configuration<I, E, R>,
        n: usize,
    ) -> Option<Self> {
        let vc = config
            .interfaces()
            .iter()
            .filter(|i| {
                i.desc.alternate_setting == 0
                    && (i.desc.class == CLASS_VIDEO || i.desc.class == CLASS_VENDOR_SPEC)
                    && i.desc.sub_class == SC_VIDEOCONTROL
            })
            .nth(n)?;
        Self::for_usb(&UsbIds {
            vendor: dev.descriptor.vendor_id,
            product: dev.descriptor.product_id,
            bcd_device: dev.descriptor.device_version,
            class: vc.desc.class,
            sub_class: vc.desc.sub_class,
            protocol: vc.desc.protocol,
        })
    }

    /// The quirks.
    #[must_use]
    pub const fn quirks(&self) -> UvcQuirks {
        self.info.quirks
    }
}

/// Values resolved once at attach from the device's ids.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Params {
    /// `idVendor`.
    pub vendor: u16,
    /// `idProduct`.
    pub product: u16,
    /// The Elgato Cam Link 4K `bmHint` fix-up applies.
    pub elgato: bool,
}

/// What the driver learned about the device at run time (Linux's
/// `uvc_warn_once` flags, kept apart from the configuration).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Detected {
    /// A control reply was shorter than asked and zero-filled.
    pub short_control_reply: bool,
    /// GET_MIN/GET_MAX on the probe control answered `wCompQuality` only.
    pub probe_minmax_workaround: bool,
    /// GET_DEF on the probe control is not supported.
    pub probe_def_unsupported: bool,
    /// GET_RES failed on an extension unit control (zero used).
    pub xu_get_res_failed: bool,
    /// The Elgato Cam Link 4K firmware crashed (GET_CUR(PROBE) gave
    /// `-EPROTO`): Linux resets the device; the caller should
    /// (`usb::enumerate::port_init` with `existing`).
    pub elgato_crashed: bool,
}

/// Everything a control-path call touches on the bus, borrowed from the
/// caller: the host, the device, the core's configuration and parsed
/// configuration (SET_INTERFACE reconfigures the host's endpoints from
/// it), the device's current altsettings (shared with other class
/// drivers), and a scratch DMA buffer for data stages (at least
/// [`Bus::MIN_SCRATCH`] bytes).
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
    /// The smallest scratch buffer accepted (a 48-byte UVC 1.5 probe
    /// control and a [`ControlValue`] fit).
    pub const MIN_SCRATCH: usize = 64;
}

/// What [`Controller::try_format`] / [`Controller::set_format`] agreed
/// with the device (`struct v4l2_pix_format` plus the probe).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Negotiated {
    /// Index of the format in [`Streaming::formats`].
    pub format: usize,
    /// Index of the frame in [`Streaming::frames_of`].
    pub frame: usize,
    /// The pixel format.
    pub fourcc: FourCc,
    /// Width.
    pub width: u16,
    /// Height.
    pub height: u16,
    /// `bytesperline`.
    pub bytes_per_line: u32,
    /// `sizeimage`: `dwMaxVideoFrameSize`.
    pub size_image: u32,
    /// The probe as the device returned it (after the fix-ups).
    pub ctrl: StreamingControl,
}

/// What [`Controller::start`] set up: where the data comes from and how
/// to size the transfers and frame buffers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Started {
    /// The streaming endpoint (`bEndpointAddress`).
    pub endpoint: u8,
    /// Isochronous altsetting or bulk, with Linux's transfer sizes.
    pub transport: Transport,
    /// `dwMaxVideoFrameSize`: what a frame buffer must hold.
    pub max_frame_size: u32,
    /// The format is compressed (frames shorter than the maximum are not
    /// errors).
    pub compressed: bool,
    /// The pixel format.
    pub fourcc: FourCc,
}

/// A status packet about one of the chain's controls (what
/// `uvc_event_find_ctrl` finds).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlEvent {
    /// Index into [`Controller::controls`].
    pub control: usize,
    /// What changed.
    pub attribute: Attribute,
    /// The new value (`VALUE_CHANGE`), as much as the packet carried.
    pub value: ControlValue,
}

/// The bound video function: its VideoControl side, the chain's
/// controls, the configuration, the quirk-selected values and what was
/// learned at run time. Streaming interfaces are separate
/// [`Streaming`] values the caller owns.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Controller {
    function: VideoFunction,
    controls: Controls,
    cfg: Config,
    params: Params,
    detected: Detected,
}

impl Controller {
    /// Attach: wrap a parsed function and resolve what the quirks select.
    /// Touches nothing.
    #[must_use]
    pub fn new(function: VideoFunction, cfg: Config, vendor: u16, product: u16) -> Self {
        Self {
            controls: Controls::for_chain(&function, vendor, product),
            function,
            cfg,
            params: Params {
                vendor,
                product,
                elgato: (vendor, product) == ELGATO_CAM_LINK_4K,
            },
            detected: Detected::default(),
        }
    }

    /// Attach to the `n`th video function of `dev`'s configuration
    /// (`uvc_probe` up to the device I/O: `uvc_parse_control`,
    /// `uvc_scan_device`, the control instantiation). Touches nothing.
    pub fn attach<const I: usize, const E: usize, const R: usize>(
        config: &Configuration<I, E, R>,
        dev: &Device,
        cfg: Config,
        n: usize,
    ) -> Result<Self> {
        let info = ParseInfo {
            vendor: dev.descriptor.vendor_id,
            speed: dev.speed,
            quirks: cfg.quirks(),
            uvc_version: cfg.info.uvc_version,
        };
        let f = VideoFunction::parse(config, info, n)?;
        Ok(Self::new(
            f,
            cfg,
            dev.descriptor.vendor_id,
            dev.descriptor.product_id,
        ))
    }

    /// Parse the function's `k`th streaming interface
    /// (`uvc_parse_streaming`): Linux drops one that fails, and so may the
    /// caller.
    pub fn streaming<const F: usize, const I: usize, const E: usize, const R: usize>(
        &self,
        config: &Configuration<I, E, R>,
        k: usize,
    ) -> Result<Streaming<F>> {
        let ifnum = *self
            .function
            .streaming_interfaces()
            .get(k)
            .ok_or(Protocol::NoStreaming(0xff))?;
        Streaming::parse(config, &self.function, ifnum, self.cfg.quirks())
    }

    /// The function.
    #[must_use]
    pub const fn function(&self) -> &VideoFunction {
        &self.function
    }
    /// The chain's controls.
    #[must_use]
    pub const fn controls(&self) -> &Controls {
        &self.controls
    }
    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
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

    /// One class request on the bus: `out` is the OUT data stage, `inp`
    /// receives the IN data stage (copied out of the scratch buffer after
    /// `sync_for_cpu`). Returns the bytes the data stage moved.
    #[allow(clippy::too_many_arguments)]
    async fn ctl_msg<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        setup: SetupPacket,
        out: &[u8],
        inp: &mut [u8],
        timeout: Duration,
        what: Wait,
    ) -> Result<u32> {
        let len = usize::from(setup.length);
        let need = len.max(Bus::<HC, H, D, I, E>::MIN_SCRATCH);
        if bus.scratch.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: bus.scratch.len(),
            }
            .into());
        }
        if !setup.is_in() && !out.is_empty() {
            bus.scratch.write_bytes(0, out);
            bus.scratch.sync_for_device(0, out.len());
        }
        let data = (len > 0).then(|| Segment::new(bus.scratch.bus_addr(), len as u32));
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
            if let Ok(n) = r {
                let n = (n as usize).min(len).min(inp.len());
                bus.scratch.read_bytes(0, &mut inp[..n]);
            }
        }
        r
    }

    /// `uvc_query_ctrl`: request `query` on control `cs` of entity `unit`
    /// (`len` bytes, from `out` or into `inp`). A short reply is
    /// zero-filled (except `GET_INFO`); a stall reads
    /// `VC_REQUEST_ERROR_CODE_CONTROL` and reports it.
    #[allow(clippy::too_many_arguments)]
    pub async fn query<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        query: Query,
        unit: u8,
        cs: u8,
        out: &[u8],
        inp: &mut [u8],
        len: u16,
    ) -> Result<()> {
        let intf = self.function.control_interface;
        let what = Wait::Control { unit, selector: cs };
        let setup = request::setup(query, unit, intf, cs, len);
        let t = self.cfg.timeouts.control;
        match Self::ctl_msg(bus, setup, out, inp, t, what).await {
            Ok(n) if n == u32::from(len) => Ok(()),
            Ok(n) if n > 0 && query != Query::GetInfo => {
                // "UVC non compliance": zero what the device did not write.
                let from = (n as usize).min(inp.len());
                let to = usize::from(len).min(inp.len());
                inp[from..to].fill(0);
                if !self.detected.short_control_reply {
                    log!(
                        bus.hal,
                        Warn,
                        "UVC non compliance: {} control {cs} on unit {unit} returned {n} bytes when we expected {len}",
                        query.name()
                    );
                }
                self.detected.short_control_reply = true;
                Ok(())
            }
            Ok(n) => Err(Fault::Short {
                got: n,
                want: len,
                during: what,
            }
            .into()),
            Err(e) if !e.is_stall() => {
                log!(
                    bus.hal,
                    Error,
                    "Failed to query ({}) UVC control {cs} on unit {unit}: {e}",
                    query.name()
                );
                Err(e)
            }
            Err(stall) => {
                let mut code = [0u8; 1];
                let s = request::setup(Query::GetCur, 0, intf, vc_cs::REQUEST_ERROR_CODE, 1);
                match Self::ctl_msg(bus, s, &[], &mut code, t, Wait::ErrorCode).await {
                    Ok(1) => Err(Fault::Request {
                        error: RequestError::from_code(code[0]),
                        during: what,
                    }
                    .into()),
                    Ok(_) => Err(stall),
                    Err(e) => Err(e),
                }
            }
        }
    }

    /// `uvc_ctrl_init_device`'s `GET_INFO` round (`uvc_ctrl_init_ctrl`):
    /// each standard control's flags from the device, or from the
    /// per-device fix-up table. Linux ignores failures here and keeps the
    /// table's flags (each is reported as `Event::Ignored`), unless the
    /// device is gone.
    pub async fn init_controls<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
    ) -> Result<()> {
        for i in 0..self.controls.all().len() {
            let c = self.controls.all()[i];
            if !c.initialized {
                continue;
            }
            let r = self.read_flags(bus, &c).await;
            match r {
                Ok(f) => self.controls.all_mut()[i].flags = f,
                Err(e) if e.is_gone() => return Err(e),
                // linux: uvc_ctrl_init_ctrl() ignores uvc_ctrl_get_flags() errors.
                Err(e) => hw::ignore(
                    bus.hal,
                    Wait::Control {
                        unit: c.entity,
                        selector: c.selector,
                    },
                    Err::<(), _>(e),
                ),
            }
        }
        Ok(())
    }

    /// `uvc_ctrl_get_flags`: the fix-up table's flags, else `GET_INFO`.
    async fn read_flags<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        c: &Control,
    ) -> Result<ControlFlags> {
        if let Some(f) = fixed_flags(
            self.params.vendor,
            self.params.product,
            c.entity,
            c.selector,
        ) {
            return Ok(f);
        }
        let mut info = [0u8; 1];
        self.query(bus, Query::GetInfo, c.entity, c.selector, &[], &mut info, 1)
            .await?;
        Ok(c.flags.with_info(info[0]))
    }

    /// `uvc_ctrl_fill_xu_info` for an extension unit control: `GET_LEN`
    /// for the size, then the flags (`GET_MIN/MAX/RES/DEF` assumed, the
    /// rest from `GET_INFO`).
    async fn init_xu<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        i: usize,
    ) -> Result<Control> {
        let mut c = self.controls.all()[i];
        let mut len = [0u8; 2];
        self.query(bus, Query::GetLen, c.entity, c.selector, &[], &mut len, 2)
            .await?;
        c.size = u16::from_le_bytes(len);
        c.flags = ControlFlags(
            ControlFlags::GET_MIN.0
                | ControlFlags::GET_MAX.0
                | ControlFlags::GET_RES.0
                | ControlFlags::GET_DEF.0,
        );
        c.flags = self.read_flags(bus, &c).await?;
        c.initialized = true;
        self.controls.all_mut()[i] = c;
        Ok(c)
    }

    /// The control `selector` of entity `unit`, its info loaded (an
    /// extension unit control's on first use, as `uvc_xu_ctrl_query`).
    async fn control<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        unit: u8,
        selector: u8,
    ) -> Result<Control> {
        let i = self
            .controls
            .find(unit, selector)
            .ok_or(Invalid::NoControl { unit, selector })?;
        let c = self.controls.all()[i];
        if c.initialized {
            Ok(c)
        } else {
            self.init_xu(bus, i).await
        }
    }

    /// Read a control: `GET_CUR`, `GET_MIN`, `GET_MAX`, `GET_RES`,
    /// `GET_DEF` (each only when the control's flags allow it: Linux
    /// `-EACCES`), `GET_LEN` or `GET_INFO`.
    pub async fn get<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        unit: u8,
        selector: u8,
        query: Query,
    ) -> Result<ControlValue> {
        let c = self.control(bus, unit, selector).await?;
        let need = match query {
            Query::GetCur => Some(ControlFlags::GET_CUR),
            Query::GetMin => Some(ControlFlags::GET_MIN),
            Query::GetMax => Some(ControlFlags::GET_MAX),
            Query::GetRes => Some(ControlFlags::GET_RES),
            Query::GetDef => Some(ControlFlags::GET_DEF),
            Query::GetLen | Query::GetInfo => None,
            Query::SetCur => return Err(Invalid::Request { query, selector }.into()),
        };
        if need.is_some_and(|f| !c.flags.contains(f)) {
            return Err(Invalid::Request { query, selector }.into());
        }
        let size = match query {
            Query::GetInfo => 1,
            Query::GetLen => 2,
            _ => c.size,
        };
        if usize::from(size) > ControlValue::CAPACITY {
            return Err(Unsupported::LargeControl(size).into());
        }
        let mut buf = [0u8; ControlValue::CAPACITY];
        let n = usize::from(size);
        self.query(bus, query, unit, selector, &[], &mut buf[..n], size)
            .await?;
        Ok(ControlValue::from_bytes(&buf[..n]).unwrap_or_default())
    }

    /// `SET_CUR` a control (it must support it, and `value` must be its
    /// size).
    pub async fn set<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        unit: u8,
        selector: u8,
        value: &ControlValue,
    ) -> Result<()> {
        let c = self.control(bus, unit, selector).await?;
        if !c.flags.contains(ControlFlags::SET_CUR) {
            return Err(Invalid::Request {
                query: Query::SetCur,
                selector,
            }
            .into());
        }
        if value.bytes().len() != usize::from(c.size) {
            return Err(Invalid::ValueSize {
                need: c.size,
                have: value.bytes().len(),
            }
            .into());
        }
        self.query(
            bus,
            Query::SetCur,
            unit,
            selector,
            value.bytes(),
            &mut [],
            c.size,
        )
        .await
    }

    /// `uvc_ctrl_populate_cache`: `GET_DEF`, `GET_MIN`, `GET_MAX`,
    /// `GET_RES` as the control's flags allow. A failed `GET_RES` on an
    /// extension unit control reads as zero ("GET_RES is mandatory for XU
    /// controls, but some cameras still choke on it").
    pub async fn range<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        unit: u8,
        selector: u8,
    ) -> Result<Range> {
        let c = self.control(bus, unit, selector).await?;
        let mut r = Range::default();
        if c.flags.contains(ControlFlags::GET_DEF) {
            r.def = Some(self.get(bus, unit, selector, Query::GetDef).await?);
        }
        if c.flags.contains(ControlFlags::GET_MIN) {
            r.min = Some(self.get(bus, unit, selector, Query::GetMin).await?);
        }
        if c.flags.contains(ControlFlags::GET_MAX) {
            r.max = Some(self.get(bus, unit, selector, Query::GetMax).await?);
        }
        if c.flags.contains(ControlFlags::GET_RES) {
            r.res = match self.get(bus, unit, selector, Query::GetRes).await {
                Ok(v) => Some(v),
                Err(e) if e.is_gone() => return Err(e),
                Err(e) if c.kind != crate::function::EntityKind::Extension => return Err(e),
                Err(_) => {
                    self.detected.xu_get_res_failed = true;
                    Some(ControlValue::from_le(0, usize::from(c.size)))
                }
            };
        }
        Ok(r)
    }

    /// The control a status packet is about (`uvc_event_find_ctrl` over
    /// the chain), with what changed. `None` for other packets.
    #[must_use]
    pub fn control_event(&self, status: &Status) -> Option<ControlEvent> {
        let Status::Control {
            originator,
            selector,
            attribute,
            value,
            value_len,
        } = *status
        else {
            return None;
        };
        let control = self.controls.find(originator, selector)?;
        let size = usize::from(self.controls.all()[control].size).min(usize::from(value_len));
        Some(ControlEvent {
            control,
            attribute,
            value: ControlValue::from_bytes(&value[..size]).unwrap_or_default(),
        })
    }

    /// `uvc_get_video_ctrl`: GET `query` on the probe (or commit) control,
    /// decoded at the stream's size and fixed up.
    async fn get_video_ctrl<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
        const F: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        s: &Streaming<F>,
        probe: bool,
        query: Query,
    ) -> Result<StreamingControl> {
        let what = if probe { Wait::Probe } else { Wait::Commit };
        let size = ctrl_size(s.uvc_version);
        if self.cfg.quirks().contains(UvcQuirks::PROBE_DEF) && query == Query::GetDef {
            return Err(Fault::Short {
                got: 0,
                want: size as u16,
                during: what,
            }
            .into());
        }
        let cs = if probe { vs_cs::PROBE } else { vs_cs::COMMIT };
        let setup = request::setup(query, 0, s.interface, cs, size as u16);
        let mut data = [0u8; SIZE_15];
        let t = self.cfg.timeouts.streaming;
        let r = Self::ctl_msg(bus, setup, &[], &mut data[..size], t, what).await;
        match r {
            Ok(2) if matches!(query, Query::GetMin | Query::GetMax) => {
                // Bison-based cameras answer with wCompQuality only.
                if !self.detected.probe_minmax_workaround {
                    log!(
                        bus.hal,
                        Warn,
                        "UVC non compliance - GET_MIN/MAX(PROBE) incorrectly supported. Enabling workaround."
                    );
                }
                self.detected.probe_minmax_workaround = true;
                return Ok(StreamingControl {
                    comp_quality: u16::from_le_bytes([data[0], data[1]]),
                    ..StreamingControl::default()
                });
            }
            Ok(n) if n as usize == size => {}
            r if query == Query::GetDef && probe => {
                // "GET_DEF(PROBE) not supported": the caller keeps GET_CUR's.
                if !self.detected.probe_def_unsupported {
                    log!(
                        bus.hal,
                        Warn,
                        "UVC non compliance - GET_DEF(PROBE) not supported. Enabling workaround."
                    );
                }
                self.detected.probe_def_unsupported = true;
                return Err(match r {
                    Err(e) => e,
                    Ok(n) => Fault::Short {
                        got: n,
                        want: size as u16,
                        during: what,
                    }
                    .into(),
                });
            }
            Ok(n) => {
                log!(
                    bus.hal,
                    Error,
                    "Failed to query ({}) UVC {} control: {n} bytes (exp. {size})",
                    query.name(),
                    if probe { "probe" } else { "commit" }
                );
                return Err(Fault::Short {
                    got: n,
                    want: size as u16,
                    during: what,
                }
                .into());
            }
            Err(e) => return Err(e),
        }
        let mut ctrl = StreamingControl::decode(&data[..size], size, s.clock_frequency);
        fixup_video_ctrl(s, &mut ctrl, self.cfg.quirks(), self.params.elgato);
        Ok(ctrl)
    }

    /// `uvc_set_video_ctrl`: SET_CUR on the probe (or commit) control,
    /// without the UVC 1.5 fields (Linux's struct has none).
    async fn set_video_ctrl<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
        const F: usize,
    >(
        &self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        s: &Streaming<F>,
        ctrl: &StreamingControl,
        probe: bool,
    ) -> Result<()> {
        let what = if probe { Wait::Probe } else { Wait::Commit };
        let size = ctrl_size(s.uvc_version);
        let mut data = [0u8; SIZE_15];
        ctrl.without_v15().encode(size, &mut data);
        let cs = if probe { vs_cs::PROBE } else { vs_cs::COMMIT };
        let setup = request::setup(Query::SetCur, 0, s.interface, cs, size as u16);
        let t = self.cfg.timeouts.streaming;
        let n = Self::ctl_msg(bus, setup, &data[..size], &mut [], t, what).await?;
        if n as usize != size {
            log!(
                bus.hal,
                Error,
                "Failed to set UVC {} control: {n} bytes (exp. {size})",
                if probe { "probe" } else { "commit" }
            );
            return Err(Fault::Short {
                got: n,
                want: size as u16,
                during: what,
            }
            .into());
        }
        Ok(())
    }

    /// `uvc_probe_video`: SET the probe; unless `PROBE_MINMAX`, read
    /// GET_MIN/GET_MAX and ask for the best quality; then up to twice SET
    /// and GET_CUR, lowering the compression parameters to the minimum
    /// when the device asks for more bandwidth than the interface has
    /// (`PROBE_MINMAX`: fail with `Bandwidth`, Linux `-ENOSPC`).
    pub async fn probe<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
        const F: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        s: &Streaming<F>,
        probe: &mut StreamingControl,
    ) -> Result<()> {
        self.set_video_ctrl(bus, s, probe, true).await?;
        let minmax = !self.cfg.quirks().contains(UvcQuirks::PROBE_MINMAX);
        let (mut min, mut max) = (StreamingControl::default(), StreamingControl::default());
        if minmax {
            min = self.get_video_ctrl(bus, s, true, Query::GetMin).await?;
            max = self.get_video_ctrl(bus, s, true, Query::GetMax).await?;
            probe.comp_quality = max.comp_quality;
        }
        for _ in 0..2 {
            self.set_video_ctrl(bus, s, probe, true).await?;
            *probe = self.get_video_ctrl(bus, s, true, Query::GetCur).await?;
            if s.num_altsettings == 1 || probe.max_payload_transfer_size <= s.maxpsize {
                break;
            }
            if !minmax {
                return Err(Fault::Bandwidth(probe.max_payload_transfer_size).into());
            }
            // TODO in Linux too: negotiate compression parameters.
            probe.key_frame_rate = min.key_frame_rate;
            probe.p_frame_rate = min.p_frame_rate;
            probe.comp_quality = max.comp_quality;
            probe.comp_window_size = min.comp_window_size;
        }
        Ok(())
    }

    /// SET_INTERFACE on the bus with the core's host reconfiguration.
    async fn set_interface<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
    >(
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        interface: u8,
        alt: u8,
    ) -> Result<()> {
        enumerate::set_interface(
            bus.host, bus.hal, bus.usb, bus.dev, bus.config, bus.alts, interface, alt,
        )
        .await
        .map_err(|e| error::usb(Wait::SetInterface, e))
    }

    /// `uvc_video_init`: SET_INTERFACE 0 (the XBox Live Vision Cam needs
    /// it before any other request), GET_DEF on the probe control and SET
    /// it back when supported, then GET_CUR for the stream's current
    /// values; pick the default format and frame (the probe's, else the
    /// first). Linux ignores the SET_INTERFACE and the SET's results.
    pub async fn video_init<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
        const F: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        s: &mut Streaming<F>,
    ) -> Result<()> {
        if s.formats().is_empty() {
            log!(bus.hal, Info, "No supported video formats found.");
            return Err(Protocol::NoFormats(s.interface).into());
        }
        // linux: uvc_video_init() ignores usb_set_interface(.., 0).
        let r = Self::set_interface(bus, s.interface, 0).await;
        ignore_unless_gone(bus.hal, Wait::SetInterface, r)?;
        match self.get_video_ctrl(bus, s, true, Query::GetDef).await {
            Ok(def) => {
                s.ctrl = def;
                // linux: uvc_video_init() ignores uvc_set_video_ctrl().
                let r = self.set_video_ctrl(bus, s, &def, true).await;
                ignore_unless_gone(bus.hal, Wait::Probe, r)?;
            }
            Err(e) if e.is_gone() => return Err(e),
            Err(_) => {}
        }
        match self.get_video_ctrl(bus, s, true, Query::GetCur).await {
            Ok(c) => s.ctrl = c,
            Err(e) => {
                if e.is_proto() && self.params.elgato {
                    log!(bus.hal, Error, "Elgato Cam Link 4K firmware crash detected");
                    self.detected.elgato_crashed = true;
                }
                return Err(e);
            }
        }
        let n = s.formats().len();
        let fi = (0..n)
            .rev()
            .find(|&i| s.formats()[i].index == s.ctrl.format_index)
            .unwrap_or(0);
        let frames = s.frames_of(fi);
        if frames.is_empty() {
            log!(
                bus.hal,
                Info,
                "No frame descriptor found for the default format."
            );
            return Err(Protocol::NoFrames.into());
        }
        let fr = (0..frames.len())
            .rev()
            .find(|&i| frames[i].index == s.ctrl.frame_index)
            .unwrap_or(0);
        let frame_index = frames[fr].index;
        s.ctrl.format_index = s.formats()[fi].index;
        s.ctrl.frame_index = frame_index;
        s.def_format = fi;
        s.cur_format = fi;
        s.cur_frame = fr;
        if s.header.output {
            return Err(Unsupported::Output.into());
        }
        if self.cfg.quirks().contains(UvcQuirks::BUILTIN_ISIGHT) {
            return Err(Unsupported::Isight.into());
        }
        lifecycle::enter(bus.hal, &mut s.state, State::Configured);
        Ok(())
    }

    /// `uvc_v4l2_try_format`: choose the format and closest frame, probe
    /// the device, and report what it agreed to. Changes nothing in `s`.
    pub async fn try_format<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
        const F: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        s: &Streaming<F>,
        req: FormatRequest,
    ) -> Result<Negotiated> {
        let (fi, fr, mut probe) = probe_for(s, &req, self.cfg.quirks()).ok_or(Invalid::NoFrame)?;
        self.probe(bus, s, &mut probe).await?;
        // Some devices return invalid indices: assume the request stood.
        let fi2 = s.format_by_index(probe.format_index).unwrap_or(fi);
        let fr2 = s
            .frame_by_index(fi2, probe.frame_index)
            .unwrap_or(if fi2 == fi { fr } else { 0 });
        let fmt = s.formats()[fi2];
        let frame = s.frames_of(fi2).get(fr2).copied().ok_or(Invalid::NoFrame)?;
        Ok(Negotiated {
            format: fi2,
            frame: fr2,
            fourcc: fmt.fourcc,
            width: frame.width,
            height: frame.height,
            bytes_per_line: negotiate::bytes_per_line(fmt.fourcc, fmt.bpp, frame.width),
            size_image: probe.max_video_frame_size,
            ctrl: probe,
        })
    }

    /// `uvc_ioctl_s_fmt`: [`Controller::try_format`], then keep the probe
    /// as the stream's control and the format and frame as current.
    /// Refused while streaming (Linux `-EBUSY`).
    pub async fn set_format<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
        const F: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        s: &mut Streaming<F>,
        req: FormatRequest,
    ) -> Result<Negotiated> {
        if s.state == State::Streaming {
            return Err(Invalid::State(s.state).into());
        }
        let n = self.try_format(bus, s, req).await?;
        s.ctrl = n.ctrl;
        s.cur_format = n.format;
        s.cur_frame = n.frame;
        lifecycle::enter(bus.hal, &mut s.state, State::Configured);
        Ok(n)
    }

    /// `uvc_ioctl_s_parm`: the frame interval nearest `interval` (100 ns
    /// units) among the current frame and the same-sized frames of the
    /// format, probed. Returns the interval the device agreed to.
    pub async fn set_frame_interval<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
        const F: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        s: &mut Streaming<F>,
        interval: u32,
    ) -> Result<u32> {
        if s.state == State::Streaming {
            return Err(Invalid::State(s.state).into());
        }
        let (fr, ival) = interval_for(s, interval).ok_or(Invalid::NoFrame)?;
        let mut probe = s.ctrl;
        probe.frame_index = s.frames_of(s.cur_format)[fr].index;
        probe.frame_interval = ival;
        self.probe(bus, s, &mut probe).await?;
        s.ctrl = probe;
        s.cur_frame = fr;
        Ok(probe.frame_interval)
    }

    /// `uvc_video_start_streaming`: commit the stream's control, then
    /// (`uvc_video_start_transfer`) select the smallest altsetting that
    /// carries `dwMaxPayloadTransferSize` (toggling it first under
    /// `WAKE_AUTOSUSPEND`) or check the bulk endpoint, and size the
    /// transfers. On a failure after the commit the interface returns to
    /// altsetting 0. The caller then builds a [`crate::Capture`] from the
    /// [`Started`].
    pub async fn start<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
        const F: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        s: &mut Streaming<F>,
    ) -> Result<Started> {
        if s.state != State::Configured && s.state != State::Stopped {
            return Err(Invalid::State(s.state).into());
        }
        let fmt = *s.current_format().ok_or(Invalid::NoFrame)?;
        let ctrl = s.ctrl;
        self.set_video_ctrl(bus, s, &ctrl, false).await?;
        let r = self.start_transfer(bus, s).await;
        let transport = match r {
            Ok(t) => t,
            Err(e) => {
                if !e.is_gone() {
                    // linux: error_video: usb_set_interface(.., 0), unchecked.
                    let r = Self::set_interface(bus, s.interface, 0).await;
                    ignore_unless_gone(bus.hal, Wait::SetInterface, r)?;
                }
                return Err(e);
            }
        };
        lifecycle::enter(bus.hal, &mut s.state, State::Streaming);
        Ok(Started {
            endpoint: s.header.endpoint,
            transport,
            max_frame_size: s.ctrl.max_video_frame_size,
            compressed: fmt.compressed,
            fourcc: fmt.fourcc,
        })
    }

    /// `uvc_video_start_transfer` without the URBs.
    async fn start_transfer<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
        const F: usize,
    >(
        &self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        s: &Streaming<F>,
    ) -> Result<Transport> {
        if s.num_altsettings > 1 {
            let bandwidth = s.ctrl.max_payload_transfer_size;
            let Some(alt) = select_altsetting(s.altsettings(), bandwidth) else {
                log!(
                    bus.hal,
                    Error,
                    "No fast enough alt setting for requested bandwidth {bandwidth}"
                );
                return Err(Fault::Bandwidth(bandwidth).into());
            };
            log!(
                bus.hal,
                Debug,
                "Selecting alternate setting {} ({} B/frame bandwidth)",
                alt.alt,
                alt.psize
            );
            if self.cfg.quirks().contains(UvcQuirks::WAKE_AUTOSUSPEND) {
                // linux: both usb_set_interface() results are ignored.
                let r = Self::set_interface(bus, s.interface, alt.alt).await;
                ignore_unless_gone(bus.hal, Wait::SetInterface, r)?;
                let r = Self::set_interface(bus, s.interface, 0).await;
                ignore_unless_gone(bus.hal, Wait::SetInterface, r)?;
            }
            Self::set_interface(bus, s.interface, alt.alt).await?;
            let n = packets_per_urb(s.ctrl.max_video_frame_size, alt.psize);
            if n == 0 {
                return Err(Protocol::NoPayload.into());
            }
            Ok(Transport::Isoch {
                alt: alt.alt,
                packet: alt.psize,
                packets_per_urb: n,
            })
        } else {
            let ep = s
                .altsettings()
                .iter()
                .find(|a| a.alt == 0)
                .ok_or(Protocol::NoStreaming(s.interface))?;
            let maxp = ep.endpoint.maxp();
            if maxp == 0 {
                return Err(Protocol::NoStreaming(s.interface).into());
            }
            let max_payload = s.ctrl.max_payload_transfer_size;
            let n = packets_per_urb(max_payload, u32::from(maxp));
            if n == 0 {
                return Err(Protocol::NoPayload.into());
            }
            Ok(Transport::Bulk {
                max_packet: maxp,
                max_payload,
                transfer: u32::from(maxp) * n,
            })
        }
    }

    /// `uvc_video_stop_streaming`: cancel the stream's transfers, then
    /// return an isochronous interface to altsetting 0, or clear the halt
    /// on a bulk endpoint (what Windows does to tell the device). Linux
    /// ignores both results.
    pub async fn stop<
        HC: HostController,
        H: Hal,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
        const R: usize,
        const F: usize,
    >(
        &mut self,
        bus: &mut Bus<'_, HC, H, D, I, E, R>,
        s: &mut Streaming<F>,
        started: &Started,
    ) -> Result<()> {
        let t = self.cfg.timeouts.cancel;
        bus.host
            .cancel(bus.hal, bus.dev.handle, started.endpoint, t)
            .await
            .map_err(|e| error::transfer(Wait::Cancel, e))?;
        if s.num_altsettings > 1 {
            // linux: uvc_video_stop_streaming() ignores usb_set_interface().
            let r = Self::set_interface(bus, s.interface, 0).await;
            ignore_unless_gone(bus.hal, Wait::SetInterface, r)?;
        } else {
            // linux: uvc_video_stop_streaming() ignores usb_clear_halt().
            let r = enumerate::clear_halt(bus.host, bus.hal, bus.usb, bus.dev, started.endpoint)
                .await
                .map_err(|e| error::usb(Wait::ClearHalt, e));
            ignore_unless_gone(bus.hal, Wait::ClearHalt, r)?;
        }
        lifecycle::enter(bus.hal, &mut s.state, State::Stopped);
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
