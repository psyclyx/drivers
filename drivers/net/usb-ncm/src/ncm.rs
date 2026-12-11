//! Binding an NCM function and negotiating with it (`cdc_ncm_bind`,
//! `cdc_ncm_bind_common`, `cdc_ncm_init`, `cdc_ncm_setup`,
//! `cdc_ncm_update_rxtx_max`, `cdc_ncm_set_dgram_size`,
//! `cdc_ncm_find_endpoints`, `usbnet_get_ethernet_addr`,
//! `cdc_ncm_update_filter`), and the thin data-path calls that hand NTBs
//! and receive buffers to the host.
//!
//! [`Binding::detect`] reads descriptors only. [`Ncm::bind`] sends Linux's
//! sequence: SET_INTERFACE(data, 1) then (data, 0) to reset the data
//! interface, GET_NTB_PARAMETERS, SET_CRC_MODE(off) when the function has
//! CRC mode, SET_NTB_FORMAT when it has NTB32, the 10 ms settle,
//! SET_INTERFACE(data, 1), the MAC string, SET_NTB_INPUT_SIZE when the
//! clamped rx size differs from the device's, and GET/SET_MAX_DATAGRAM_SIZE
//! when the function has it.

use hw::{Barrier, ByteSource, Diag, DmaBuffer, DmaBytes, Fence, Segment, Sleep, log};
use usb::config::Configuration;
use usb::enumerate::{self, Device, control_msg};
use usb::host::{HostController, Transfer, TransferError, TransferFlags};
use usb::wire::ch9::EndpointDescriptor;
use usb::wire::string::StringDescriptor;

use crate::ctrl::{Config, Params};
use crate::error::{Bind, Error, ErrorExt, Invalid, Result, Unsupported, Wait};
use crate::negotiate::{self, TxAlignment};
use crate::quirks::{DriverInfo, FilterPolicy, NcmFlags, is_ncm_triple};
use crate::rx::RxParser;
use crate::status::LinkState;
use crate::tx::{Ntb, TxAggregator, TxParams};
use crate::wire::cdc::{
    CdcHeader, EtherDesc, NcmDesc, class as cdc_class, class_in, class_out, ncap, packet_filter,
    parse_cdc_header, parse_mac, request,
};
use crate::wire::ntb::{ETH_HLEN, NtbFormat};
use crate::wire::params::NtbParameters;

/// `CDC_NCM_COMM_ALTSETTING_MBIM`.
pub const COMM_ALTSETTING_MBIM: u8 = 1;
/// `CDC_NCM_DATA_ALTSETTING_NCM`: the data altsetting with the bulk pipes.
pub const DATA_ALTSETTING_NCM: u8 = 1;

/// What the descriptors say about an NCM function (`cdc_ncm_bind_common`
/// up to claiming the data interface).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Binding {
    /// The communication interface (`ctx->control`).
    pub control: u8,
    /// The data interface (`ctx->data`).
    pub data: u8,
    /// Everything `cdc_parse_cdc_header` found.
    pub cdc: CdcHeader,
    /// The Ethernet functional descriptor (`ctx->ether_desc`).
    pub ether: EtherDesc,
    /// The NCM functional descriptor (`ctx->func_desc`).
    pub func: NcmDesc,
}

impl Binding {
    /// `cdc_ncm_bind` on the first altsetting-0 interface with the NCM
    /// class triple: which interfaces form the function and what its
    /// class descriptors say, read from [`Configuration::raw`]. Touches
    /// nothing.
    pub fn detect<const I: usize, const E: usize>(
        cfg: &Config,
        config: &Configuration<I, E>,
    ) -> Result<Self> {
        let intf = config
            .interfaces()
            .iter()
            .find(|i| i.desc.alternate_setting == 0 && is_ncm_triple(&i.desc))
            .ok_or(Bind::NotNcm)?;
        Self::detect_interface(cfg, config, intf.desc.interface_number)
    }

    /// `cdc_ncm_bind` on interface `control` (the interface Linux's table
    /// matched, which for the Apple rows is a number, not a class).
    pub fn detect_interface<const I: usize, const E: usize>(
        cfg: &Config,
        config: &Configuration<I, E>,
        control: u8,
    ) -> Result<Self> {
        let intf = config.interface(control, 0).ok_or(Bind::NotNcm)?;
        // cdc_ncm_select_altsetting: an NCM/MBIM function's MBIM
        // altsetting wins when `prefer_mbim`.
        if cfg.prefer_mbim
            && config
                .interface(control, COMM_ALTSETTING_MBIM)
                .is_some_and(|a| {
                    a.desc.sub_class == cdc_class::SUBCLASS_MBIM
                        && a.desc.protocol == cdc_class::PROTO_NONE
                })
        {
            return Err(Bind::MbimPreferred.into());
        }
        if intf.desc.sub_class == cdc_class::SUBCLASS_MBIM {
            // cdc_mbim.c's business.
            return Err(Unsupported::Mbim.into());
        }
        let cdc = parse_cdc_header(config.raw(), intf.extra.clone())
            .map_err(|d| Bind::DuplicateDescriptor(d.0))?;
        let exists = |n: u8| config.interface(n, 0).is_some();
        let mut data = cdc.union_desc.map(|u| u.slave).filter(|&n| exists(n));
        // "some buggy devices have an IAD but no CDC Union".
        if cdc.union_desc.is_none()
            && let Some(iad) = config.iads().iter().find(|a| {
                control >= a.first_interface
                    && u16::from(control)
                        < u16::from(a.first_interface) + u16::from(a.interface_count)
            })
            && iad.interface_count == 2
        {
            data = control.checked_add(1).filter(|&n| exists(n));
        }
        let data = data.ok_or(Bind::NoDataInterface)?;
        let (Some(ether), Some(func)) = (cdc.ether, cdc.ncm) else {
            return Err(Bind::MissingFunctionalDescriptors.into());
        };
        Ok(Self {
            control,
            data,
            cdc,
            ether,
            func,
        })
    }
}

/// `cdc_ncm_find_endpoints` over one altsetting: `usb_find_common_endpoints`
/// ([`usb::common_endpoints`]) over the endpoints that can transfer data
/// (non-zero max packet size), keeping what an earlier interface already
/// supplied (bulk IN, bulk OUT, interrupt IN).
fn find_endpoints<const I: usize, const E: usize>(
    config: &Configuration<I, E>,
    intf: u8,
    alt: u8,
    eps: &mut [Option<EndpointDescriptor>; 3],
) {
    let found = usb::common_endpoints(
        config
            .endpoints_of(intf, alt)
            .map(|e| &e.desc)
            .filter(|d| d.maxp() != 0),
    );
    for (have, new) in eps
        .iter_mut()
        .zip([found.bulk_in, found.bulk_out, found.int_in])
    {
        if have.is_none() {
            *have = new;
        }
    }
}

/// What to do after a data transfer completes (usbnet's `rx_complete`,
/// `tx_complete`, `intr_complete` error handling), under `usb`'s
/// halt-on-error rule: a stall, transaction error or babble leaves the
/// endpoint halted on the host, and the owner of the endpoint (this
/// driver's caller) clears it before the queued transfers run again.
/// [`Ncm::recover`] does what each variant asks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum After {
    /// Use the data (if any) and queue the buffer again (success, and
    /// errors that do not halt the endpoint: counted and resubmitted).
    Resubmit,
    /// The endpoint stalled: [`Ncm::clear_halt`] before resubmitting
    /// (`EVENT_RX_HALT` / `EVENT_TX_HALT`).
    ClearHalt,
    /// A bus error (`-EPROTO`, `-ETIME`, `-EILSEQ`): count it, wait
    /// [`Timeouts::throttle`](crate::Timeouts::throttle) ("rx throttle",
    /// `THROTTLE_JIFFIES`), [`Ncm::reset_endpoint`] (the host halted it)
    /// and resubmit.
    Throttle,
    /// Babble (`-EOVERFLOW`): counted and resubmitted at once, as in
    /// Linux, after [`Ncm::reset_endpoint`] (the host halted it; the
    /// device did not).
    ResetEndpoint,
    /// Cancelled, unplugged or the host is gone: stop.
    Stop,
}

impl After {
    /// Classify a completion status.
    #[inline]
    #[must_use]
    pub const fn from_status(status: &core::result::Result<(), TransferError>) -> Self {
        match status {
            Err(TransferError::Stall) => Self::ClearHalt,
            Err(TransferError::TransactionError | TransferError::Timeout(_)) => Self::Throttle,
            Err(TransferError::Babble) => Self::ResetEndpoint,
            Err(
                TransferError::Cancelled
                | TransferError::Disconnected
                | TransferError::ControllerGone
                | TransferError::Unsupported,
            ) => Self::Stop,
            _ => Self::Resubmit,
        }
    }
}

/// A bound NCM function: endpoints, address and the negotiated sizes
/// (what `struct cdc_ncm_ctx` and `struct usbnet` hold that is not a
/// queue). Plain data; the tx and rx state are separate values made from
/// it ([`Ncm::tx_aggregator`], [`Ncm::rx_parser`], [`Ncm::link_state`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ncm {
    /// Communication interface.
    pub control: u8,
    /// Data interface.
    pub data: u8,
    /// The data interface's active altsetting.
    pub data_alt: u8,
    /// Bulk IN.
    pub bulk_in: EndpointDescriptor,
    /// Bulk OUT.
    pub bulk_out: EndpointDescriptor,
    /// Notification endpoint (interrupt IN), if any.
    pub status: Option<EndpointDescriptor>,
    /// The MAC address from `iMACAddress`.
    pub mac: [u8; 6],
    /// The GET_NTB_PARAMETERS reply.
    pub ntb: NtbParameters,
    /// `bmNetworkCapabilities`.
    pub capabilities: u8,
    /// The NTB format in use.
    pub format: NtbFormat,
    /// `ctx->rx_max`: the receive NTB size (and buffer size to post).
    pub rx_max: u32,
    /// `ctx->tx_max`: the transmit NTB size, pad byte included.
    pub tx_max: u32,
    /// `ctx->tx_max_datagrams`.
    pub tx_max_datagrams: u16,
    /// `ctx->max_ndp_size`.
    pub max_ndp_size: u32,
    /// The tx alignment after `cdc_ncm_fix_modulus`.
    pub alignment: TxAlignment,
    /// `ctx->min_tx_pkt`.
    pub min_tx_pkt: u32,
    /// `ctx->max_datagram_size`.
    pub max_datagram_size: u32,
    /// The interface MTU (`net->mtu`).
    pub mtu: u32,
    /// The largest MTU (`net->max_mtu`).
    pub max_mtu: u32,
    /// `ctx->filtering_supported`.
    pub filtering_supported: bool,
    /// The table's `driver_info` (for display; code reads [`Ncm::params`]).
    pub info: DriverInfo,
    /// `ctx->drvflags` (for display; code reads [`Ncm::params`]).
    pub flags: NcmFlags,
    /// What `info` and `flags` select, resolved at bind.
    pub params: Params,
}

impl Ncm {
    /// `cdc_ncm_bind_common` from claiming the data interface to the end
    /// of `cdc_ncm_setup`. `dev` must be configured with `config`, which
    /// `binding` was detected in; `alts` is the caller's record of each
    /// interface's altsetting (see [`enumerate::set_interface`]).
    /// `scratch` carries the control data stages (at least 28 bytes; a
    /// MAC string needs 26).
    #[allow(clippy::too_many_arguments)]
    pub async fn bind<
        HC: HostController,
        H: Sleep + Barrier + Diag,
        D: DmaBuffer,
        const I: usize,
        const E: usize,
    >(
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &mut Device,
        config: &Configuration<I, E>,
        binding: &Binding,
        alts: &mut [u8; 32],
        scratch: &mut D,
    ) -> Result<Self> {
        if scratch.len() < NtbParameters::SIZE {
            return Err(Invalid::BufferTooSmall {
                need: NtbParameters::SIZE,
                have: scratch.len(),
            }
            .into());
        }
        let lim = &cfg.limits;
        let params = cfg.params();
        let data = binding.data;
        let control = binding.control;
        let setif = async |host: &mut HC, alts: &mut [u8; 32], alt: u8| {
            enumerate::set_interface(host, hal, &cfg.usb, dev, config, alts, data, alt)
                .await
                .map_err(|e| Wait::SetInterface.usb(e))
        };

        // "Reset data interface ... Toggle the altsetting to force a reset."
        if params.toggle_altsetting {
            match setif(host, alts, DATA_ALTSETTING_NCM).await {
                Err(e) if e.is_gone() => return Err(e),
                // linux: cdc_ncm_bind_common() ignores the toggle's result.
                r => hw::ignore(hal, Wait::SetInterface, r),
            }
        }
        setif(host, alts, 0)
            .await
            .inspect_err(|e| log!(hal, Debug, "set interface failed: {e}"))?;

        // cdc_ncm_init.
        scratch.zero(0, NtbParameters::SIZE);
        scratch.sync_for_device(0, NtbParameters::SIZE);
        let n = control_msg(
            host,
            hal,
            &cfg.usb,
            dev,
            class_in(
                request::GET_NTB_PARAMETERS,
                0,
                control,
                NtbParameters::SIZE as u16,
            ),
            Some(Segment::new(scratch.bus_addr(), NtbParameters::SIZE as u32)),
            cfg.timeouts.ctrl_get,
            usb::Wait::ClassRequest,
        )
        .await
        .map_err(|e| Wait::NtbParameters.usb(e))?;
        scratch.sync_for_cpu(0, NtbParameters::SIZE);
        let ntb = NtbParameters::parse_prefix(&DmaBytes(&*scratch), n as usize);
        let caps = binding.func.capabilities;

        if caps & ncap::CRC_MODE != 0 {
            let r = Self::write_cmd(
                host,
                hal,
                cfg,
                dev,
                request::SET_CRC_MODE,
                crate::wire::cdc::CRC_NOT_APPENDED,
                control,
                None,
                Wait::CrcMode,
            )
            .await;
            match r {
                Err(e) if e.is_gone() => return Err(e),
                // linux: cdc_ncm_init() logs "SET_CRC_MODE failed" and goes on.
                r => hw::ignore(hal, Wait::CrcMode, r),
            }
        }

        // "use ndp16 by default"; SET_NTB_FORMAT only when both are on offer.
        let mut format = NtbFormat::Ntb16;
        if ntb.supports_ntb32() {
            format = params.preferred_format;
            let r = Self::write_cmd(
                host,
                hal,
                cfg,
                dev,
                request::SET_NTB_FORMAT,
                format.request_value(),
                control,
                None,
                Wait::NtbFormat,
            )
            .await;
            match r {
                Err(e) if e.is_gone() => return Err(e),
                Err(e) => {
                    format = NtbFormat::Ntb16;
                    log!(hal, Error, "SET_NTB_FORMAT failed: {e}");
                }
                Ok(()) => {}
            }
        }
        let tx_max_datagrams = negotiate::tx_max_datagrams(lim, ntb.ntb_out_max_datagrams);
        let max_ndp_size = negotiate::max_ndp_size(format, tx_max_datagrams);
        log!(
            hal,
            Debug,
            "dwNtbInMaxSize={} dwNtbOutMaxSize={} wNdpOutPayloadRemainder={} wNdpOutDivisor={} wNdpOutAlignment={} wNtbOutMaxDatagrams={} flags={:#x}",
            ntb.ntb_in_max_size,
            ntb.ntb_out_max_size,
            ntb.ndp_out_payload_remainder,
            ntb.ndp_out_divisor,
            ntb.ndp_out_alignment,
            ntb.ntb_out_max_datagrams,
            caps
        );

        // "Some firmwares need a pause here".
        hal.sleep(cfg.timeouts.init_settle).await;
        setif(host, alts, DATA_ALTSETTING_NCM)
            .await
            .inspect_err(|e| log!(hal, Debug, "set interface failed: {e}"))?;

        // cdc_ncm_find_endpoints(data) then (control).
        let mut eps = [None; 3];
        find_endpoints(config, data, DATA_ALTSETTING_NCM, &mut eps);
        find_endpoints(config, control, 0, &mut eps);
        let [Some(bulk_in), Some(bulk_out), status] = eps else {
            log!(hal, Debug, "failed to collect endpoints");
            return Err(Bind::MissingEndpoints.into());
        };
        if status.is_none() && params.link_intr {
            log!(hal, Debug, "failed to collect endpoints");
            return Err(Bind::MissingEndpoints.into());
        }

        let mac = Self::mac_address(host, hal, cfg, dev, scratch, binding.ether.mac_string)
            .await
            .inspect_err(|_| log!(hal, Error, "failed to get mac address"))?;
        log!(
            hal,
            Info,
            "MAC-Address: {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
            mac[0],
            mac[1],
            mac[2],
            mac[3],
            mac[4],
            mac[5]
        );

        let max_dgram = negotiate::max_dgram_size(lim, Some(binding.ether.max_segment_size));
        let mut ncm = Self {
            control,
            data,
            data_alt: DATA_ALTSETTING_NCM,
            bulk_in,
            bulk_out,
            status,
            mac,
            ntb,
            capabilities: caps,
            format,
            rx_max: ntb.ntb_in_max_size,
            tx_max: ntb.ntb_out_max_size,
            tx_max_datagrams,
            max_ndp_size,
            alignment: TxAlignment {
                ndp_modulus: ntb.ndp_out_alignment,
                modulus: ntb.ndp_out_divisor,
                remainder: ntb.ndp_out_payload_remainder,
            },
            min_tx_pkt: 0,
            // Not yet set when cdc_ncm_setup first clamps tx_max.
            max_datagram_size: 0,
            mtu: lim.initial_mtu,
            max_mtu: max_dgram.saturating_sub(ETH_HLEN),
            filtering_supported: caps & ncap::ETH_FILTER != 0,
            info: cfg.info,
            flags: cfg.flags,
            params,
        };

        // cdc_ncm_setup.
        let (def_rx, def_tx) = negotiate::default_sizes(lim, &ntb);
        ncm.update_rxtx_max(
            host,
            hal,
            cfg,
            dev,
            scratch,
            cfg.rx_max.unwrap_or(def_rx),
            cfg.tx_max.unwrap_or(def_tx),
        )
        .await?;
        ncm.alignment = negotiate::fix_modulus(
            lim,
            ntb.ndp_out_alignment,
            ntb.ndp_out_divisor,
            ntb.ndp_out_payload_remainder,
            ncm.tx_max,
        );
        ncm.set_dgram_size(host, hal, cfg, dev, scratch, max_dgram)
            .await?;
        if params.ndp_to_end {
            log!(
                hal,
                Info,
                "NDP will be placed at end of frame for this device."
            );
        }
        Ok(ncm)
    }

    /// `usbnet_write_cmd` of a class request to the communication
    /// interface, with an optional OUT data stage already in place.
    #[allow(clippy::too_many_arguments)]
    async fn write_cmd<HC: HostController, H: Sleep + Barrier + Diag>(
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
        req: u8,
        value: u16,
        intf: u8,
        data: Option<Segment>,
        what: Wait,
    ) -> Result<()> {
        let len = data.map_or(0, |s| s.len as u16);
        control_msg(
            host,
            hal,
            &cfg.usb,
            dev,
            class_out(req, value, intf, len),
            data,
            cfg.timeouts.ctrl_set,
            usb::Wait::ClassRequest,
        )
        .await
        .map(|_| ())
        .map_err(|e| what.usb(e))
    }

    /// `usbnet_get_ethernet_addr`: read string `index` as at most 12
    /// characters (`usb_string` into a 13-byte buffer) and require exactly
    /// 12 hex digits.
    async fn mac_address<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &mut Device,
        scratch: &mut D,
        index: u8,
    ) -> Result<[u8; 6]> {
        let n = match enumerate::get_string(host, hal, &cfg.usb, dev, scratch, index).await {
            Ok(n) => n,
            Err(e) if usb::ErrorExt::is_gone(&e) => return Err(Wait::MacAddress.usb(e)),
            Err(e) => {
                log!(hal, Debug, "bad MAC string {index} fetch, {e}");
                return Err(Bind::BadMacAddress.into());
            }
        };
        let mut raw = [0u8; 255];
        let n = n.min(raw.len()).min(scratch.len());
        scratch.sync_for_cpu(0, n);
        scratch.read_bytes(0, &mut raw[..n]);
        let mut text = [0u8; 12];
        let got = StringDescriptor::new(&raw[..n]).map_or(0, |s| s.copy_utf8(&mut text));
        if got != 12 {
            log!(hal, Debug, "bad MAC string {index} fetch, {got}");
            return Err(Bind::BadMacAddress.into());
        }
        parse_mac(&text).ok_or(Error::from(Bind::BadMacAddress))
    }

    /// `cdc_ncm_update_rxtx_max`: clamp and set the rx and tx NTB sizes,
    /// telling the device about a new rx size with SET_NTB_INPUT_SIZE (a
    /// failure keeps the old size, as Linux does). Rebuild the
    /// [`TxAggregator`] and [`RxParser`] afterwards.
    #[allow(clippy::too_many_arguments)]
    pub async fn update_rxtx_max<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
        scratch: &mut D,
        new_rx: u32,
        new_tx: u32,
    ) -> Result<()> {
        let lim = &cfg.limits;
        let val = negotiate::check_rx_max(lim, self.ntb.ntb_in_max_size, new_rx);
        if val != self.rx_max {
            log!(hal, Info, "setting rx_max = {val}");
            scratch.write_u32_le(0, val);
            scratch.sync_for_device(0, 4);
            let r = Self::write_cmd(
                host,
                hal,
                cfg,
                dev,
                request::SET_NTB_INPUT_SIZE,
                0,
                self.control,
                Some(Segment::new(scratch.bus_addr(), 4)),
                Wait::NtbInputSize,
            )
            .await;
            match r {
                Ok(()) => self.rx_max = val,
                Err(e) if e.is_gone() => return Err(e),
                // linux: cdc_ncm_update_rxtx_max() keeps the old size
                // ("Setting NTB Input Size failed").
                r => hw::ignore(hal, Wait::NtbInputSize, r),
            }
        }
        let val = negotiate::check_tx_max(
            lim,
            self.format,
            self.max_datagram_size,
            self.max_ndp_size,
            self.ntb.ntb_out_max_size,
            new_tx,
        );
        if val != self.tx_max {
            log!(hal, Info, "setting tx_max = {val}");
        }
        let mp = self.bulk_out.maxp();
        self.tx_max = negotiate::tx_max_with_pad(val, self.ntb.ntb_out_max_size, mp);
        self.min_tx_pkt = negotiate::min_tx_pkt(lim, self.tx_max, mp);
        Ok(())
    }

    /// `cdc_ncm_set_dgram_size`: clamp `new_size` to [1514, 8192]; when the
    /// function has GET/SET_MAX_DATAGRAM_SIZE, read the device's value and
    /// write ours if it differs (failures are ignored, as in Linux); cap
    /// the MTU at the datagram size less the Ethernet header.
    #[allow(clippy::too_many_arguments)]
    pub async fn set_dgram_size<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
        scratch: &mut D,
        new_size: u32,
    ) -> Result<()> {
        self.max_datagram_size = negotiate::datagram_size(&cfg.limits, new_size);
        if self.capabilities & ncap::MAX_DATAGRAM_SIZE != 0 {
            scratch.zero(0, 2);
            scratch.sync_for_device(0, 2);
            let r = control_msg(
                host,
                hal,
                &cfg.usb,
                dev,
                class_in(request::GET_MAX_DATAGRAM_SIZE, 0, self.control, 2),
                Some(Segment::new(scratch.bus_addr(), 2)),
                cfg.timeouts.ctrl_get,
                usb::Wait::ClassRequest,
            )
            .await
            .map_err(|e| Wait::MaxDatagramSize.usb(e));
            match r {
                Err(e) if e.is_gone() => return Err(e),
                Ok(2) => {
                    scratch.sync_for_cpu(0, 2);
                    let cur = u32::from(scratch.read_u16_le(0));
                    if cur != self.max_datagram_size {
                        scratch.write_u16_le(0, self.max_datagram_size as u16);
                        scratch.sync_for_device(0, 2);
                        let r = Self::write_cmd(
                            host,
                            hal,
                            cfg,
                            dev,
                            request::SET_MAX_DATAGRAM_SIZE,
                            0,
                            self.control,
                            Some(Segment::new(scratch.bus_addr(), 2)),
                            Wait::MaxDatagramSize,
                        )
                        .await;
                        match r {
                            Err(e) if e.is_gone() => return Err(e),
                            // linux: cdc_ncm_set_dgram_size() logs
                            // "SET_MAX_DATAGRAM_SIZE failed" and goes on.
                            r => hw::ignore(hal, Wait::MaxDatagramSize, r),
                        }
                    }
                }
                // linux: "GET_MAX_DATAGRAM_SIZE failed" (a short reply too).
                r => hw::ignore(hal, Wait::MaxDatagramSize, r.map(drop)),
            }
        }
        self.mtu = self
            .mtu
            .min(self.max_datagram_size.saturating_sub(ETH_HLEN));
        Ok(())
    }

    /// `cdc_ncm_change_mtu`: set the MTU and renegotiate the datagram size.
    /// An MTU above `max_mtu` is refused (the net core's check).
    #[allow(clippy::too_many_arguments)]
    pub async fn change_mtu<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
        scratch: &mut D,
        new_mtu: u32,
    ) -> Result<()> {
        if new_mtu > self.max_mtu {
            return Err(Invalid::Mtu(new_mtu).into());
        }
        self.mtu = new_mtu;
        self.set_dgram_size(host, hal, cfg, dev, scratch, new_mtu + ETH_HLEN)
            .await
    }

    /// The SET_ETHERNET_PACKET_FILTER value `usbnet_cdc_update_filter`
    /// computes: directed and broadcast, plus promiscuous and every
    /// multicast as asked.
    #[inline]
    #[must_use]
    pub const fn packet_filter(promiscuous: bool, all_multicast: bool) -> u16 {
        let mut f = packet_filter::DIRECTED | packet_filter::BROADCAST;
        if promiscuous {
            f |= packet_filter::PROMISCUOUS;
        }
        if all_multicast {
            f |= packet_filter::ALL_MULTICAST;
        }
        f
    }

    /// `set_rx_mode` (`cdc_ncm_update_filter` / `usbnet_cdc_update_filter`):
    /// send SET_ETHERNET_PACKET_FILTER(`filter`) when the table's policy
    /// and the function's capabilities say so. Returns whether it was
    /// sent; the device's answer is ignored, as in Linux.
    pub async fn set_packet_filter<HC: HostController, H: Sleep + Barrier + Diag>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
        filter: u16,
    ) -> Result<bool> {
        if self.params.filter == FilterPolicy::IfSupported && !self.filtering_supported {
            return Ok(false);
        }
        let r = Self::write_cmd(
            host,
            hal,
            cfg,
            dev,
            request::SET_ETHERNET_PACKET_FILTER,
            filter,
            self.control,
            None,
            Wait::PacketFilter,
        )
        .await;
        match r {
            Err(e) if e.is_gone() => Err(e),
            r => {
                // linux: usbnet_cdc_update_filter() ignores the result.
                hw::ignore(hal, Wait::PacketFilter, r);
                Ok(true)
            }
        }
    }

    /// The tx parameters.
    #[must_use]
    pub const fn tx_params(&self) -> TxParams {
        TxParams {
            format: self.format,
            tx_max: self.tx_max,
            max_datagrams: self.tx_max_datagrams,
            modulus: self.alignment.modulus,
            remainder: self.alignment.remainder,
            ndp_modulus: self.alignment.ndp_modulus,
            max_ndp_size: self.max_ndp_size,
            min_tx_pkt: self.min_tx_pkt,
            maxpacket: self.bulk_out.maxp(),
            ndp_to_end: self.params.ndp_to_end,
            send_zlp: self.params.zero_packet,
        }
    }
    /// A transmit aggregator for the negotiated parameters.
    pub fn tx_aggregator(&self, cfg: &Config) -> Result<TxAggregator> {
        TxAggregator::new(self.tx_params(), &cfg.limits).map_err(Error::Invalid)
    }
    /// A receive parser for the negotiated parameters.
    #[must_use]
    pub const fn rx_parser(&self, cfg: &Config) -> RxParser {
        RxParser::new(self.format, self.rx_max, cfg.limits.rx_ndp_loops)
    }
    /// The link state at open: carrier off until the device says
    /// otherwise for `FLAG_LINK_INTR` functions, on for the others.
    #[must_use]
    pub const fn link_state(&self) -> LinkState {
        let mut l = LinkState::new();
        if !self.params.link_intr {
            l.set_carrier(true);
        }
        l
    }

    /// Queue a receive transfer of up to `rx_max` bytes into `buf`
    /// (`rx_submit` with `rx_urb_size = rx_max`). Sync; never waits.
    #[inline]
    pub fn submit_rx<HC: HostController, B: Barrier>(
        &self,
        host: &mut HC,
        hal: &B,
        dev: &Device,
        buf: Segment,
        token: u32,
    ) -> core::result::Result<(), TransferError> {
        let data = Segment::new(buf.addr, buf.len.min(self.rx_max));
        host.submit(
            hal,
            dev.handle,
            Transfer::new(self.bulk_in.address, data, token),
        )
    }

    /// Queue a read of the notification endpoint (`init_status`: one
    /// max-packet transfer). Sync; never waits.
    #[inline]
    pub fn submit_status<HC: HostController, B: Barrier>(
        &self,
        host: &mut HC,
        hal: &B,
        dev: &Device,
        buf: Segment,
        token: u32,
    ) -> core::result::Result<(), TransferError> {
        let Some(ep) = self.status else {
            return Err(TransferError::Unsupported);
        };
        let data = Segment::new(buf.addr, buf.len.min(u32::from(ep.maxp())));
        host.submit(hal, dev.handle, Transfer::new(ep.address, data, token))
    }

    /// Hand a finished NTB to the bulk OUT endpoint, fenced, with
    /// `URB_ZERO_PACKET` ([`TransferFlags::ZERO_PACKET`]) when [`Ntb::zlp`]
    /// says so (usbnet's `FLAG_SEND_ZLP` handling: the host ends the
    /// transfer with a zero-length packet; one completion). Sync; never
    /// waits.
    #[inline]
    pub fn transmit<HC: HostController, B: Barrier>(
        &self,
        host: &mut HC,
        hal: &B,
        dev: &Device,
        ntb: &Ntb,
        token: u32,
    ) -> core::result::Result<(), TransferError> {
        hal.fence(Fence::DmaWrite);
        let flags = if ntb.zlp {
            TransferFlags::ZERO_PACKET
        } else {
            TransferFlags::NONE
        };
        let x = Transfer::new(self.bulk_out.address, ntb.segment, token).with_flags(flags);
        host.submit(hal, dev.handle, x)
    }

    /// Recover a halted endpoint (usbnet's `EVENT_RX_HALT`/`EVENT_TX_HALT`
    /// → `unlink_urbs` + `usb_clear_halt`): cancel what is queued on it,
    /// then CLEAR_FEATURE(ENDPOINT_HALT) and the host-side reset.
    pub async fn clear_halt<HC: HostController, H: Sleep + Barrier + Diag>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
        endpoint: u8,
    ) -> Result<()> {
        host.cancel(hal, dev.handle, endpoint, cfg.timeouts.cancel)
            .await
            .map_err(|e| Wait::Cancel.transfer(e))?;
        enumerate::clear_halt(host, hal, &cfg.usb, dev, endpoint)
            .await
            .map_err(|e| Wait::ClearHalt.usb(e))
    }

    /// Reset `endpoint` on the host only (no request to the device) after
    /// a transaction error or babble halted it there (`usb`'s halt-on-error
    /// rule; Linux's HCDs do this on their own before usbnet resubmits).
    /// The transfers queued behind the failed one resume.
    pub async fn reset_endpoint<HC: HostController, H: Sleep + Barrier + Diag>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
        endpoint: u8,
    ) -> Result<()> {
        host.reset_endpoint(hal, dev.handle, endpoint, cfg.timeouts.cancel)
            .await
            .map_err(|e| Wait::ResetEndpoint.transfer(e))
    }

    /// Do what `after` asks for `endpoint` before the caller resubmits:
    /// [`clear_halt`](Self::clear_halt) after a stall, the throttle pause
    /// and [`reset_endpoint`](Self::reset_endpoint) after a bus error, the
    /// reset alone after babble, nothing otherwise.
    pub async fn recover<HC: HostController, H: Sleep + Barrier + Diag>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
        endpoint: u8,
        after: After,
    ) -> Result<()> {
        match after {
            After::Resubmit | After::Stop => Ok(()),
            After::ClearHalt => self.clear_halt(host, hal, cfg, dev, endpoint).await,
            After::Throttle => {
                hal.sleep(cfg.timeouts.throttle).await;
                self.reset_endpoint(host, hal, cfg, dev, endpoint).await
            }
            After::ResetEndpoint => self.reset_endpoint(host, hal, cfg, dev, endpoint).await,
        }
    }

    /// Stop the data path (`usbnet_stop` → `usbnet_terminate_urbs`):
    /// cancel every queued transfer on the three endpoints.
    pub async fn stop<HC: HostController, H: Sleep + Barrier + Diag>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
    ) -> Result<()> {
        let status = self.status.map(|e| e.address);
        for ep in [
            Some(self.bulk_in.address),
            Some(self.bulk_out.address),
            status,
        ]
        .into_iter()
        .flatten()
        {
            host.cancel(hal, dev.handle, ep, cfg.timeouts.cancel)
                .await
                .map_err(|e| Wait::Cancel.transfer(e))?;
        }
        Ok(())
    }

    /// `cdc_ncm_unbind`: stop, then release the data interface, which
    /// returns it to altsetting 0 (`usb_driver_release_interface`).
    pub async fn unbind<
        HC: HostController,
        H: Sleep + Barrier + Diag,
        const I: usize,
        const E: usize,
    >(
        &mut self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
        config: &Configuration<I, E>,
        alts: &mut [u8; 32],
    ) -> Result<()> {
        self.stop(host, hal, cfg, dev).await?;
        enumerate::set_interface(host, hal, &cfg.usb, dev, config, alts, self.data, 0)
            .await
            .map_err(|e| Wait::SetInterface.usb(e))?;
        self.data_alt = 0;
        Ok(())
    }
}
