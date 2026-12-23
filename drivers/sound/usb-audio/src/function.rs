//! Binding an audio function from a parsed configuration: Linux
//! `snd_usb_create_streams` (`card.c`: find the streaming interfaces from
//! the UAC1 header or the UAC2 interface association) and
//! `__snd_usb_parse_audio_interface` / `snd_usb_get_audioformat_uac12` /
//! `snd_usb_parse_audio_format` (`stream.c`, `format.c`: one
//! [`AudioFormat`] per usable altsetting), as a pure function over the
//! configuration blob. Nothing is sent to the device here; the UAC2
//! sample rates, which come from control requests, are filled in by
//! [`crate::Controller::bind`].

use core::ops::Range;

use hw::{ByteSource, log};
use usb::config::{Configuration, InterfaceInfo};
use usb::wire::ch9::{
    DescriptorHeader, DescriptorHeaders, EndpointDescriptor, Speed, TransferKind, descriptor,
    max_periodic_payload,
};

use crate::clock::{ClockEntity, ClockGraph};
use crate::error::{Invalid, Protocol, Result, Unsupported};
use crate::format::{
    AudioFormat, Direction, PcmFormats, RawEndpoint, TYPE_III_FORMATS, UsbId, datainterval,
    extigy_rejects, fixup_rates_v1, select_sync, type_i_formats, type_ii_formats,
};
use crate::quirks::AudioQuirks;
use crate::wire::ac::{
    self, ClockMultiplier, ClockSelector, ClockSource, HeaderV1, InputTerminal, OutputTerminal,
};
use crate::wire::stream::{
    AS_GENERAL, AsGeneral, FORMAT_TYPE, FORMAT_TYPE_I, FORMAT_TYPE_II, FORMAT_TYPE_III, FormatType,
    IsoEndpoint, RateSet, rates_v1,
};
use crate::wire::{
    CLASS_AUDIO, CLASS_VENDOR_SPEC, DT_CS_ENDPOINT, DT_CS_INTERFACE, DescView,
    SUBCLASS_AUDIOCONTROL, SUBCLASS_AUDIOSTREAMING, SUBCLASS_MIDISTREAMING, SUBCLASS_VENDOR_SPEC,
    Uac, cs_interface,
};

/// Formats (altsettings) a function keeps.
pub const MAX_FORMATS: usize = 16;
/// Streaming interfaces a function keeps (Linux `MAX_CARD_INTERFACES` is 16).
pub const MAX_STREAMS: usize = 8;

/// What the parser needs to know about the device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeviceInfo {
    /// Speed it runs at.
    pub speed: Speed,
    /// idVendor/idProduct.
    pub id: UsbId,
    /// Its audio quirks ([`crate::Config::quirks`]).
    pub quirks: AudioQuirks,
}

/// Why an altsetting was not turned into a format (Linux's `dev_err` /
/// `usb_audio_info` lines), counted per kind in [`AudioFunction::skipped`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Skipped {
    /// Not an audio-streaming altsetting with an isochronous endpoint.
    pub not_streaming: u16,
    /// UAC3 altsettings.
    pub uac3: u16,
    /// Missing or invalid AS_GENERAL / FORMAT_TYPE / terminal link.
    pub bad_descriptor: u16,
    /// Format type or sample size not supported.
    pub unsupported_format: u16,
    /// Formats beyond [`MAX_FORMATS`].
    pub overflow: u16,
}

/// The audio function: Linux's `struct snd_usb_audio` minus the ALSA
/// card, as plain data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AudioFunction {
    /// Release of the class (the AudioControl interface's protocol).
    pub uac: Uac,
    /// The AudioControl interface number.
    pub control_interface: u8,
    /// The device.
    pub info: DeviceInfo,
    /// The clock entities (UAC2).
    pub clocks: ClockGraph,
    streams: [u8; MAX_STREAMS],
    n_streams: u8,
    formats: [AudioFormat; MAX_FORMATS],
    n_formats: u8,
    /// Altsettings not turned into formats, by reason.
    pub skipped: Skipped,
}

const EMPTY_FORMAT: AudioFormat = AudioFormat {
    uac: Uac::V1,
    interface: 0,
    altsetting: 0,
    direction: Direction::Playback,
    endpoint: 0,
    ep_attr: 0,
    ep_interval: 0,
    datainterval: 0,
    maxpacksize: 0,
    attributes: 0,
    fmt_type: 0,
    formats: PcmFormats::NONE,
    fmt_bits: 0,
    fmt_sz: 0,
    channels: 0,
    channel_config: 0,
    frame_size: 0,
    clock: 0,
    rates: RateSet::EMPTY,
    rates_pending: false,
    sync: None,
    dsd_raw: false,
};

impl AudioFunction {
    /// Parse the `n`th audio function of `config` (0 = first): find its
    /// AudioControl interface, the streaming interfaces it owns, and
    /// every usable altsetting, reading the class-specific descriptors
    /// from [`Configuration::raw`] (which must be
    /// [complete](Configuration::raw_complete)). Touches nothing on the
    /// device.
    pub fn parse<const I: usize, const E: usize, const R: usize>(
        config: &Configuration<I, E, R>,
        info: DeviceInfo,
        n: usize,
    ) -> Result<Self> {
        if !config.raw_complete() {
            return Err(Invalid::RawIncomplete.into());
        }
        let blob = config.raw();
        let ac = config
            .interfaces()
            .iter()
            .filter(|i| {
                i.desc.alternate_setting == 0
                    && i.desc.class == CLASS_AUDIO
                    && i.desc.sub_class == SUBCLASS_AUDIOCONTROL
            })
            .nth(n)
            .ok_or(Protocol::NoHeader)?;
        let ctrlif = ac.desc.interface_number;
        let uac = Uac::from_protocol(ac.desc.protocol).ok_or(Unsupported::Uac3)?;
        if info.speed == Speed::Low {
            return Err(Unsupported::LowSpeed.into());
        }
        let mut f = Self {
            uac,
            control_interface: ctrlif,
            info,
            clocks: ClockGraph::new(),
            streams: [0; MAX_STREAMS],
            n_streams: 0,
            formats: [EMPTY_FORMAT; MAX_FORMATS],
            n_formats: 0,
            skipped: Skipped::default(),
        };
        let ac_extra = ac.extra.clone();
        // snd_usb_create_streams: which interfaces stream.
        match uac {
            Uac::V1 => {
                let off = cs_interface(blob, ac_extra.clone(), ac::HEADER)
                    .next()
                    .map(|h| h.offset)
                    .ok_or(Protocol::NoHeader)?;
                let rest = ac_extra.end - off;
                let h = HeaderV1::parse(&DescView::at(blob, off)).ok_or(Protocol::NoHeader)?;
                if h.in_collection == 0 {
                    return Err(Protocol::EmptyFunction.into());
                }
                if rest < HeaderV1::SIZE + usize::from(h.in_collection) {
                    return Err(Protocol::NoHeader.into());
                }
                for &i in h.interfaces() {
                    f.add_stream(i);
                }
            }
            Uac::V2 => {
                let assoc = config
                    .iads()
                    .iter()
                    .find(|a| a.covers(ctrlif))
                    .or_else(|| {
                        // "Firmware writers cannot count to three": the IAD
                        // of the next interface (NuForce UDH-100).
                        config.iads().iter().find(|a| {
                            a.covers(ctrlif.wrapping_add(1))
                                && a.function_class == CLASS_AUDIO
                                && a.function_protocol == crate::wire::UAC_VERSION_2
                        })
                    })
                    .ok_or(Protocol::NoAssociation)?;
                for k in 0..assoc.interface_count {
                    let i = assoc.first_interface.wrapping_add(k);
                    if i != ctrlif {
                        f.add_stream(i);
                    }
                }
                f.collect_clocks(blob, ac_extra.clone());
            }
        }
        let streams = f.streams;
        for &ifnum in &streams[..usize::from(f.n_streams)] {
            f.create_stream(config, blob, &ac_extra, ifnum);
        }
        if f.n_formats == 0 {
            return Err(Protocol::NoFormats.into());
        }
        Ok(f)
    }

    fn add_stream(&mut self, i: u8) {
        if usize::from(self.n_streams) < MAX_STREAMS && !self.streaming_interfaces().contains(&i) {
            self.streams[usize::from(self.n_streams)] = i;
            self.n_streams += 1;
        }
    }

    fn collect_clocks<B: ByteSource + ?Sized>(&mut self, blob: &B, range: Range<usize>) {
        for h in DescriptorHeaders::in_range(blob, range).filter(|h| h.kind == DT_CS_INTERFACE) {
            let v = DescView::at(blob, h.offset);
            let e = match h.subtype(blob) {
                ac::CLOCK_SOURCE => ClockSource::parse(&v).map(ClockEntity::Source),
                ac::CLOCK_SELECTOR => ClockSelector::parse(&v).map(ClockEntity::Selector),
                ac::CLOCK_MULTIPLIER => ClockMultiplier::parse(&v).map(ClockEntity::Multiplier),
                _ => None,
            };
            if let Some(e) = e {
                self.clocks.push(e);
            }
        }
    }

    /// The streaming interface numbers the function owns.
    #[must_use]
    pub fn streaming_interfaces(&self) -> &[u8] {
        &self.streams[..usize::from(self.n_streams)]
    }

    /// The formats, in Linux's order (per interface: PCM altsettings, then
    /// the others).
    #[must_use]
    pub fn formats(&self) -> &[AudioFormat] {
        &self.formats[..usize::from(self.n_formats)]
    }

    /// Mutable formats (the control path fills in UAC2 rates).
    pub(crate) fn formats_mut(&mut self) -> &mut [AudioFormat] {
        &mut self.formats[..usize::from(self.n_formats)]
    }

    /// Drop format `i` (Linux `audioformat_free` after a failed parse).
    pub(crate) fn remove_format(&mut self, i: usize) {
        let n = usize::from(self.n_formats);
        if i < n {
            self.formats.copy_within(i + 1..n, i);
            self.n_formats -= 1;
        }
    }

    /// `snd_usb_create_stream` for one interface number.
    fn create_stream<B: ByteSource + ?Sized, const I: usize, const E: usize, const R: usize>(
        &mut self,
        config: &Configuration<I, E, R>,
        blob: &B,
        ac_extra: &Range<usize>,
        ifnum: u8,
    ) {
        let Some(alt0) = config.interface(ifnum, 0) else {
            return;
        };
        let d = alt0.desc;
        if (d.class == CLASS_AUDIO || d.class == CLASS_VENDOR_SPEC)
            && d.sub_class == SUBCLASS_MIDISTREAMING
        {
            return;
        }
        if (d.class != CLASS_AUDIO && d.class != CLASS_VENDOR_SPEC)
            || d.sub_class != SUBCLASS_AUDIOSTREAMING
        {
            return;
        }
        // snd_usb_parse_audio_interface: PCM formats, then the others.
        let mut has_non_pcm = false;
        self.parse_interface(config, blob, ac_extra, ifnum, &mut has_non_pcm, false);
        if has_non_pcm {
            self.parse_interface(config, blob, ac_extra, ifnum, &mut has_non_pcm, true);
        }
    }

    #[allow(clippy::too_many_lines)]
    fn parse_interface<B: ByteSource + ?Sized, const I: usize, const E: usize, const R: usize>(
        &mut self,
        config: &Configuration<I, E, R>,
        blob: &B,
        ac_extra: &Range<usize>,
        ifnum: u8,
        has_non_pcm: &mut bool,
        non_pcm: bool,
    ) {
        let id = self.info.id;
        let mut num = config
            .interfaces()
            .iter()
            .filter(|i| i.desc.interface_number == ifnum)
            .count();
        // Dallas DS4201: the fifth altsetting misses its sync pipe.
        if id == UsbId::new(0x04fa, 0x4201) && num >= 4 {
            num = 4;
        }
        let mut prev: Option<AudioFormat> = None;
        for alts in config
            .interfaces()
            .iter()
            .filter(|i| i.desc.interface_number == ifnum)
            .take(num)
        {
            let d = alts.desc;
            let mut eps = config.endpoints_of(ifnum, d.alternate_setting);
            let ep0 = eps.next();
            let ep1 = eps.next();
            let Some(ep0) = ep0 else {
                self.skipped.not_streaming += 1;
                continue;
            };
            if ((d.class != CLASS_AUDIO
                || (d.sub_class != SUBCLASS_AUDIOSTREAMING && d.sub_class != SUBCLASS_VENDOR_SPEC))
                && d.class != CLASS_VENDOR_SPEC)
                || d.num_endpoints < 1
                || ep0.desc.max_packet_size == 0
                || ep0.desc.kind() != TransferKind::Isochronous
            {
                self.skipped.not_streaming += 1;
                continue;
            }
            let mut protocol = d.protocol;
            // Roland vendor-class streaming interfaces are UAC1.
            if id.vendor == 0x0582 && d.class == CLASS_VENDOR_SPEC && protocol <= 2 {
                protocol = crate::wire::UAC_VERSION_1;
            }
            let Some(uac) = Uac::from_protocol(protocol) else {
                self.skipped.uac3 += 1;
                continue;
            };
            // Blue Microphones: a mislabeled last altsetting.
            let bm_quirk = d.alternate_setting == 2
                && num == 3
                && prev.is_some_and(|p| {
                    p.altsetting == 1
                        && p.channels == 1
                        && p.formats == PcmFormats::S16_LE
                        && uac == Uac::V1
                        && u32::from(ep0.desc.max_packet_size) == p.maxpacksize * 2
                });
            let Some(mut fp) = self.audioformat(
                blob,
                ac_extra,
                alts,
                uac,
                (&ep0.desc, ep0.companion, ep0.extra.clone()),
                ep1.map(|e| e.extra.clone()),
                bm_quirk,
            ) else {
                continue;
            };
            prev = Some(fp);
            if fp.fmt_type != FORMAT_TYPE_I {
                *has_non_pcm = true;
            }
            if (fp.fmt_type == FORMAT_TYPE_I) == non_pcm {
                continue;
            }
            // snd_usb_audioformat_set_sync_ep (its result is not checked).
            let scan_from = alts.extra.end;
            let raw0 = raw_endpoint(blob, scan_from, ep0.desc.address);
            let second = ep1.map(|e| (e.desc, raw_endpoint(blob, scan_from, e.desc.address)));
            fp.sync = select_sync(
                (&ep0.desc, raw0),
                second.as_ref().map(|(d, r)| (d, *r)),
                self.info.speed,
            )
            .unwrap_or_default();
            if usize::from(self.n_formats) < MAX_FORMATS {
                self.formats[usize::from(self.n_formats)] = fp;
                self.n_formats += 1;
            } else {
                self.skipped.overflow += 1;
            }
        }
    }

    /// `snd_usb_get_audioformat_uac12` + `snd_usb_parse_audio_format`.
    #[allow(clippy::too_many_arguments)]
    fn audioformat<B: ByteSource + ?Sized>(
        &mut self,
        blob: &B,
        ac_extra: &Range<usize>,
        alts: &InterfaceInfo,
        uac: Uac,
        ep0: (
            &EndpointDescriptor,
            Option<usb::wire::ch9::SsEndpointCompanion>,
            Range<usize>,
        ),
        ep1_extra: Option<Range<usize>>,
        bm_quirk: bool,
    ) -> Option<AudioFormat> {
        let d = alts.desc;
        let (ep, companion, ep0_extra) = ep0;
        let Some(as_off) = cs_interface(blob, alts.extra.clone(), AS_GENERAL)
            .next()
            .map(|h| h.offset)
        else {
            self.skipped.bad_descriptor += 1;
            return None;
        };
        let Some(asg) = AsGeneral::parse(&DescView::at(blob, as_off), uac) else {
            self.skipped.bad_descriptor += 1;
            return None;
        };
        let mut num_channels = 0u8;
        let mut chconfig = 0u32;
        let mut clock = 0u8;
        let it = find_terminal(blob, ac_extra, ac::INPUT_TERMINAL, asg.terminal_link, uac)
            .and_then(|o| InputTerminal::parse(&DescView::at(blob, o), uac));
        match uac {
            Uac::V1 => {
                if let Some(t) = it {
                    num_channels = t.nr_channels;
                    chconfig = t.channel_config;
                }
            }
            Uac::V2 => {
                num_channels = asg.nr_channels;
                chconfig = asg.channel_config;
                if let Some(t) = it {
                    clock = t.clock_source;
                    if chconfig == 0 && num_channels == t.nr_channels {
                        chconfig = t.channel_config;
                    }
                } else if let Some(t) =
                    find_terminal(blob, ac_extra, ac::OUTPUT_TERMINAL, asg.terminal_link, uac)
                        .and_then(|o| OutputTerminal::parse(&DescView::at(blob, o), uac))
                {
                    clock = t.clock_source;
                } else {
                    // "bogus bTerminalLink".
                    self.skipped.bad_descriptor += 1;
                    return None;
                }
            }
        }
        let Some(fmt_off) = cs_interface(blob, alts.extra.clone(), FORMAT_TYPE)
            .next()
            .map(|h| h.offset)
        else {
            self.skipped.bad_descriptor += 1;
            return None;
        };
        let fv = DescView::at(blob, fmt_off);
        let Some(ft) = FormatType::parse(&fv, uac) else {
            self.skipped.bad_descriptor += 1;
            return None;
        };
        if bm_quirk && ft.nr_channels == 1 && ft.subframe_size == 2 {
            return None;
        }
        // parse_uac_endpoint_attributes.
        let cs_endpoint = |r: Range<usize>| {
            DescriptorHeaders::in_range(blob, r)
                .find_kind(DT_CS_ENDPOINT)
                .map(|h| h.offset)
        };
        let csep = cs_endpoint(ep0_extra)
            .or_else(|| {
                if d.num_endpoints >= 2 {
                    ep1_extra.and_then(cs_endpoint)
                } else {
                    None
                }
            })
            .or_else(|| cs_endpoint(alts.extra.clone()));
        let attributes = csep
            .and_then(|o| IsoEndpoint::parse(&DescView::at(blob, o), uac))
            .map_or(0, |e| e.v1_attributes(uac));
        let speed = self.info.speed;
        let mut fp = AudioFormat {
            uac,
            interface: d.interface_number,
            altsetting: d.alternate_setting,
            direction: Direction::of_endpoint(ep.address),
            endpoint: ep.address,
            ep_attr: ep.attributes,
            ep_interval: ep.interval,
            datainterval: datainterval(speed, ep.interval),
            maxpacksize: max_periodic_payload(speed, ep, companion),
            attributes,
            fmt_type: ft.format_type,
            formats: PcmFormats::NONE,
            fmt_bits: 0,
            fmt_sz: 0,
            channels: num_channels,
            channel_config: chconfig,
            frame_size: 0,
            clock,
            rates: RateSet::EMPTY,
            rates_pending: uac == Uac::V2,
            sync: None,
            dsd_raw: false,
        };
        // snd_usb_parse_audio_format.
        match ft.format_type {
            FORMAT_TYPE_I | FORMAT_TYPE_III => {
                if ft.format_type == FORMAT_TYPE_III {
                    fp.formats = TYPE_III_FORMATS;
                } else {
                    let (f, raw) = type_i_formats(
                        uac,
                        asg.formats,
                        ft.subframe_size,
                        ft.bit_resolution,
                        self.info.id,
                    );
                    fp.formats = f;
                    fp.dsd_raw = raw;
                    if f.is_empty() {
                        self.skipped.unsupported_format += 1;
                        return None;
                    }
                }
                fp.fmt_bits = ft.bit_resolution;
                fp.fmt_sz = ft.subframe_size;
                if uac == Uac::V1 {
                    fp.channels = ft.nr_channels;
                }
            }
            FORMAT_TYPE_II => {
                fp.formats = type_ii_formats(asg.formats);
                fp.channels = 1;
                fp.frame_size = ft.samples_per_frame;
            }
            _ => {
                // "format type %d is not supported yet".
                self.skipped.unsupported_format += 1;
                return None;
            }
        }
        if uac == Uac::V1 {
            let Some(mut r) = rates_v1(&fv, ft.rates_offset_v1()) else {
                self.skipped.bad_descriptor += 1;
                return None;
            };
            fixup_rates_v1(&mut r, self.info.id, fp.altsetting, fp.maxpacksize);
            if extigy_rejects(self.info.id, fp.fmt_type, &r) {
                self.skipped.unsupported_format += 1;
                return None;
            }
            fp.rates = r;
        }
        if fp.channels < 1 {
            self.skipped.bad_descriptor += 1;
            return None;
        }
        Some(fp)
    }
}

/// `snd_usb_find_input_terminal_descriptor` /
/// `snd_usb_find_output_terminal_descriptor`: the first valid terminal of
/// `subtype` with this id.
fn find_terminal<B: ByteSource + ?Sized>(
    blob: &B,
    range: &Range<usize>,
    subtype: u8,
    id: u8,
    uac: Uac,
) -> Option<usize> {
    for h in cs_interface(blob, range.clone(), subtype) {
        let p = h.offset;
        let v = DescView::at(blob, p);
        let tid = match subtype {
            ac::INPUT_TERMINAL => InputTerminal::parse(&v, uac).map(|t| t.terminal_id),
            _ => OutputTerminal::parse(&v, uac).map(|t| t.terminal_id),
        };
        if tid == Some(id) {
            return Some(p);
        }
    }
    None
}

/// The raw bLength/bRefresh/bSynchAddress of the endpoint `address` in
/// the altsetting whose endpoints start at `from` (the core's parsed
/// endpoint keeps only the standard fields).
#[must_use]
pub fn raw_endpoint<B: ByteSource + ?Sized>(blob: &B, from: usize, address: u8) -> RawEndpoint {
    DescriptorHeaders::new(blob, from, blob.len())
        .take_while(|h| h.kind != descriptor::INTERFACE)
        .find_map(|h| endpoint_at(blob, &h, address))
        .unwrap_or_default()
}

/// The descriptor at `h`, if it is that of the endpoint `address`.
pub(crate) fn endpoint_at<B: ByteSource + ?Sized>(
    blob: &B,
    h: &DescriptorHeader,
    address: u8,
) -> Option<RawEndpoint> {
    (h.kind == descriptor::ENDPOINT && h.len >= 7 && h.byte(blob, 2) == address).then(|| {
        RawEndpoint {
            length: h.len,
            refresh: h.byte(blob, 7),
            synch_address: h.byte(blob, 8),
        }
    })
}

/// Log what was skipped (Linux prints one line per skipped altsetting).
pub(crate) fn log_skipped<H: hw::Diag + ?Sized>(hal: &H, f: &AudioFunction) {
    let s = f.skipped;
    if s != Skipped::default() {
        log!(
            hal,
            Info,
            "{}: skipped altsettings: {} not streaming, {} uac3, {} bad, {} unsupported, {} over capacity",
            f.control_interface,
            s.not_streaming,
            s.uac3,
            s.bad_descriptor,
            s.unsupported_format,
            s.overflow
        );
    }
}
