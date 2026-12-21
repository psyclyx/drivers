//! AudioStreaming metadata for DSP offload. The USB audio class host
//! selects an altsetting, programs its clock and returns its descriptor
//! span. This module checks the handoff and packs the QMI fields.
//! linux: sound/usb/usb_audio_qmi_svc.c prepare_qmi_response.
use crate::{Direction, Error, Invalid, Request, Result, Speed, Unsupported, error::wire};
use usb::config::Configuration;
use usb::wire::ch9::{DescriptorIter, EndpointDescriptor, InterfaceDescriptor, TransferKind};

const INTF: Error = Error::Invalid(Invalid::Interface);
const EP: Error = Error::Invalid(Invalid::Endpoint);
const PCM: Error = Error::Invalid(Invalid::Pcm);
const VERSION: Error = Error::Unsupported(Unsupported::Version);

/// Seven or nine byte isochronous endpoint. Retain bRefresh and
/// bSynchAddress for audio endpoints.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Endpoint {
    /// USB Chapter 9 descriptor.
    pub descriptor: EndpointDescriptor,
    /// Audio extension, if present.
    pub audio: Option<[u8; 2]>,
}
impl Endpoint {
    /// Parse one endpoint and check isochronous geometry.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        let descriptor = EndpointDescriptor::parse(bytes).ok_or(EP)?;
        let audio = match bytes {
            [7, _, _, _, _, _, _] => None,
            &[9, _, _, _, _, _, _, refresh, synch] => Some([refresh, synch]),
            _ => return Err(EP),
        };
        let ep = Self { descriptor, audio };
        ep.check()?;
        Ok(ep)
    }
    fn check(self) -> Result<()> {
        let descriptor = self.descriptor;
        if descriptor.number() == 0
            || descriptor.address & 0x70 != 0
            || descriptor.kind() != TransferKind::Isochronous
            || !(1..=1024).contains(&descriptor.maxp())
            || descriptor.maxp_mult() > 3
            || descriptor.max_packet_size & 0xe000 != 0
            || !(1..=16).contains(&descriptor.interval)
        {
            return Err(EP);
        }
        Ok(())
    }
    /// Nine-byte service field. Preserve the original bLength and
    /// zero-pad the seven-byte form.
    pub fn encode(self) -> [u8; 9] {
        let mut b = [0; 9];
        b[..7].copy_from_slice(&self.descriptor.to_bytes());
        if let Some(extra) = self.audio {
            b[0] = 9;
            b[7..].copy_from_slice(&extra);
        }
        b
    }
}
/// Width and channel count inferred for USB Audio 3 Basic Audio
/// Device Definition endpoints. linux: include/linux/usb/audio-v3.h.
pub const fn basic(packet: u16) -> Option<(u8, u8)> {
    match packet {
        0x60 | 0x62 => Some((2, 1)),
        0xc0 | 0xc4 => Some((2, 2)),
        0x90 | 0x93 => Some((3, 1)),
        0x120 | 0x126 => Some((3, 2)),
        _ => None,
    }
}
fn cs(bytes: &[u8], sub: u8, min: usize) -> Result<&[u8]> {
    let mut found = None;
    let mut seen = 0;
    for (ty, b) in DescriptorIter::new(bytes) {
        seen += b.len();
        if ty == 0x24 && b.get(2) == Some(&sub) {
            if b.len() < min || found.is_some() {
                return Err(INTF);
            }
            found = Some(b);
        }
    }
    if seen != bytes.len() {
        return Err(INTF);
    }
    found.ok_or(INTF)
}
fn endpoint(alt: &[u8], address: u8) -> Result<Endpoint> {
    let mut ep = None;
    for (ty, b) in DescriptorIter::new(alt) {
        if ty == 5 && b.get(2) == Some(&address) {
            if ep.is_some() {
                return Err(EP);
            }
            ep = Some(Endpoint::parse(b)?);
        }
    }
    ep.ok_or(EP)
}

/// Largest nominal PCM data packet in bytes, rounded up to a whole frame.
/// The endpoint can need extra room for clock drift. `interval` is the
/// USB descriptor's bInterval, one greater than the service exponent.
pub const fn nominal_payload(
    speed: Speed,
    interval: u8,
    rate: u32,
    channels: u8,
    subslot: u8,
) -> Result<u32> {
    let periods = match speed {
        Speed::Low => return Err(Error::Unsupported(Unsupported::Speed)),
        Speed::Full => 1000,
        _ => 8000,
    };
    if interval == 0 || interval > 16 {
        return Err(EP);
    }
    if channels == 0 || subslot == 0 || subslot > 4 || rate == 0 {
        return Err(PCM);
    }
    let frames = ((rate as u64) << (interval - 1)).div_ceil(periods);
    let bytes = frames * channels as u64 * subslot as u64;
    if bytes > u32::MAX as u64 {
        return Err(PCM);
    }
    Ok(bytes as u32)
}

fn span(raw: &[u8], number: u8, alt: u8) -> Result<&[u8]> {
    let mut offset = 0;
    let mut begin = None;
    let mut end = None;
    for (kind, bytes) in DescriptorIter::new(raw) {
        if matches!(kind, 4 | 11) && begin.is_some() && end.is_none() {
            end = Some(offset);
        }
        if kind == 4 && bytes.get(2..4) == Some(&[number, alt]) {
            if begin.is_some() {
                return Err(INTF);
            }
            begin = Some(offset);
        }
        offset += bytes.len();
    }
    if offset != raw.len() {
        return Err(INTF);
    }
    Ok(&raw[begin.ok_or(INTF)?..end.unwrap_or(offset)])
}

/// Validated AudioStreaming handoff metadata.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Descriptors {
    /// Operational interface.
    pub interface: InterfaceDescriptor,
    /// Data endpoint.
    pub data: Endpoint,
    /// Explicit synchronization endpoint.
    pub feedback: Option<Endpoint>,
    /// Audio control bcdADC for UAC1 and UAC2.
    pub revision: Option<u16>,
    /// UAC1 data path delay.
    pub delay: Option<u8>,
    /// Bytes per sample.
    pub subslot: u8,
    /// Logical channels.
    pub channels: u8,
    /// Valid bits per sample.
    pub bits: u8,
}

impl Descriptors {
    /// Use the USB core's complete configuration for the interface and
    /// altsetting opened by the class driver. The data and optional explicit
    /// feedback addresses must name endpoints in that same altsetting.
    /// Reject mismatches with the actual operational descriptors and
    /// associations spanning separate audio functions. Keep the class
    /// driver's clock and PCM format checks in effect.
    pub fn from_configuration<const I: usize, const E: usize, const R: usize>(
        config: &Configuration<I, E, R>,
        control: u8,
        stream: u8,
        alt: u8,
        data: u8,
        feedback: Option<u8>,
    ) -> Result<Self> {
        if !config.raw_complete() || config.overflow != 0 {
            return Err(INTF);
        }
        let ac = config.interface(control, 0).ok_or(INTF)?;
        let selected = config.interface(stream, alt).ok_or(INTF)?;
        if ac.desc.class != 1
            || ac.desc.sub_class != 1
            || ac.desc.protocol != selected.desc.protocol
        {
            return Err(INTF);
        }
        let mut subclass = None;
        for association in config.iads() {
            let belongs = |n: u8| {
                n.checked_sub(association.first_interface)
                    .is_some_and(|i| i < association.interface_count)
            };
            match (belongs(control), belongs(stream)) {
                (false, false) => (),
                (true, true) if association.function_class == 1 && subclass.is_none() => {
                    subclass = Some(association.function_sub_class);
                }
                _ => return Err(INTF),
            }
        }
        let raw = config.raw();
        let control_span = span(raw, control, 0)?;
        let control_descriptors = raw.get(ac.extra.clone()).ok_or(INTF)?;
        if !control_span
            .get(9..)
            .is_some_and(|s| s.starts_with(control_descriptors))
        {
            return Err(INTF);
        }
        if ac.desc.protocol == 0 {
            let hdr = cs(control_descriptors, 1, 8)?;
            if !hdr
                .get(8..8 + usize::from(hdr[7]))
                .is_some_and(|c| c.contains(&stream))
            {
                return Err(INTF);
            }
        }
        let d = Self::parse(
            control_descriptors,
            span(raw, stream, alt)?,
            data,
            feedback,
            subclass,
        )?;
        if d.interface != selected.desc || selected.endpoints != 1 + u8::from(feedback.is_some()) {
            return Err(INTF);
        }
        for ep in [Some(d.data), d.feedback].into_iter().flatten() {
            if !config
                .endpoints_of(stream, alt)
                .any(|e| e.desc == ep.descriptor)
            {
                return Err(EP);
            }
        }
        Ok(d)
    }

    /// Extract one operational altsetting. Supply the control
    /// interface's class-specific descriptor span and a single complete
    /// streaming span beginning with the standard interface descriptor.
    /// Supply the function association subclass for UAC3 BADD.
    pub fn parse(
        control: &[u8],
        alt: &[u8],
        data: u8,
        feedback: Option<u8>,
        subclass: Option<u8>,
    ) -> Result<Self> {
        let interface = InterfaceDescriptor::parse(alt).ok_or(INTF)?;
        if alt[0] != 9
            || interface.class != 1
            || interface.sub_class != 2
            || interface.num_endpoints != 1 + u8::from(feedback.is_some())
        {
            return Err(INTF);
        }
        let mut seen = 0usize;
        let mut endpoints = 0usize;
        for (ty, b) in DescriptorIter::new(alt) {
            if ty == 4 && seen > 0 {
                return Err(INTF);
            }
            if ty == 5 {
                endpoints += 1;
            }
            seen += b.len();
        }
        if seen != alt.len() || endpoints != usize::from(interface.num_endpoints) {
            return Err(INTF);
        }
        let data = endpoint(alt, data)?;
        let feedback = feedback.map(|n| endpoint(alt, n)).transpose()?;
        if feedback.is_none() && data.audio.is_some_and(|[_, addr]| addr != 0) {
            return Err(EP);
        }
        if let Some(fb) = feedback {
            if fb.descriptor.is_in() == data.descriptor.is_in() {
                return Err(EP);
            }
            if let Some([_, addr]) = data.audio
                && addr != 0
                && addr & 15 != fb.descriptor.number()
            {
                return Err(EP);
            }
        }
        let (revision, delay, subslot, channels, bits) = match interface.protocol {
            0 => {
                let ac = cs(control, 1, 8)?;
                let general = cs(alt, 1, 7)?;
                let format = cs(alt, 2, 8)?;
                let rates = if format[7] == 0 {
                    2
                } else {
                    usize::from(format[7])
                };
                if format[3] != 1 || format.len() < 8 + 3 * rates {
                    return Err(INTF);
                }
                (
                    Some(u16::from_le_bytes([ac[3], ac[4]])),
                    Some(general[4]),
                    format[5],
                    format[4],
                    format[6],
                )
            }
            0x20 => {
                let ac = cs(control, 1, 9)?;
                let general = cs(alt, 1, 16)?;
                let format = cs(alt, 2, 6)?;
                if format[3] != 1 || general[5] != 1 {
                    return Err(INTF);
                }
                (
                    Some(u16::from_le_bytes([ac[3], ac[4]])),
                    None,
                    format[4],
                    general[10],
                    format[5],
                )
            }
            0x30 if matches!(subclass, Some(0x20..=0x26)) => {
                let (width, n) = basic(data.descriptor.max_packet_size).ok_or(EP)?;
                (None, None, width, n, width * 8)
            }
            _ => return Err(VERSION),
        };
        if channels == 0 || !(1..=4).contains(&subslot) || bits == 0 || bits > 8 * subslot {
            return Err(PCM);
        }
        Ok(Self {
            interface,
            data,
            feedback,
            revision,
            delay,
            subslot,
            channels,
            bits,
        })
    }
    /// Check a selected stream against the requested USB direction,
    /// sample size and service interval. The host verifies actual rate
    /// and clock support while opening the USB interface. At SuperSpeed
    /// it also checks the companion descriptor's bytes per interval.
    pub fn check(self, request: Request, speed: Speed) -> Result<()> {
        if speed == Speed::Low {
            return Err(Error::Unsupported(Unsupported::Speed));
        }
        if self.interface.class != 1
            || self.interface.sub_class != 2
            || self.interface.num_endpoints != 1 + u8::from(self.feedback.is_some())
        {
            return Err(INTF);
        }
        if self
            .feedback
            .is_some_and(|ep| ep.descriptor.is_in() == self.data.descriptor.is_in())
        {
            return Err(EP);
        }
        for ep in [Some(self.data), self.feedback].into_iter().flatten() {
            let desc = ep.descriptor;
            ep.check()?;
            if (speed != Speed::High && desc.maxp_mult() != 1)
                || (speed == Speed::Full && desc.maxp() > 1023)
            {
                return Err(EP);
            }
        }
        let d = self.data.descriptor;
        if d.is_in() != (request.token.direction == Direction::Capture) {
            return Err(EP);
        }
        if self.channels == 0
            || self.bits == 0
            || self.bits > request.format.bits()
            || u32::from(self.channels) != request.channels
            || self.subslot != request.format.width()
        {
            return Err(PCM);
        }
        // BADD has a fixed clock (linux: sound/usb/clock.c).
        if self.interface.protocol == 0x30 && request.rate_hz != 48_000 {
            return Err(PCM);
        }
        let payload = nominal_payload(
            speed,
            d.interval,
            request.rate_hz,
            self.channels,
            self.subslot,
        )?;
        if !speed.is_superspeed() && payload > u32::from(d.maxp()) * u32::from(d.maxp_mult()) {
            return Err(EP);
        }
        if let Some(n) = request.interval(speed)?
            && n + 1 != d.interval
        {
            return Err(Error::Invalid(Invalid::Interval));
        }
        Ok(())
    }
    pub(crate) fn emit(self, b: &mut qmi::Builder<'_>) -> Result<()> {
        b.bytes(0x14, &self.interface.to_bytes()).map_err(wire)?;
        b.bytes(0x15, &self.data.encode()).map_err(wire)?;
        if let Some(ep) = self.feedback {
            b.bytes(0x16, &ep.encode()).map_err(wire)?;
        }
        if let Some(v) = self.revision {
            b.u16(0x17, v).map_err(wire)?;
        }
        if let Some(n) = self.delay {
            b.u8(0x18, n).map_err(wire)?;
        }
        b.u8(0x19, self.subslot).map_err(wire)
    }
}
