//! The VideoControl side of a video function, from a parsed
//! configuration and without touching the device: Linux
//! `uvc_parse_control` (the class descriptors of the VC interface into
//! entities, with `uvc_alloc_new_entity`'s id rules), the optional status
//! endpoint, and `uvc_scan_device` (`uvc_scan_chain` with its forward and
//! backward walks, then `uvc_scan_fallback`): which terminals and units
//! form each video chain.

use core::ops::Range;

use hw::ByteSource;
use usb::config::Configuration;
use usb::wire::ch9::{DescriptorHeaders, EndpointDescriptor, Speed};

use crate::error::{Invalid, Protocol, Result};
use crate::quirks::UvcQuirks;
use crate::wire::vc::{self, Bad, Camera, Descriptor, tt};
use crate::wire::{
    Bitmap, CLASS_VENDOR_SPEC, CLASS_VIDEO, DT_CS_INTERFACE, DescView, Guid, Pins, SC_VIDEOCONTROL,
};

/// Entities a function keeps (Linux has no limit; a camera has 3–8).
pub const MAX_ENTITIES: usize = 16;
/// Video chains a function keeps (one per output terminal).
pub const MAX_CHAINS: usize = 4;

/// `UVC_TERM_OUTPUT`: Linux's id namespace bit for streaming output
/// terminals (and the direction bit of a terminal's type).
pub const TERM_OUTPUT: u16 = 0x8000;
/// `UVC_INVALID_ENTITY_ID`: what a zero or duplicate id becomes.
pub const INVALID_ENTITY_ID: u16 = 0xffff;

/// What an entity is (`UVC_ENTITY_TYPE` with the direction).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EntityKind {
    /// An input terminal of type `UVC_ITT_CAMERA`.
    Camera,
    /// An input terminal of type `UVC_ITT_MEDIA_TRANSPORT_INPUT`.
    MediaTransport,
    /// Any other input terminal (`wTerminalType` kept).
    Input(u16),
    /// An output terminal (`wTerminalType` kept; `UVC_TT_STREAMING` for
    /// the one a capture stream reads).
    Output(u16),
    /// A selector unit.
    Selector,
    /// A processing unit.
    Processing,
    /// An extension unit.
    Extension,
}

impl EntityKind {
    /// `UVC_ENTITY_IS_ITERM`.
    #[must_use]
    pub const fn is_input(self) -> bool {
        matches!(self, Self::Camera | Self::MediaTransport | Self::Input(_))
    }
    /// `UVC_ENTITY_IS_OTERM`.
    #[must_use]
    pub const fn is_output(self) -> bool {
        matches!(self, Self::Output(_))
    }
    /// The terminal type (`UVC_ENTITY_TYPE` of a terminal), 0 for a unit.
    #[must_use]
    pub const fn terminal_type(self) -> u16 {
        match self {
            Self::Camera => tt::ITT_CAMERA,
            Self::MediaTransport => tt::ITT_MEDIA_TRANSPORT_INPUT,
            Self::Input(t) | Self::Output(t) => t,
            _ => 0,
        }
    }
}

/// A terminal or unit (`struct uvc_entity` without the media graph).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Entity {
    /// Linux's entity id: the descriptor's id, with [`TERM_OUTPUT`] for a
    /// streaming output terminal, or [`INVALID_ENTITY_ID`] for a zero or
    /// duplicate id.
    pub id16: u16,
    /// The id requests carry (`UVC_HARDWARE_ENTITY_ID`).
    pub id: u8,
    /// What it is.
    pub kind: EntityKind,
    /// The GUID its controls are keyed on (`entity->guid`).
    pub guid: Guid,
    /// `baSourceID[]` (an input terminal has none, an output terminal one).
    pub sources: Pins,
    /// `bmControls` (camera, media transport, processing, extension).
    pub controls: Bitmap,
    /// The string index naming it (`iTerminal`, `iProcessing`, ...).
    pub name: u8,
    /// Camera terminal specifics.
    pub camera: Option<Camera>,
    /// Processing unit `wMaxMultiplier`.
    pub max_multiplier: u16,
    /// Processing unit `bmVideoStandards`.
    pub video_standards: u8,
    /// Extension unit `bNumControls`.
    pub num_controls: u8,
    /// The chain it belongs to (1-based; 0 for none).
    pub chain: u8,
}

const NO_ENTITY: Entity = Entity {
    id16: 0,
    id: 0,
    kind: EntityKind::Selector,
    guid: [0; 16],
    sources: Pins::EMPTY,
    controls: Bitmap::EMPTY,
    name: 0,
    camera: None,
    max_multiplier: 0,
    video_standards: 0,
    num_controls: 0,
    chain: 0,
};

/// Where the backward walk goes next.
enum Back {
    /// The inputs are reached.
    End,
    /// This entity.
    Next(usize),
}

/// A video chain: the entities between an output terminal and its inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Chain {
    /// Index of the output terminal it was scanned from.
    pub output: u8,
    /// Index of its processing unit (`chain->processing`).
    pub processing: Option<u8>,
    /// Index of its multi-input selector unit (`chain->selector`).
    pub selector: Option<u8>,
    /// Found by `uvc_scan_fallback`.
    pub fallback: bool,
}

/// The status interrupt endpoint (`dev->int_ep`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StatusEndpoint {
    /// The endpoint descriptor.
    pub desc: EndpointDescriptor,
    /// The polling interval `usb_fill_int_urb` is given: `bInterval`, or
    /// for a high-speed device with `STATUS_INTERVAL` and `bInterval > 16`
    /// `fls(bInterval) - 1` (the device gave frames, not an exponent). The
    /// host runs the endpoint at the configured `bInterval`; this is what
    /// Linux would ask for.
    pub interval: u8,
}

/// What the parse refused or dropped, counted (Linux's `uvc_dbg` lines).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Skipped {
    /// Terminals with an invalid type ("has invalid type ..., skipping").
    pub terminals: u16,
    /// Unknown CS_INTERFACE subtypes.
    pub unknown: u16,
    /// Entities with a zero or duplicate id.
    pub bad_ids: u16,
    /// Entities past [`MAX_ENTITIES`].
    pub overflow: u16,
    /// Header interfaces the configuration does not have.
    pub missing_streams: u16,
    /// Output terminals whose chain scan failed.
    pub bad_chains: u16,
}

/// The VideoControl side of a function (`struct uvc_device` minus the
/// V4L2/media plumbing).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VideoFunction {
    /// The VideoControl interface number (`dev->intfnum`).
    pub control_interface: u8,
    /// The header's `bcdUVC`.
    pub header_version: u16,
    /// The version Linux uses (`dev->uvc_version`: the header's, or the
    /// quirk table's override).
    pub uvc_version: u16,
    /// `dwClockFrequency` from the header.
    pub clock_frequency: u32,
    /// The bus speed (the streams' bandwidth arithmetic uses it).
    pub speed: Speed,
    streams: [u8; vc::MAX_STREAMS],
    n_streams: u8,
    entities: [Entity; MAX_ENTITIES],
    n_entities: u8,
    chains: [Chain; MAX_CHAINS],
    n_chains: u8,
    /// The status endpoint, when the interface has one.
    pub status: Option<StatusEndpoint>,
    /// What was skipped.
    pub skipped: Skipped,
}

/// How to parse: the device facts the descriptors do not carry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ParseInfo {
    /// `idVendor` (Logitech's vendor extension units).
    pub vendor: u16,
    /// The bus speed.
    pub speed: Speed,
    /// The device quirks.
    pub quirks: UvcQuirks,
    /// The table's forced `bcdUVC` (0: use the header's).
    pub uvc_version: u16,
}

impl VideoFunction {
    /// Parse the `n`th video function (VideoControl interface, class
    /// video or vendor specific, subclass 1) of `config`: entities, the
    /// streaming interfaces its header lists, the status endpoint, and the
    /// chains. Reads the raw configuration bytes (which must be
    /// [complete](Configuration::raw_complete)); touches nothing.
    pub fn parse<const I: usize, const E: usize, const R: usize>(
        config: &Configuration<I, E, R>,
        info: ParseInfo,
        n: usize,
    ) -> Result<Self> {
        if !config.raw_complete() {
            return Err(Invalid::RawIncomplete.into());
        }
        let blob = config.raw();
        let vc_if = config
            .interfaces()
            .iter()
            .filter(|i| {
                i.desc.alternate_setting == 0
                    && (i.desc.class == CLASS_VIDEO || i.desc.class == CLASS_VENDOR_SPEC)
                    && i.desc.sub_class == SC_VIDEOCONTROL
            })
            .nth(n)
            .ok_or(Protocol::NoVideoControl)?;
        let mut f = Self {
            control_interface: vc_if.desc.interface_number,
            header_version: 0,
            uvc_version: 0,
            clock_frequency: 0,
            speed: info.speed,
            streams: [0; vc::MAX_STREAMS],
            n_streams: 0,
            entities: [NO_ENTITY; MAX_ENTITIES],
            n_entities: 0,
            chains: [Chain::default(); MAX_CHAINS],
            n_chains: 0,
            status: None,
            skipped: Skipped::default(),
        };
        f.parse_control(config, blob, vc_if.extra.clone(), info)?;
        f.uvc_version = if info.uvc_version != 0 {
            info.uvc_version
        } else {
            f.header_version
        };
        // The optional status endpoint (built-in iSights send proprietary
        // data on theirs).
        if vc_if.desc.num_endpoints == 1 && !info.quirks.contains(UvcQuirks::BUILTIN_ISIGHT) {
            let ep = config
                .endpoints_of(f.control_interface, 0)
                .next()
                .map(|e| e.desc);
            if let Some(d) = ep
                && d.is_int_in()
                && d.max_packet_size >= 8
                && d.interval != 0
            {
                f.status = Some(StatusEndpoint {
                    desc: d,
                    interval: status_interval(info.speed, d.interval, info.quirks),
                });
            }
        }
        f.scan_device();
        if f.n_chains == 0 {
            return Err(Protocol::NoChain.into());
        }
        Ok(f)
    }

    /// `uvc_parse_control` over the VC interface's class bytes.
    fn parse_control<B: ByteSource + ?Sized, const I: usize, const E: usize, const R: usize>(
        &mut self,
        config: &Configuration<I, E, R>,
        blob: &B,
        range: Range<usize>,
        info: ParseInfo,
    ) -> Result<()> {
        let mut off = range.start;
        while range.end.saturating_sub(off) > 2 {
            let len = usize::from(blob.u8_at(off));
            if range.end - off < len || len < 3 {
                return Err(Protocol::BadControlDescriptor(0).into());
            }
            let d = DescView::at(blob, off);
            // uvc_parse_vendor_control (Logitech extension units).
            if info.vendor == 0x046d
                && let Some(x) = vc::ExtensionUnit::parse_logitech(&d)
            {
                self.add(Descriptor::Extension(x));
                off += len;
                continue;
            }
            if d.u8_at(1) == DT_CS_INTERFACE {
                match vc::parse(&d, self.header_version) {
                    Ok(Some(Descriptor::Header(h))) => {
                        self.header_version = h.uvc_version;
                        self.clock_frequency = h.clock_frequency;
                        for &i in h.interfaces() {
                            if config.interface(i, 0).is_none() {
                                self.skipped.missing_streams += 1;
                            } else if usize::from(self.n_streams) < vc::MAX_STREAMS
                                && !self.streaming_interfaces().contains(&i)
                            {
                                self.streams[usize::from(self.n_streams)] = i;
                                self.n_streams += 1;
                            }
                        }
                    }
                    Ok(Some(e)) => self.add(e),
                    Ok(None) => {
                        if matches!(d.u8_at(2), vc::INPUT_TERMINAL | vc::OUTPUT_TERMINAL) {
                            self.skipped.terminals += 1;
                        } else {
                            self.skipped.unknown += 1;
                        }
                    }
                    Err(Bad(s)) => return Err(Protocol::BadControlDescriptor(s).into()),
                }
            }
            off += len;
        }
        Ok(())
    }

    /// `uvc_alloc_new_entity` + the per-type fill of
    /// `uvc_parse_standard_control`.
    fn add(&mut self, d: Descriptor) {
        let guid = vc::entity_guid(&d);
        let mut e = Entity { guid, ..NO_ENTITY };
        let raw_id = match d {
            Descriptor::Header(_) => return,
            Descriptor::InputTerminal(t) => {
                e.kind = match t.kind {
                    tt::ITT_CAMERA => EntityKind::Camera,
                    tt::ITT_MEDIA_TRANSPORT_INPUT => EntityKind::MediaTransport,
                    k => EntityKind::Input(k),
                };
                e.sources = Pins::default();
                e.controls = t.controls;
                e.camera = t.camera;
                e.name = t.name;
                u16::from(t.id)
            }
            Descriptor::OutputTerminal(t) => {
                e.kind = EntityKind::Output(t.kind);
                e.sources = Pins::one(t.source);
                e.name = t.name;
                // Streaming output terminals get their own id namespace
                // (Grandstream GUV3100 id collisions).
                if t.kind & tt::STREAMING != 0 {
                    u16::from(t.id) | TERM_OUTPUT
                } else {
                    u16::from(t.id)
                }
            }
            Descriptor::Selector(s) => {
                e.kind = EntityKind::Selector;
                e.sources = s.sources;
                e.name = s.name;
                u16::from(s.id)
            }
            Descriptor::Processing(p) => {
                e.kind = EntityKind::Processing;
                e.sources = Pins::one(p.source);
                e.controls = p.controls;
                e.max_multiplier = p.max_multiplier;
                e.video_standards = p.video_standards;
                e.name = p.name;
                u16::from(p.id)
            }
            Descriptor::Extension(x) => {
                e.kind = EntityKind::Extension;
                e.sources = x.sources;
                e.controls = x.controls;
                e.num_controls = x.num_controls;
                e.name = x.name;
                u16::from(x.id)
            }
        };
        // Per UVC 1.1+ 3.7.2 an id is non-zero and unique.
        let mut id = if raw_id == 0 {
            self.skipped.bad_ids += 1;
            INVALID_ENTITY_ID
        } else {
            raw_id
        };
        if self.by_id(id).is_some() {
            self.skipped.bad_ids += 1;
            id = INVALID_ENTITY_ID;
        }
        e.id16 = id;
        e.id = id as u8;
        if usize::from(self.n_entities) < MAX_ENTITIES {
            self.entities[usize::from(self.n_entities)] = e;
            self.n_entities += 1;
        } else {
            self.skipped.overflow += 1;
        }
    }

    /// `uvc_entity_by_id`.
    fn by_id(&self, id: u16) -> Option<usize> {
        if id == INVALID_ENTITY_ID {
            return None;
        }
        self.entities().iter().position(|e| e.id16 == id)
    }

    /// `uvc_scan_device`.
    fn scan_device(&mut self) {
        for i in 0..usize::from(self.n_entities) {
            let e = self.entities[i];
            if !e.kind.is_output() || e.chain != 0 || usize::from(self.n_chains) >= MAX_CHAINS {
                continue;
            }
            let no = self.n_chains + 1;
            let saved = self.entities;
            let mut chain = Chain {
                output: i as u8,
                ..Chain::default()
            };
            if self.scan_chain(no, &mut chain, i).is_some() {
                self.chains[usize::from(self.n_chains)] = chain;
                self.n_chains += 1;
            } else {
                // A failed chain leaves no entity claimed.
                self.entities = saved;
                self.skipped.bad_chains += 1;
            }
        }
        if self.n_chains == 0 {
            self.scan_fallback();
        }
    }

    /// `uvc_scan_chain_entity`: `None` refuses the chain.
    fn scan_entity(&mut self, no: u8, chain: &mut Chain, i: usize) -> Option<()> {
        let e = self.entities[i];
        match e.kind {
            EntityKind::Extension if e.sources.declared() != 1 => return None,
            EntityKind::Extension | EntityKind::Camera | EntityKind::MediaTransport => {}
            EntityKind::Processing => {
                if chain.processing.is_some() {
                    return None;
                }
                chain.processing = Some(i as u8);
            }
            EntityKind::Selector => {
                if e.sources.declared() != 1 {
                    if chain.selector.is_some() {
                        return None;
                    }
                    chain.selector = Some(i as u8);
                }
            }
            EntityKind::Input(t) | EntityKind::Output(t) => {
                if !matches!(
                    t,
                    tt::ITT_VENDOR_SPECIFIC
                        | tt::OTT_VENDOR_SPECIFIC
                        | tt::OTT_DISPLAY
                        | tt::OTT_MEDIA_TRANSPORT_OUTPUT
                        | tt::STREAMING
                ) {
                    return None;
                }
            }
        }
        self.entities[i].chain = no;
        Some(())
    }

    /// `uvc_scan_chain`.
    fn scan_chain(&mut self, no: u8, chain: &mut Chain, term: usize) -> Option<()> {
        let mut entity = Some(term);
        let mut prev: Option<usize> = None;
        // Each step claims an entity, so the walk ends within the table.
        for _ in 0..=MAX_ENTITIES {
            let Some(i) = entity else {
                return Some(());
            };
            if self.entities[i].chain != 0 {
                return None;
            }
            self.scan_entity(no, chain, i)?;
            self.scan_forward(no, i, prev)?;
            prev = Some(i);
            entity = match self.scan_backward(no, chain, i)? {
                Back::End => None,
                Back::Next(k) => Some(k),
            };
        }
        None
    }

    /// `uvc_scan_chain_forward`: add the extension units and output
    /// terminals fed by entity `i` (other than `prev`).
    fn scan_forward(&mut self, no: u8, i: usize, prev: Option<usize>) -> Option<()> {
        let id = self.entities[i].id16;
        for k in 0..usize::from(self.n_entities) {
            let fwd = self.entities[k];
            if Some(k) == prev || !fwd.sources.ids().iter().any(|&s| u16::from(s) == id) {
                continue;
            }
            if fwd.chain != 0 {
                return None;
            }
            match fwd.kind {
                EntityKind::Extension => {
                    if fwd.sources.declared() != 1 {
                        return None;
                    }
                    // An extension unit fed by an output terminal is
                    // re-linked to the terminal's source.
                    if self.entities[i].kind.is_output() {
                        let src = self.entities[i].sources.first();
                        if self.by_id(u16::from(src)).is_none() {
                            continue;
                        }
                        self.entities[k].sources.set_first(src);
                    }
                    self.entities[k].chain = no;
                }
                EntityKind::Output(
                    tt::OTT_VENDOR_SPECIFIC
                    | tt::OTT_DISPLAY
                    | tt::OTT_MEDIA_TRANSPORT_OUTPUT
                    | tt::STREAMING,
                ) => {
                    if self.entities[i].kind.is_output() {
                        continue;
                    }
                    self.entities[k].chain = no;
                }
                EntityKind::Input(tt::STREAMING) => return None,
                _ => {}
            }
        }
        Some(())
    }

    /// `uvc_scan_chain_backward`: the next entity towards the inputs
    /// (`None` refuses the chain).
    fn scan_backward(&mut self, no: u8, chain: &mut Chain, i: usize) -> Option<Back> {
        let e = self.entities[i];
        let id: u16 = match e.kind {
            EntityKind::Extension | EntityKind::Processing => u16::from(e.sources.first()),
            EntityKind::Selector if e.sources.declared() == 1 => u16::from(e.sources.first()),
            EntityKind::Selector => {
                chain.selector = Some(i as u8);
                for &s in e.sources.ids() {
                    let t = self.by_id(u16::from(s))?;
                    if !self.entities[t].kind.is_input() || self.entities[t].chain != 0 {
                        return None;
                    }
                    self.entities[t].chain = no;
                    self.scan_forward(no, t, Some(i))?;
                }
                0
            }
            k if k.is_output() => u16::from(e.sources.first()),
            _ => 0,
        };
        if id == 0 {
            return Some(Back::End);
        }
        Some(Back::Next(self.by_id(id)?))
    }

    /// `uvc_scan_fallback`: exactly one input and one output terminal;
    /// chain every processing and two-pad extension unit between them in
    /// descriptor order.
    fn scan_fallback(&mut self) {
        let ins: usize = self.entities().iter().filter(|e| e.kind.is_input()).count();
        let outs: usize = self
            .entities()
            .iter()
            .filter(|e| e.kind.is_output())
            .count();
        if ins != 1 || outs != 1 {
            return;
        }
        let saved = self.entities;
        let no = 1;
        let iterm = self.entities().iter().position(|e| e.kind.is_input());
        let oterm = self.entities().iter().position(|e| e.kind.is_output());
        let (Some(iterm), Some(oterm)) = (iterm, oterm) else {
            return;
        };
        let mut chain = Chain {
            output: oterm as u8,
            fallback: true,
            ..Chain::default()
        };
        let ok = (|| {
            self.scan_entity(no, &mut chain, oterm)?;
            let mut prev = oterm;
            for k in (0..usize::from(self.n_entities)).rev() {
                let e = self.entities[k];
                // num_pads == 2: one input pin.
                let two_pads = e.sources.declared() == 1;
                if !matches!(e.kind, EntityKind::Processing | EntityKind::Extension) || !two_pads {
                    continue;
                }
                self.scan_entity(no, &mut chain, k)?;
                self.entities[prev].sources.set_first(e.id);
                prev = k;
            }
            self.scan_entity(no, &mut chain, iterm)?;
            let iid = self.entities[iterm].id;
            self.entities[prev].sources.set_first(iid);
            Some(())
        })();
        if ok.is_some() {
            self.chains[0] = chain;
            self.n_chains = 1;
        } else {
            self.entities = saved;
        }
    }

    /// The entities, in descriptor order.
    #[must_use]
    pub fn entities(&self) -> &[Entity] {
        &self.entities[..usize::from(self.n_entities)]
    }
    /// The entities in a chain.
    pub fn chain_entities(&self) -> impl Iterator<Item = &Entity> + '_ {
        self.entities().iter().filter(|e| e.chain != 0)
    }
    /// The chains.
    #[must_use]
    pub fn chains(&self) -> &[Chain] {
        &self.chains[..usize::from(self.n_chains)]
    }
    /// The streaming interfaces the header lists and the configuration has.
    #[must_use]
    pub fn streaming_interfaces(&self) -> &[u8] {
        &self.streams[..usize::from(self.n_streams)]
    }
    /// The entity with request id `id`.
    #[must_use]
    pub fn entity(&self, id: u8) -> Option<&Entity> {
        self.entities()
            .iter()
            .find(|e| e.id == id && e.id16 != INVALID_ENTITY_ID)
    }
    /// The chain whose streaming output terminal a streaming interface's
    /// `bTerminalLink` names (`uvc_stream_for_terminal`, reversed).
    #[must_use]
    pub fn chain_for_terminal(&self, terminal_link: u8) -> Option<&Chain> {
        self.chains().iter().find(|c| {
            let t = self.entities[usize::from(c.output)];
            t.id == terminal_link && t.kind == EntityKind::Output(tt::STREAMING)
        })
    }
}

/// `uvc_status_init`'s interval: a high-speed device with
/// `STATUS_INTERVAL` that gave `bInterval > 16` meant frames, so Linux
/// uses `fls(bInterval) - 1`.
#[must_use]
pub const fn status_interval(speed: Speed, b_interval: u8, quirks: UvcQuirks) -> u8 {
    if b_interval > 16
        && matches!(speed, Speed::High)
        && quirks.contains(UvcQuirks::STATUS_INTERVAL)
    {
        (8 - b_interval.leading_zeros()) as u8 - 1
    } else {
        b_interval
    }
}

/// The class-specific interrupt endpoint's `wMaxTransferSize`, if the
/// status endpoint has one in its extra bytes.
#[must_use]
pub fn status_max_transfer<const I: usize, const E: usize, const R: usize>(
    config: &Configuration<I, E, R>,
    control_interface: u8,
) -> Option<u16> {
    let ep = config.endpoints_of(control_interface, 0).next()?;
    let blob = config.raw();
    DescriptorHeaders::in_range(blob, ep.extra.clone())
        .find_map(|h| vc::interrupt_endpoint(&DescView::at(blob, h.offset)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn status_interval_quirk() {
        assert_eq!(
            status_interval(Speed::High, 32, UvcQuirks::STATUS_INTERVAL),
            5
        );
        assert_eq!(
            status_interval(Speed::High, 16, UvcQuirks::STATUS_INTERVAL),
            16
        );
        assert_eq!(status_interval(Speed::High, 32, UvcQuirks::NONE), 32);
        assert_eq!(
            status_interval(Speed::Full, 32, UvcQuirks::STATUS_INTERVAL),
            32
        );
    }
}
