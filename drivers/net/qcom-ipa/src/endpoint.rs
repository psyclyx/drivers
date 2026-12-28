//! IPA 4.11 and 5.5 endpoint parameters. Transmit means toward IPA. Receive
//! means away from IPA, including DMA and peripheral consumers.
//! linux: ipa_endpoint_program, ipa_endpoint_init_hdr,
//! ipa_endpoint_init_aggr and ipa_endpoint_init_hol_block_en.
use crate::{
    Invalid, Result,
    regs::{self, Aggr, Extension},
    row::{Row, Version},
};
use hw::{Mmio, Reg};
use ipa::status::Format;
/// Field written into a received header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Length {
    /// Six-bit padding at the specified byte.
    Padding(u8),
    /// Total length at the specified byte.
    Total(u8),
}

hw::flags! {
    /// Header control.
    pub struct HeaderFlags(u8) {
        /// Multi-byte fields are big-endian.
        BIG = 0, "HDR_ENDIANNESS";
        /// Packet length includes padding.
        COUNT_PAD = 1, "HDR_PAYLOAD_LEN_INC_PADDING";
        /// Length includes deaggregation header.
        DEAGG = 2, "HDR_LEN_INC_DEAGG_HDR";
    }
}

/// Header processing in byte units.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Header size.
    pub length: u8,
    /// Metadata offset.
    pub metadata: Option<u8>,
    /// Packet length offset.
    pub packet: Option<u8>,
    /// Additional constant length.
    pub constant: u8,
    /// Padding or total length field.
    pub size: Option<Length>,
    /// Logarithm base two of alignment.
    pub alignment: u8,
    /// Header processing options.
    pub flags: HeaderFlags,
}

impl Header {
    /// No header or alignment padding.
    pub const NONE: Self = Self {
        length: 0,
        metadata: None,
        packet: None,
        constant: 0,
        size: None,
        alignment: 0,
        flags: HeaderFlags::NONE,
    };
    /// QMAP base header with optional V5 checksum extension.
    pub fn qmap(transmit: bool, checksum: bool) -> Self {
        let mut h = Self {
            length: if checksum { 8 } else { 4 },
            metadata: Some(0),
            flags: HeaderFlags::BIG,
            ..Self::NONE
        };
        if !transmit {
            h.metadata = Some(1);
            h.packet = Some(2);
            h.size = Some(Length::Padding(0));
            h.flags |= HeaderFlags::COUNT_PAD;
        }
        h
    }
    /// ENDP_INIT_HDR and ENDP_INIT_HDR_EXT. Offset high bits are split.
    pub fn words(self) -> Result<[u32; 2]> {
        let meta = u32::from(self.metadata.unwrap_or_default());
        let packet = u32::from(self.packet.unwrap_or_default());
        let length = u32::from(self.length);
        let constant = u32::from(self.constant);
        let size = u32::from(match self.size {
            None => 0,
            Some(Length::Padding(n) | Length::Total(n)) => n,
        });
        if self.alignment > 15
            || self.metadata.is_some() && meta >= length
            || self.packet.is_some() && packet + 2 > length
            || self.size.is_some()
                && size
                    + if matches!(self.size, Some(Length::Total(_))) {
                        2
                    } else {
                        1
                    }
                    > length
        {
            return Err(Invalid::Header.into());
        }
        let main = regs::Header(0)
            .with(regs::Header::LENGTH, length & 63)
            .with(regs::Header::META, u32::from(self.metadata.is_some()))
            .with(regs::Header::META_OFFSET, meta & 63)
            .with(regs::Header::ADDITIONAL, constant & 63)
            .with(regs::Header::SIZE, u32::from(self.packet.is_some()))
            .with(regs::Header::SIZE_OFFSET, packet & 63)
            .with(
                regs::Header::DEAGG,
                u32::from(self.flags.contains(HeaderFlags::DEAGG)),
            )
            .with(regs::Header::HIGH, length >> 6)
            .with(regs::Header::META_HIGH, meta >> 6);
        let ext = Extension(0)
            .with(
                Extension::BIG,
                u32::from(self.flags.contains(HeaderFlags::BIG)),
            )
            .with(Extension::VALID, u32::from(self.size.is_some()))
            .with(
                Extension::LENGTH,
                u32::from(matches!(self.size, Some(Length::Total(_)))),
            )
            .with(
                Extension::INCLUDE,
                u32::from(self.flags.contains(HeaderFlags::COUNT_PAD)),
            )
            .with(Extension::OFFSET, size & 63)
            .with(Extension::ALIGN, u32::from(self.alignment))
            .with(Extension::HIGH, size >> 6)
            .with(Extension::SIZE_HIGH, packet >> 6)
            .with(Extension::ADDITIONAL_HIGH, constant >> 6);
        Ok([main.0, ext.0])
    }
}
/// IPA aggregation types.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Framing {
    /// MBIM 16.
    Mbim = 0,
    /// HDLC.
    Hdlc = 1,
    /// TLP.
    Tlp = 2,
    /// RNDIS.
    Rndis = 3,
    /// Generic aggregation.
    Generic = 4,
    /// Hardware coalescing.
    Coalescing = 5,
    /// QMAP.
    Qmap = 6,
}

/// Encode IPA 4.11 Qtime using 100 microsecond and one millisecond
/// generators, rounding to the nearest positive tick. Zero disables timeout.
pub const fn timer(microseconds: u32) -> Option<(u8, bool)> {
    if microseconds == 0 {
        return Some((0, false));
    }
    if microseconds >= 31500 {
        return None;
    }
    let ticks = (microseconds + 50) / 100;
    if ticks == 0 {
        Some((1, false))
    } else if ticks < 32 {
        Some((ticks as u8, false))
    } else {
        Some((((microseconds + 500) / 1000) as u8, true))
    }
}
/// Receive aggregation policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Aggregation {
    /// Container format.
    pub format: Framing,
    /// Maximum aggregate in KiB.
    pub kilobytes: u8,
    /// Timeout in microseconds.
    pub timeout: u32,
    /// Frame count limit.
    pub packets: u8,
    /// Close on end-of-frame.
    pub eof: bool,
    /// Stop before crossing the limit.
    pub hard: bool,
    /// Maximum final record after crossing a soft byte limit. Zero for a hard limit.
    pub spill: u16,
}

impl Aggregation {
    /// Compute the largest safe KiB limit. For a soft limit reserve the
    /// maximum final record including metadata and alignment.
    pub fn receive(capacity: u16, last: Option<u16>, timeout: u32) -> Result<Self> {
        let reserve = last.unwrap_or_default();
        let kb = capacity.checked_sub(reserve).ok_or(Invalid::Aggregation)? / 1024;
        if kb == 0 || last == Some(0) {
            return Err(Invalid::Aggregation.into());
        }
        let a = Self {
            format: Framing::Generic,
            kilobytes: kb as u8,
            timeout,
            packets: 0,
            eof: false,
            hard: last.is_none(),
            spill: reserve,
        };
        a.word()?;
        Ok(a)
    }
    /// Minimum posted capacity including any permitted overrun.
    pub const fn capacity(self) -> Option<u16> {
        if self.kilobytes == 0 || self.kilobytes > 63 || self.hard != (self.spill == 0) {
            return None;
        }
        ((self.kilobytes as u16) * 1024).checked_add(self.spill)
    }
    /// ENDP_INIT_AGGR for a consumer.
    pub fn word(self) -> Result<u32> {
        let (ticks, pulse) = timer(self.timeout).ok_or(Invalid::Timer)?;
        if self.capacity().is_none() || self.packets > 63 {
            return Err(Invalid::Aggregation.into());
        }
        Ok(Aggr(0)
            .with(Aggr::ENABLE, 1)
            .with(Aggr::TYPE, self.format as u32)
            .with(Aggr::LIMIT, u32::from(self.kilobytes))
            .with(Aggr::TICKS, u32::from(ticks))
            .with(Aggr::PACKETS, u32::from(self.packets))
            .with(Aggr::EOF, u32::from(self.eof))
            .with(Aggr::HARD, u32::from(self.hard))
            .with(Aggr::PULSE, u32::from(pulse))
            .0)
    }
}
/// Transmit container processing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Deaggregation {
    /// Container format.
    pub format: Framing,
    /// Header bytes.
    pub bytes: u8,
    /// Enable system pipe error detection.
    pub errors: bool,
    /// Packet offset field.
    pub location: Option<u8>,
    /// Suppress undersized packet error.
    pub ignore_minimum: bool,
    /// Maximum packet bytes.
    pub maximum: u16,
}

impl Deaggregation {
    /// QMAP with the device's native packet offsets and limits.
    pub const QMAP: Self = Self {
        format: Framing::Qmap,
        bytes: 0,
        errors: false,
        location: None,
        ignore_minimum: false,
        maximum: 0,
    };
    fn words(self) -> Result<(u32, u32)> {
        let at = self.location.unwrap_or_default();
        if self.bytes >= 64 || at >= 64 {
            return Err(Invalid::Aggregation.into());
        }
        let aggr = 2 | ((self.format as u32) << 2);
        let deaggr = u32::from(self.bytes)
            | (u32::from(self.errors) << 6)
            | (u32::from(self.location.is_some()) << 7)
            | (u32::from(at) << 8)
            | (u32::from(self.ignore_minimum) << 14)
            | (u32::from(self.maximum) << 16);
        Ok((aggr, deaggr))
    }
}
/// Address translation before routing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Nat {
    /// No translation.
    Bypass = 0,
    /// Source NAT.
    Source = 1,
    /// Destination NAT.
    Destination = 2,
}

/// IPA 4.11 sequencer microprogram.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Sequence {
    /// DMA only.
    Dma = 0,
    /// Single pass.
    One = 2,
    /// Two passes, skip final microcontroller stage.
    TwoSkip = 4,
    /// One pass, skip final microcontroller stage.
    OneSkip = 6,
    /// Two passes.
    Two = 10,
    /// Three passes, skip final microcontroller stage.
    ThreeSkip = 12,
    /// Deciphering.
    Decipher = 17,
}

/// Producer mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Normal packet processing.
    Basic,
    /// HDLC framing.
    HdlcFraming,
    /// HDLC deframing.
    HdlcDeframing,
    /// Direct DMA to a receive endpoint.
    Dma(u8),
}

impl Mode {
    fn word(self, endpoints: u8) -> Result<u32> {
        match self {
            Self::Basic => Ok(0),
            Self::HdlcFraming => Ok(1),
            Self::HdlcDeframing => Ok(2),
            Self::Dma(id) if id < endpoints => Ok(3 | (u32::from(id) << 4)),
            Self::Dma(_) => Err(Invalid::Target.into()),
        }
    }
}
/// Producer processing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tx {
    /// Sequencer microprogram.
    pub sequence: Sequence,
    /// Packet mode.
    pub mode: Mode,
    /// Address translation.
    pub nat: Nat,
    /// Initial metadata word.
    pub metadata: u32,
    /// Status destination.
    pub status: Option<u8>,
    /// Packet extraction.
    pub deaggregation: Option<Deaggregation>,
}

impl Tx {
    /// Routed traffic.
    pub const BASIC: Self = Self {
        sequence: Sequence::TwoSkip,
        mode: Mode::Basic,
        nat: Nat::Bypass,
        metadata: 0,
        status: None,
        deaggregation: None,
    };
    /// DMA only, including the command channel.
    pub const fn dma(destination: u8) -> Self {
        Self {
            sequence: Sequence::Dma,
            mode: Mode::Dma(destination),
            ..Self::BASIC
        }
    }
}
/// Consumer processing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rx {
    /// Attach status records.
    pub status: bool,
    /// Receive metadata mask.
    pub metadata: u32,
    /// Drop blocked packets after this many microseconds.
    pub drop: Option<u32>,
    /// Packet grouping.
    pub aggregation: Option<Aggregation>,
}

impl Rx {
    /// One packet per buffer, no added status.
    pub const BASIC: Self = Self {
        status: false,
        metadata: 0,
        drop: None,
        aggregation: None,
    };
    /// Encode ENDP_INIT_HOL_BLOCK_TIMER for the selected Qtime pulse.
    pub fn holb(microseconds: u32) -> Result<u32> {
        let (ticks, pulse) = timer(microseconds).ok_or(Invalid::Timer)?;
        Ok(u32::from(ticks) | (u32::from(pulse) << 8))
    }
}
/// AP pipe direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// Toward IPA.
    Transmit(Tx),
    /// From IPA.
    Receive(Rx),
}

/// AP programming for one pipe.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Endpoint {
    /// Resource group.
    pub group: u8,
    /// Inline checksum metadata offset in dwords.
    pub checksum: Option<u8>,
    /// Permit fragmentation offload.
    pub fragment: bool,
    /// Header fields.
    pub header: Header,
    /// Producer or consumer settings.
    pub direction: Direction,
}

impl Endpoint {
    /// Unframed endpoint.
    pub const fn new(group: u8, direction: Direction) -> Self {
        Self {
            group,
            direction,
            checksum: None,
            fragment: false,
            header: Header::NONE,
        }
    }
    /// QMAP uplink with optional inline checksum.
    pub fn uplink(group: u8, checksum: bool, status: Option<u8>) -> Self {
        Self {
            header: Header::qmap(true, checksum),
            checksum: checksum.then_some(1),
            ..Self::new(
                group,
                Direction::Transmit(Tx {
                    status,
                    ..Tx::BASIC
                }),
            )
        }
    }
    /// QMAP downlink with optional inline checksum.
    pub fn downlink(group: u8, checksum: bool, aggregation: Option<Aggregation>) -> Self {
        Self {
            header: Header::qmap(false, checksum),
            checksum: checksum.then_some(0),
            ..Self::new(
                group,
                Direction::Receive(Rx {
                    metadata: 0xff00_0000,
                    aggregation,
                    ..Rx::BASIC
                }),
            )
        }
    }
    /// AP LAN receive endpoint for exceptions and tagged commands.
    pub const fn lan(group: u8, aggregation: Option<Aggregation>) -> Self {
        Self {
            header: Header {
                alignment: 2,
                ..Header::NONE
            },
            ..Self::new(
                group,
                Direction::Receive(Rx {
                    status: true,
                    aggregation,
                    ..Rx::BASIC
                }),
            )
        }
    }
    /// Status format of a receive endpoint. Inline checksum is part of
    /// the header and has no trailing descriptor.
    pub const fn format(self, id: u8) -> Option<Format> {
        if let Direction::Receive(rx) = self.direction
            && rx.status
            && self.header.alignment < 8
            && id < 32
        {
            Some(Format {
                endpoint: id,
                alignment: 1 << self.header.alignment,
                trailer: false,
            })
        } else {
            None
        }
    }
    /// Toward IPA.
    pub const fn transmit(self) -> bool {
        matches!(self.direction, Direction::Transmit(_))
    }
    pub(crate) fn validate(self, version: Version) -> Result<()> {
        let limit = version.endpoints();
        if self.group >= version.groups() {
            return Err(Invalid::Resource.into());
        }
        if self.checksum.is_some_and(|v| v >= 16) {
            return Err(Invalid::Header.into());
        }
        self.header.words()?;
        match self.direction {
            Direction::Transmit(tx) => {
                tx.mode.word(limit)?;
                if matches!(tx.mode, Mode::Dma(_)) != (tx.sequence == Sequence::Dma)
                    || tx.status.is_some_and(|v| v >= limit)
                {
                    return Err(Invalid::Direction.into());
                }
                if let Some(a) = tx.deaggregation {
                    a.words()?;
                }
            }
            Direction::Receive(rx) => {
                if rx.status && self.header.alignment >= 8 {
                    return Err(Invalid::Header.into());
                }
                if let Some(a) = rx.aggregation {
                    a.word()?;
                }
                if let Some(drop) = rx.drop {
                    Rx::holb(drop)?;
                }
            }
        }
        Ok(())
    }
    pub(crate) fn status_word(self, version: Version) -> u32 {
        // Report exceptions only, not every packet.
        // linux: ipa3_assign_policy in the downstream driver.
        let quiet = match version {
            Version::V4_11 => 0,
            Version::V5_5 => 1 << 9,
        };
        match self.direction {
            Direction::Transmit(tx) => tx
                .status
                .map_or(0, |dest| 1 | (u32::from(dest) << 1) | quiet),
            Direction::Receive(rx) => u32::from(rx.status),
        }
    }
    pub(crate) fn program(self, m: &impl Mmio, id: u8, version: Version) -> Result<()> {
        self.validate(version)?;
        let row = version.row();
        let reg = |r: Reg<u32>| row.endpoint(r, id);
        let cfg = u32::from(self.fragment)
            | (u32::from(self.checksum.is_some()) << 1)
            | (u32::from(self.checksum.unwrap_or_default()) << 3);
        m.write(reg(row.ENDP_INIT_CFG), cfg);
        if version == Version::V5_5 && !self.transmit() {
            // linux: ipa3_cfg_ep_cfg in the downstream driver.
            m.write(
                reg(regs::v5::ENDP_INIT_PROD_CFG),
                u32::from(crate::v5::transmitter(id)),
            );
        }
        if let Direction::Transmit(tx) = self.direction {
            m.write(reg(row.ENDP_INIT_NAT), tx.nat as u32);
        }
        let [hdr, ext] = self.header.words()?;
        m.write(reg(row.ENDP_INIT_HDR), hdr);
        m.write(reg(row.ENDP_INIT_HDR_EXT), ext);
        match self.direction {
            Direction::Transmit(tx) => {
                m.write(reg(row.ENDP_INIT_HDR_METADATA), tx.metadata);
                m.write(reg(row.ENDP_INIT_MODE), tx.mode.word(version.endpoints())?);
                let (agg, deagg) = tx
                    .deaggregation
                    .map(Deaggregation::words)
                    .transpose()?
                    .unwrap_or_default();
                m.write(reg(row.ENDP_INIT_AGGR), agg);
                m.write(reg(row.ENDP_INIT_DEAGGR), deagg);
            }
            Direction::Receive(rx) => {
                m.write(reg(row.ENDP_INIT_HDR_METADATA_MASK), rx.metadata);
                m.write(
                    reg(row.ENDP_INIT_AGGR),
                    rx.aggregation
                        .map(Aggregation::word)
                        .transpose()?
                        .unwrap_or_default(),
                );
                holb(m, row, id, rx.drop)?;
            }
        }
        m.write(reg(row.ENDP_INIT_RSRC_GRP), u32::from(self.group));
        if let Direction::Transmit(tx) = self.direction {
            m.write(reg(row.ENDP_INIT_SEQ), tx.sequence as u32);
        }
        m.write(reg(row.ENDP_STATUS), self.status_word(version));
        Ok(())
    }
}
/// Publish a static endpoint setting, verifying the implemented bits.
pub(crate) fn program(m: &impl Mmio, reg: Reg<u32>, mask: u32, value: u32) -> Result<()> {
    m.write(reg, value);
    if (regs::read(m, reg)? ^ value) & mask != 0 {
        return Err(crate::Fault::Endpoint(reg.offset).into());
    }
    Ok(())
}

pub(crate) fn holb(m: &impl Mmio, row: &Row, id: u8, microseconds: Option<u32>) -> Result<()> {
    let enable = row.endpoint(row.ENDP_INIT_HOL_BLOCK_EN, id);
    if let Some(us) = microseconds {
        let timer = Rx::holb(us)?;
        // linux: ipa3_cfg_ep_holb disables the live timer before reprogramming it.
        program(m, enable, 1, 0)?;
        program(
            m,
            row.endpoint(row.ENDP_INIT_HOL_BLOCK_TIMER, id),
            0x11f,
            timer,
        )?;
        m.write(enable, 1);
    }
    // linux: ipa_endpoint_init_hol_block_en repeats the enable on IPA 4.5+.
    program(m, enable, 1, u32::from(microseconds.is_some()))
}
