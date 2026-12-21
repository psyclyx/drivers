//! Voice path definitions and packed CVP/CVS module parameters.
use super::{Area, id};
use crate::{
    Error, Id, Layout, Parameter, Parameters, Result,
    wire::{Writer, length16, length32},
};
/// CVP AFE endpoints and processor topologies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Device {
    /// Transmit port.
    pub tx: u16,
    /// TX graph.
    pub tx_topology: u32,
    /// Receive port.
    pub rx: u16,
    /// RX graph.
    pub rx_topology: u32,
    /// External echo reference port. None selects internal mixing.
    pub reference: Option<u16>,
}

impl Device {
    pub(super) fn write(self, create: bool, w: &mut Writer<'_>) -> Result<()> {
        if self.reference == Some(u16::MAX) {
            return Err(Error::Port);
        }
        if create {
            w.u16(2)?;
        }
        w.u16(self.tx)?;
        w.u32(self.tx_topology)?;
        w.u16(self.rx)?;
        w.u32(self.rx_topology)?;
        if create {
            w.u32(id::CAL_NETWORK_NONE)?;
        }
        w.u32(if self.reference.is_some() {
            id::EC_EXTERNAL
        } else {
            id::EC_INTERNAL
        })?;
        w.u16(self.reference.unwrap_or(u16::MAX))?;
        if create {
            w.zero(20)?;
        }
        Ok(())
    }
}
/// CVP endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Path {
    /// Microphones.
    Tx,
    /// Speakers.
    Rx,
    /// External echo cancellation reference.
    Reference,
}

impl Path {
    const fn channels(self) -> u32 {
        match self {
            Self::Tx => id::TX_CHANNELS,
            Self::Rx => id::RX_CHANNELS,
            Self::Reference => id::EC_CHANNELS,
        }
    }
    const fn media(self) -> u32 {
        match self {
            Self::Tx => id::TX_MEDIA,
            Self::Rx => id::RX_MEDIA,
            Self::Reference => id::EC_MEDIA,
        }
    }
}
/// Endpoint audio format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Format<'a> {
    /// Sampling frequency in hertz.
    pub rate: u32,
    /// Bits per sample.
    pub bits: u16,
    /// Active Q6 channel tags, one through 32 entries.
    pub channels: &'a [u8],
}

impl Format<'_> {
    /// Validate the fields that must fit in all endpoint representations.
    pub fn check(self) -> Result<()> {
        if self.rate == 0 || !matches!(self.bits, 16 | 24 | 32) {
            return Err(Error::Format);
        }
        if self.channels.is_empty() || self.channels.len() > 32 || self.channels.contains(&0) {
            return Err(Error::Channel);
        }
        Ok(())
    }
    fn write(self, port: Option<u16>, w: &mut Writer<'_>) -> Result<()> {
        self.check()?;
        if let Some(id) = port {
            w.u32(u32::from(id))?;
            w.u16(length16(self.channels.len())?)?;
            w.u16(self.bits)?;
            w.u32(self.rate)?;
        } else {
            w.u32(length32(self.channels.len())?)?;
            w.u32(u32::from(self.bits))?;
        }
        w.bytes(self.channels)?;
        w.zero(32 - self.channels.len())
    }
    fn mfc(self, w: &mut Writer<'_>) -> Result<()> {
        self.check()?;
        w.u32(self.rate)?;
        w.u16(16)?;
        w.u16(length16(self.channels.len())?)?;
        for &c in self.channels {
            w.u16(u16::from(c))?;
        }
        w.zero((32 - self.channels.len()) * 2)
    }
}
/// Parameter values for a CVD SET command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Property<'a> {
    /// CVP channel count, width and map.
    Channels(Path, Format<'a>),
    /// CVD 2.3 endpoint media format including port and rate.
    Endpoint(Path, u16, Format<'a>),
    /// CVP receive media format converter with 16-bit output.
    Mfc(Format<'a>),
    /// Mono to left and right mixer gains in Q14.
    Stereo([u16; 2]),
    /// Module enable parameter.
    Enable(Id, bool),
    /// Batch of caller-provided parameters.
    Inline(&'a [Parameter<'a>]),
    /// Already packed parameters, checked against the chosen layout.
    Packed(&'a [u8]),
    /// Parameters in a previously mapped memory range.
    External(Area),
}

impl Property<'_> {
    fn inline(self, layout: Layout, w: &mut Writer<'_>) -> Result<()> {
        match self {
            Self::Channels(p, f) => {
                Id::new(id::GENERIC, p.channels()).record(layout, w, |w| f.write(None, w))
            }
            Self::Endpoint(p, port, f) => {
                Id::new(id::GENERIC, p.media()).record(layout, w, |w| f.write(Some(port), w))
            }
            Self::Mfc(f) => Id::new(id::MFC, id::MFC_OUTPUT).record(layout, w, |w| f.mfc(w)),
            Self::Stereo(gains) => Id::new(id::MFC, id::COEFFICIENT).record(layout, w, |w| {
                w.u32(0)?;
                for word in [2, 1, 1, 2, 1, gains[0], gains[1], 0] {
                    w.u16(word)?;
                }
                Ok(())
            }),
            Self::Enable(param, enable) => param.record(layout, w, |w| w.u32(u32::from(enable))),
            Self::Inline(batch) => {
                for &p in batch {
                    p.write(layout, w)?;
                }
                Ok(())
            }
            Self::Packed(bytes) => {
                for param in Parameters::new(layout, bytes) {
                    param?;
                }
                w.bytes(bytes)
            }
            Self::External(_) => Err(Error::Field),
        }
    }
    pub(super) fn write(self, layout: Layout, w: &mut Writer<'_>) -> Result<()> {
        if let Self::External(a) = self {
            return a.write(w);
        }
        w.zero(16)?;
        let start = w.len();
        self.inline(layout, w)?;
        let len = length32(w.len() - start)?;
        if len == 0 {
            return Err(Error::Length);
        }
        w.put32(start - 4, len)
    }
}
