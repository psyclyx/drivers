//! HSSPI four-byte SPI transaction control (STC).
//!
//! linux: hsspi.c spi_xfer, check_soc_flag, hsspi_pre_read,
//! hsspi_tx and hsspi_rx.
use crate::{Error, Fault, Invalid, Result};

hw::flags! {
    /// Host STC flags.
    pub struct Host(u8){
        /// Write a block.
        WRITE=7,"STC_HOST_WR";
        /// Announce the next read.
        PREPARE=6,"STC_HOST_PRD";
        /// Consume an announced block.
        READ=5,"STC_HOST_RD";
    }
}
hw::flags! {
    /// Target STC flags.
    pub struct Target(u8){
        /// Output data waiting.
        WAITING=7,"STC_SOC_ODW";
        /// MISO carries a block.
        ACTIVE=6,"STC_SOC_OA";
        /// Target ready.
        READY=5,"STC_SOC_RDY";
        /// Protocol error.
        ERROR=4,"STC_SOC_ERR";
    }
}
/// Upper layer identifier. Unknown receive channels are preserved so
/// the application may explicitly discard them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Layer {
    /// Boot flash channel.
    Boot = 1,
    /// UWB Controller Interface.
    Uci = 2,
    /// Crash reports.
    Dump = 3,
    /// Trace and logging control.
    Log = 4,
    /// Echo and byte-sequence tests.
    Test = 5,
}
impl Layer {
    /// Map a valid layer number.
    pub const fn from_id(id: u8) -> Option<Self> {
        match id {
            1 => Some(Self::Boot),
            2 => Some(Self::Uci),
            3 => Some(Self::Dump),
            4 => Some(Self::Log),
            5 => Some(Self::Test),
            _ => None,
        }
    }
}
/// Block waiting for a host read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Offer {
    /// Raw layer ID.
    pub id: u8,
    /// Exact payload length.
    pub len: u16,
}
impl Offer {
    /// Identify a known channel.
    pub const fn layer(self) -> Option<Layer> {
        Layer::from_id(self.id)
    }
    /// Read this block.
    pub const fn read(self) -> Header {
        Header {
            flags: Host::READ.0,
            id: self.id,
            len: self.len,
        }
    }
}
/// Wire header. The length field is little endian.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Direction-specific flags.
    pub flags: u8,
    /// Layer ID.
    pub id: u8,
    /// Declared payload bytes.
    pub len: u16,
}
impl Header {
    /// Empty pre-read request.
    pub const PREPARE: Self = Self {
        flags: Host::PREPARE.0,
        id: 0,
        len: 0,
    };
    /// Construct a write with optional pre-read.
    pub fn write(layer: Layer, len: usize, prepare: bool) -> Result<Self> {
        let len = u16::try_from(len).map_err(|_| Invalid::Length)?;
        if len == 0 {
            return Err(Invalid::Length.into());
        }
        let flags = if prepare {
            Host::WRITE | Host::PREPARE
        } else {
            Host::WRITE
        };
        Ok(Self {
            flags: flags.0,
            id: layer as u8,
            len,
        })
    }
    /// Pack the STC.
    pub const fn bytes(self) -> [u8; 4] {
        let [a, b] = self.len.to_le_bytes();
        [self.flags, self.id, a, b]
    }
    /// Decode either direction. Protocol validation depends on the request.
    pub const fn parse([flags, id, a, b]: [u8; 4]) -> Self {
        Self {
            flags,
            id,
            len: u16::from_le_bytes([a, b]),
        }
    }
    /// Output pending after this exchange.
    pub const fn waiting(self) -> bool {
        Target(self.flags).contains(Target::WAITING)
    }
    /// Check the returned STC. Only a pre-read with ODW set commits
    /// the target to a specific following length.
    pub fn check(self, request: Self) -> Result<Option<Offer>> {
        if self.bytes() == [0xff; 4] {
            return Err(Error::Gone);
        }
        let flags = Target(self.flags);
        let host = Host(request.flags);
        let read = host.contains(Host::READ);
        if self.flags & 15 != 0
            || !flags.contains(Target::READY)
            || flags.contains(Target::ERROR)
            || read != flags.contains(Target::ACTIVE)
            || read && (request.id != self.id || request.len != self.len)
        {
            return Err(Fault::Header(u32::from_le_bytes(self.bytes())).into());
        }
        Ok(
            (host.contains(Host::PREPARE) && self.waiting()).then_some(Offer {
                id: self.id,
                len: self.len,
            }),
        )
    }
}
