//! Endpoint identity, family and QMI deadlines.
use crate::{Result, error::CONFIG};
use hw::{Bound, time::ms};
use qmi::{data::Endpoint, wds};

/// IP family on one WDS client.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Family {
    /// IPv4.
    V4,
    /// IPv6.
    V6,
}

impl Family {
    /// QMI IP family value.
    pub const fn code(self) -> u8 {
        match self {
            Self::V4 => wds::IPV4,
            Self::V6 => wds::IPV6,
        }
    }
}
/// MAP data endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Map {
    /// Physical data interface.
    pub endpoint: Endpoint,
    /// Logical multiplexing number.
    pub mux: u8,
}

impl Map {
    pub(crate) fn validate(self) -> Result<()> {
        if self.endpoint.kind == 0 || self.mux == u8::MAX {
            return Err(CONFIG);
        }
        Ok(())
    }
}
/// Port association required by the modem.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Binding {
    /// Modem selects the port.
    Implicit,
    /// Legacy port number.
    Port(u16),
    /// MAP link and optional client type.
    Mux(Map, Option<u32>),
}

/// Packet session configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Data port selection.
    pub binding: Binding,
    /// IP family for this client.
    pub family: Family,
    /// Select this subscription before binding.
    pub subscription: Option<u32>,
}

impl Config {
    pub(crate) fn validate(self) -> Result<()> {
        if let Binding::Mux(link, _) = self.binding {
            link.validate()?;
        }
        Ok(())
    }
}
/// Independent command deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Ordinary control and query operations.
    pub control: Bound,
    /// Start packet service.
    pub activate: Bound,
    /// Stop packet service.
    pub deactivate: Bound,
}

impl Timeouts {
    /// qmicli-wds.c command deadlines and a one-millisecond polling interval.
    pub const LINUX: Self = Self {
        control: Bound::new(ms(10_000), ms(1)),
        activate: Bound::new(ms(180_000), ms(1)),
        deactivate: Bound::new(ms(120_000), ms(1)),
    };
}
