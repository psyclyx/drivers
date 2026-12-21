//! Holi clock resources. linux: clk-smd-rpm.c holi_clks, qcom,rpmcc.h
//! and linux/soc/qcom/smd-rpm.h.
use crate::{Error, Invalid, Result};
use clock::Demand;
use rpm::Resource;
/// Rate in kilohertz.
pub const RATE: u32 = u32::from_le_bytes(*b"KHz\0");
/// Boolean clock request.
pub const ENABLE: u32 = u32::from_le_bytes(*b"Enab");
/// Software-controlled clock buffer.
pub const SWEN: u32 = u32::from_le_bytes(*b"swen");
/// Clock scaling resource.
pub const SCALING: Resource = Resource::new(*b"clk0", 2);
/// Physical RPM clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Clock {
    /// XO clock source.
    Xo,
    /// System NoC.
    Snoc,
    /// Bus interface memory controller.
    Bimc,
    /// Debug subsystem.
    Qdss,
    /// IP accelerator.
    Ipa,
    /// Universal peripheral.
    Qup,
    /// Real-time multimedia NoC.
    Mmrt,
    /// Non-real-time multimedia NoC.
    Mmnrt,
    /// Peripheral NoC.
    SnocPeriph,
    /// Audio NoC.
    SnocLpass,
    /// Configuration NoC.
    Cnoc,
    /// Crypto engine.
    Ce1,
    /// Hardware key manager.
    Hwkm,
    /// Public key accelerator.
    Pka,
    /// Low-noise baseband buffer 2.
    LnBb2,
    /// RF buffer 5.
    Rf5,
    /// BIMC frequency logging latch.
    BimcLog,
}

/// Firmware parameter type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Kilohertz minimum.
    Rate,
    /// Gate.
    Branch,
    /// Software-controlled buffer.
    Buffer,
}

/// One logical binding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Output {
    /// Physical resource.
    pub clock: Clock,
    /// Vote only in the active state.
    pub active_only: bool,
}

/// Raw firmware votes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Votes {
    /// Active value.
    pub active: u32,
    /// Sleep value.
    pub sleep: u32,
}

impl Output {
    /// Translate the sparse RPM_SMD provider space. The BIMC logging
    /// latch has one binding only.
    pub fn decode(id: u16) -> Result<Self> {
        let clock = match id {
            0 | 1 => Clock::Xo,
            4 | 5 => Clock::Snoc,
            6 | 7 => Clock::Bimc,
            8 | 9 => Clock::Qdss,
            10 | 11 => Clock::Ipa,
            12 | 13 => Clock::Qup,
            14 | 15 => Clock::Mmrt,
            16 | 17 => Clock::Mmnrt,
            18 | 19 => Clock::SnocPeriph,
            20 | 21 => Clock::SnocLpass,
            40 | 41 => Clock::Cnoc,
            78 | 79 => Clock::Ce1,
            80 | 81 => Clock::Hwkm,
            82 | 83 => Clock::Pka,
            96 | 97 => Clock::LnBb2,
            108 | 109 => Clock::Rf5,
            112 => Clock::BimcLog,
            _ => return Err(Error::Invalid(Invalid::Id(id))),
        };
        Ok(Self {
            clock,
            active_only: id & 1 != 0,
        })
    }
    /// The corresponding binding number, or None for an absent peer.
    pub const fn id(self) -> Option<u16> {
        if self.active_only && matches!(self.clock, Clock::BimcLog) {
            None
        } else {
            Some(self.clock.id() + self.active_only as u16)
        }
    }
}
impl Clock {
    /// All physical clocks in binding order.
    pub const ALL: [Self; 17] = [
        Self::Xo,
        Self::Snoc,
        Self::Bimc,
        Self::Qdss,
        Self::Ipa,
        Self::Qup,
        Self::Mmrt,
        Self::Mmnrt,
        Self::SnocPeriph,
        Self::SnocLpass,
        Self::Cnoc,
        Self::Ce1,
        Self::Hwkm,
        Self::Pka,
        Self::LnBb2,
        Self::Rf5,
        Self::BimcLog,
    ];
    /// Normal, sleep-capable clock binding.
    pub const fn id(self) -> u16 {
        self.mapping().0
    }
    /// Remote resource.
    pub const fn resource(self) -> Resource {
        self.mapping().1
    }
    /// Firmware vote semantics.
    pub const fn kind(self) -> Kind {
        self.mapping().2
    }
    /// Key for both peers.
    pub const fn key(self) -> u32 {
        match self.kind() {
            Kind::Rate => RATE,
            Kind::Branch => ENABLE,
            Kind::Buffer => SWEN,
        }
    }
    const fn mapping(self) -> (u16, Resource, Kind) {
        match self {
            Self::Xo => (0, Resource::new(*b"clk0", 0), Kind::Branch),
            Self::Snoc => (4, Resource::new(*b"clk1", 2), Kind::Rate),
            Self::Bimc => (6, Resource::new(*b"clk2", 0), Kind::Rate),
            Self::Qdss => (8, Resource::new(*b"clk0", 1), Kind::Branch),
            Self::Ipa => (10, Resource::new(*b"ipa\0", 0), Kind::Rate),
            Self::Qup => (12, Resource::new(*b"qup\0", 0), Kind::Rate),
            Self::Mmrt => (14, Resource::new(*b"mmxi", 1), Kind::Rate),
            Self::Mmnrt => (16, Resource::new(*b"mmxi", 0), Kind::Rate),
            Self::SnocPeriph => (18, Resource::new(*b"clk1", 0), Kind::Rate),
            Self::SnocLpass => (20, Resource::new(*b"clk1", 5), Kind::Rate),
            Self::Cnoc => (40, Resource::new(*b"clk1", 1), Kind::Rate),
            Self::Ce1 => (78, Resource::new(*b"ce\0\0", 0), Kind::Rate),
            Self::Hwkm => (80, Resource::new(*b"hwkm", 0), Kind::Rate),
            Self::Pka => (82, Resource::new(*b"pka\0", 0), Kind::Rate),
            Self::LnBb2 => (96, Resource::new(*b"clkg", 8), Kind::Buffer),
            Self::Rf5 => (108, Resource::new(*b"clkg", 6), Kind::Buffer),
            Self::BimcLog => (112, Resource::new(*b"clk0", 4), Kind::Branch),
        }
    }
    pub(crate) const fn keep(self) -> Demand {
        match self {
            Self::Xo => Demand::Gate,
            Self::Cnoc | Self::Snoc | Self::Qup => Demand::Rate(19_200_000),
            _ => Demand::Off,
        }
    }
    fn value(self, demand: Demand) -> Result<u32> {
        match demand {
            Demand::Off => Ok(0),
            Demand::Gate => Ok(1),
            Demand::Rate(0) => Err(Error::Invalid(Invalid::Rate)),
            Demand::Rate(hz) if self.kind() == Kind::Rate => {
                u32::try_from(hz.div_ceil(1000)).map_err(|_| Error::Invalid(Invalid::Rate))
            }
            Demand::Rate(_) => Err(Error::Invalid(Invalid::Rate)),
        }
    }
    /// Combine a normal and active-only consumer, rounding hertz up to kHz.
    /// Gate-only requests on rate clocks use the smallest nonzero vote.
    pub fn votes(self, normal: Demand, active: Demand) -> Result<Votes> {
        if self == Self::BimcLog && active != Demand::Off {
            return Err(Error::Invalid(Invalid::Id(113)));
        }
        let sleep = self.value(normal)?;
        Ok(Votes {
            active: sleep.max(self.value(active)?),
            sleep,
        })
    }
}
