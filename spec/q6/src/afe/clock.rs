//! LPASS hardware votes and AFE clocks.
//! linux: afe_vote_lpass_core_hw, afe_set_lpass_clk_cfg,
//! afe_set_lpass_clk_cfg_ext_mclk and afe_set_lpass_ext_mclk_mux_cfg.
use crate::{
    Command, Encoded, Error, Id, Layout, Reply, Result, Service, Target,
    wire::{Writer, get32},
};
use core::num::NonZeroU32;
/// AFE clock module.
pub const AFE_MODULE_CLOCK_SET: u32 = 0x0001_028f;
/// Set LPASS clock.
pub const AFE_PARAM_ID_CLOCK_SET: u32 = 0x0001_0290;
/// Set LPASS clock with explicit divider.
pub const AFE_PARAM_ID_CLOCK_SET_V2: u32 = 0x0001_02e6;
/// Acquire hardware vote.
pub const AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE_REQUEST: u32 = 0x0001_00f4;
/// Vote handle response.
pub const AFE_CMD_RSP_REMOTE_LPASS_CORE_HW_VOTE_REQUEST: u32 = 0x0001_00f5;
/// Release hardware vote.
pub const AFE_CMD_REMOTE_LPASS_CORE_HW_DEVOTE_REQUEST: u32 = 0x0001_00f6;
/// LPASS hardware resource.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Block {
    /// Audio/voice timer.
    AvTimer = 2,
    /// Codec macro.
    Macro = 3,
    /// Digital codec.
    Digital = 4,
}

/// AVS hardware vote handle scoped to one LPASS block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vote {
    block: Block,
    value: NonZeroU32,
}
impl Vote {
    /// Parse a vote request response.
    pub fn parse(block: Block, payload: &[u8]) -> Result<Self> {
        let value = NonZeroU32::new(get32(payload, 0)?).ok_or(Error::Handle)?;
        Ok(Self { block, value })
    }
    /// Resource receiving the vote.
    pub const fn block(self) -> Block {
        self.block
    }
    /// Raw nonzero handle.
    pub const fn value(self) -> u32 {
        self.value.get()
    }
}
/// Hardware resource request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Hardware {
    /// Block and NUL-terminated client name.
    Acquire(Block, [u8; 8]),
    /// Return a previously allocated handle.
    Release(Vote),
}

impl Hardware {
    /// Linux LPASS clock client name. strlcpy keeps seven characters
    /// of both LPASS_HW_MACRO and LPASS_HW_DCODEC.
    pub const fn lpass(block: Block) -> Self {
        Self::Acquire(block, *b"LPASS_H\0")
    }
}
impl Command for Hardware {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        let (opcode, reply) = match *self {
            Self::Acquire(block, name) => {
                if name[0] == 0 || name[7] != 0 {
                    return Err(Error::Field);
                }
                w.u32(block as u32)?;
                w.bytes(&name)?;
                (
                    AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE_REQUEST,
                    Reply::Service(AFE_CMD_RSP_REMOTE_LPASS_CORE_HW_VOTE_REQUEST),
                )
            }
            Self::Release(vote) => {
                w.u32(vote.block as u32)?;
                w.u32(vote.value())?;
                (AFE_CMD_REMOTE_LPASS_CORE_HW_DEVOTE_REQUEST, Reply::Basic)
            }
        };
        Ok(Encoded::new(Service::Afe, opcode, reply, w.len()))
    }
}
/// Clock coupling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Attribute {
    /// Standalone clock.
    Independent = 1,
    /// Source of a coupled pair.
    Dividend = 2,
    /// Divisor of a coupled pair.
    Divisor = 3,
    /// Inverted standalone clock.
    Inverted = 4,
}

/// External master clock divider.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Divider {
    /// Twice the integer divisor.
    pub twice: u32,
    /// Multiplier.
    pub m: u32,
    /// Denominator.
    pub n: u32,
    /// Duty cycle factor.
    pub d: u32,
}

/// LPASS clock specification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clock {
    /// Clock identifier.
    pub id: u32,
    /// Frequency in hertz.
    pub hz: u32,
    /// Coupling attribute.
    pub attribute: Attribute,
    /// Clock source.
    pub root: u16,
    /// Optional v2 fractional divider.
    pub divider: Option<Divider>,
}

impl Clock {
    /// Ordinary uncoupled LPASS clock using the default source.
    pub const fn internal(id: u32, hz: u32) -> Self {
        Self {
            id,
            hz,
            attribute: Attribute::Independent,
            root: 0,
            divider: None,
        }
    }
}
/// Change one LPASS clock vote.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ClockSet {
    /// Negotiated parameter header.
    pub layout: Layout,
    /// Clock source and frequency.
    pub clock: Clock,
    /// Acquire or release.
    pub enable: bool,
}

impl Command for ClockSet {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let c = self.clock;
        if c.id == 0 {
            return Err(Error::Field);
        }
        let p = if c.divider.is_some() {
            AFE_PARAM_ID_CLOCK_SET_V2
        } else {
            AFE_PARAM_ID_CLOCK_SET
        };
        Target::Afe.one(self.layout, dst, Id::new(AFE_MODULE_CLOCK_SET, p), |w| {
            w.u32(1)?;
            w.u32(c.id)?;
            w.u32(c.hz)?;
            w.u16(c.attribute as u16)?;
            w.u16(c.root)?;
            w.u32(u32::from(self.enable))?;
            if let Some(d) = c.divider {
                w.u32(d.twice)?;
                w.u32(d.m)?;
                w.u32(d.n)?;
                w.u32(d.d)?;
            }
            Ok(())
        })
    }
}
/// Set an external LPASS master clock mux.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mux<'a> {
    /// Negotiated parameter header.
    pub layout: Layout,
    /// Source name without trailing NUL.
    pub name: &'a [u8],
    /// Selector value.
    pub value: u32,
}

impl Command for Mux<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        if self.name.is_empty() || self.name.len() > 127 || self.name.contains(&0) {
            return Err(Error::Field);
        }
        Target::Afe.one(
            self.layout,
            dst,
            Id::new(AFE_MODULE_CLOCK_SET, 0x0001_02fd),
            |w| {
                w.bytes(self.name)?;
                w.zero(128 - self.name.len())?;
                w.u32(self.value)
            },
        )
    }
}
