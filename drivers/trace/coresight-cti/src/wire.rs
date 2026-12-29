//! Port masks, trigger filtering and channel routing.
use crate::{
    Invalid, Result, Unsupported,
    regs::{Bank, EXTENDED_BANK, STANDARD_BANK},
};
use hw::{AmbaId, Bits};

/// Trace trigger direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// Input to the cross trigger interface.
    Input,
    /// Output to a connected device.
    Output,
}

/// Software channel action.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Drive {
    /// Hold the level asserted.
    Set,
    /// Release the level.
    Clear,
    /// Send a single event.
    Pulse,
}

/// CTI signal sample.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Trigger inputs.
    pub inputs: u32,
    /// Trigger outputs.
    pub outputs: u32,
    /// Matrix input channels.
    pub incoming: u16,
    /// Matrix output channels.
    pub outgoing: u16,
}

/// Register arrangement. Nothing in the component tells which: the
/// firmware description does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// The ARM component, with up to 32 triggers.
    Standard,
    /// The Qualcomm component with up to 128 triggers, `qcom,extended_cti`.
    /// Its claim tags are never used.
    Extended,
}

impl Layout {
    /// Most triggers the arrangement has registers for.
    #[must_use]
    pub const fn triggers(self) -> u8 {
        match self {
            Self::Standard => 32,
            Self::Extended => 128,
        }
    }
    pub(crate) const fn bank(self) -> Bank {
        match self {
            Self::Standard => STANDARD_BANK,
            Self::Extended => EXTENDED_BANK,
        }
    }
}

/// Implemented trigger count and matrix width.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Caps {
    /// Number of triggers in each direction.
    pub triggers: u8,
    /// Number of matrix channels.
    pub channels: u8,
}

impl Caps {
    /// linux: cti_ids and cti_set_default_config. The legacy QDSS
    /// component has a fixed 32 by 4 driver layout when DEVID is absent.
    pub fn decode(id: AmbaId, arch: u32, kind: u32, devid: u32) -> Result<Self> {
        let qdss = id.matches(0x0003_b966, 0x0003_ffff);
        let classic = matches!(
            id.0 & 0x000f_ffff,
            0x000b_b906 | 0x000b_b922 | 0x000b_b9a8 | 0x000b_b9aa
        );
        let v2 = matches!(id.0 & 0x000f_ffff, 0x000b_b9da | 0x000b_b9ed)
            && arch & 0xfff0_ffff == 0x4770_1a14
            && kind == 0x14;
        if !qdss && !classic && !v2 {
            return Err(Unsupported::Identity.into());
        }
        let mut triggers = (devid >> 8) as u8;
        let mut channels = ((devid >> 16) & 15) as u8;
        if qdss {
            if triggers == 0 {
                triggers = 32;
            }
            if channels == 0 {
                channels = 4;
            }
        }
        if !(1..=32).contains(&triggers) || channels == 0 {
            return Err(Unsupported::Geometry.into());
        }
        Ok(Self { triggers, channels })
    }
    /// Decode an extended interface. linux: cti_set_default_config.
    pub fn extended(id: AmbaId, devid: u32) -> Result<Self> {
        if id.0 & 0x000f_ffff != 0x000b_b922 {
            return Err(Unsupported::Identity.into());
        }
        let triggers = (devid >> 8) as u8;
        let channels = ((devid >> 16) & 15) as u8;
        if !(1..=Layout::Extended.triggers()).contains(&triggers) || channels == 0 {
            return Err(Unsupported::Geometry.into());
        }
        Ok(Self { triggers, channels })
    }
    /// Bit mask covering the implemented lines among the first 32, the
    /// only ones a [`Wiring`] can name.
    #[must_use]
    pub fn trigger_mask(self) -> u32 {
        u32::low_mask(u32::from(self.triggers.min(32)))
    }
    /// Bit mask covering all matrix channels.
    #[must_use]
    pub fn channel_mask(self) -> u16 {
        u16::low_mask(u32::from(self.channels))
    }
}

/// Connections available to this CTI owner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Wiring {
    /// Connected trigger inputs.
    pub inputs: u32,
    /// Connected trigger outputs.
    pub outputs: u32,
    /// Reserved outputs, excluded from all operations.
    pub filtered: u32,
    /// Assigned matrix channels.
    pub channels: u16,
}

impl Wiring {
    /// Validate masks against the hardware.
    pub fn validate(self, caps: Caps) -> Result<()> {
        if (self.inputs | self.outputs | self.filtered) & !caps.trigger_mask() != 0
            || self.channels == 0
            || self.channels & !caps.channel_mask() != 0
        {
            return Err(Invalid::Wiring.into());
        }
        Ok(())
    }
    /// Signal lines that may be programmed.
    #[must_use]
    pub const fn allowed(self, direction: Direction) -> u32 {
        match direction {
            Direction::Input => self.inputs,
            Direction::Output => self.outputs & !self.filtered,
        }
    }
    pub(crate) fn channel(self, ch: u8) -> Result<u16> {
        let bit = 1u16.checked_shl(u32::from(ch)).unwrap_or(0);
        if bit & self.channels == 0 {
            return Err(Invalid::Channel(ch).into());
        }
        Ok(bit)
    }
    pub(crate) fn trigger(self, d: Direction, trig: u8) -> Result<u32> {
        let bit = 1u32.checked_shl(u32::from(trig)).unwrap_or(0);
        if bit & self.allowed(d) == 0 {
            return Err(Invalid::Trigger(trig).into());
        }
        Ok(bit)
    }
}
/// Persistent route state. Matrix gates do not affect local delivery.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Routes {
    wiring: Wiring,
    inputs: [u16; 32],
    outputs: [u16; 32],
    gates: u16,
    asserted: u16,
}
impl Routes {
    /// All channels unasserted, with the assigned gates open.
    #[must_use]
    pub const fn new(wiring: Wiring) -> Self {
        Self {
            wiring,
            inputs: [0; 32],
            outputs: [0; 32],
            gates: wiring.channels,
            asserted: 0,
        }
    }
    /// Fixed connections and permissions.
    pub const fn wiring(&self) -> Wiring {
        self.wiring
    }
    /// Active matrix gates.
    pub const fn gates(&self) -> u16 {
        self.gates
    }
    /// Held application levels. Pulses are transient.
    pub const fn asserted(&self) -> u16 {
        self.asserted
    }
    /// Channels associated with a permitted trigger.
    pub fn channels(&self, d: Direction, trigger: u8) -> Result<u16> {
        self.wiring.trigger(d, trigger)?;
        Ok(self.raw(d, trigger))
    }
    pub(crate) fn raw(&self, d: Direction, trig: u8) -> u16 {
        // Lines past the wiring of an extended interface have no routes.
        match d {
            Direction::Input => &self.inputs,
            Direction::Output => &self.outputs,
        }
        .get(usize::from(trig))
        .copied()
        .unwrap_or(0)
    }
    pub(crate) fn set(&mut self, d: Direction, trig: u8, channels: u16) {
        match d {
            Direction::Input => self.inputs[usize::from(trig)] = channels,
            Direction::Output => self.outputs[usize::from(trig)] = channels,
        }
    }
    pub(crate) fn set_gates(&mut self, mask: u16) {
        self.gates = mask;
    }
    pub(crate) fn levels(&mut self, mask: u16) {
        self.asserted = mask;
    }
    /// Compute a checked channel assignment for one trigger.
    pub fn assignment(&self, d: Direction, trig: u8, ch: u8, on: bool) -> Result<u16> {
        let old = self.channels(d, trig)?;
        let bit = self.wiring.channel(ch)?;
        Ok(update(old, bit, on))
    }
}
pub(crate) const fn update(old: u16, bit: u16, on: bool) -> u16 {
    if on { old | bit } else { old & !bit }
}
