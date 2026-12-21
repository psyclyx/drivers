//! Physical trigger types common to interrupt controllers and GPIOs.
/// Physical trigger on an interrupt input.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Trigger {
    /// Rising edge.
    Rising,
    /// Falling edge.
    Falling,
    /// Both edges.
    Both,
    /// High level.
    High,
    /// Low level.
    Low,
}
impl Trigger {
    /// Convert the low four OF interrupt flags.
    pub const fn from_flags(flags: u32) -> Option<Self> {
        match flags & 15 {
            1 => Some(Self::Rising),
            2 => Some(Self::Falling),
            3 => Some(Self::Both),
            4 => Some(Self::High),
            8 => Some(Self::Low),
            _ => None,
        }
    }
    /// Does this transition or level satisfy the trigger?
    pub const fn asserted(self, old: bool, new: bool) -> bool {
        match self {
            Self::Rising => !old && new,
            Self::Falling => old && !new,
            Self::Both => old != new,
            Self::High => new,
            Self::Low => !new,
        }
    }
}
