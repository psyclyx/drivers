//! Bus clock manager votes. linux: include/soc/qcom/tcs.h BCM_TCS_CMD.

/// Largest value of either half. linux: BCM_TCS_CMD_VOTE_MASK.
pub const MAX: u32 = 0x3fff;
/// Finish a virtual clock domain: apply all votes sent for it so far.
pub const COMMIT: u32 = 1 << 30;
/// The vote counts. A clear bit withdraws the client.
pub const VALID: u32 = 1 << 29;

/// Average and peak bandwidth in units of the bus clock manager, or an
/// enable mask in `y` for managers that only switch.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Vote {
    /// Sustained bandwidth.
    pub x: u64,
    /// Peak bandwidth.
    pub y: u64,
}
impl Vote {
    /// Pack a request, saturating both halves. An empty vote loses its
    /// valid bit. linux: tcs_cmd_gen.
    #[inline]
    #[must_use]
    pub const fn encode(self, commit: bool) -> u32 {
        let valid = self.x != 0 || self.y != 0;
        self.halves() | if commit { COMMIT } else { 0 } | if valid { VALID } else { 0 }
    }
    /// Pack a request for a hardware arbiter, which wants both flags on
    /// every vote. linux: crm_cmd_gen.
    #[inline]
    #[must_use]
    pub const fn arbitrated(self) -> u32 {
        self.halves() | COMMIT | VALID
    }
    const fn halves(self) -> u32 {
        clamp(self.x) << 14 | clamp(self.y)
    }
    /// Unpack both halves.
    #[must_use]
    pub const fn decode(data: u32) -> Self {
        Self {
            x: (data >> 14 & MAX) as u64,
            y: (data & MAX) as u64,
        }
    }
}
const fn clamp(v: u64) -> u32 {
    if v > MAX as u64 { MAX } else { v as u32 }
}
