//! Dynamic boost control. linux: cs40l26.c cs40l26_dbc_config,
//! cs40l26_dbc_set, cs40l26_dbc_enable and cs40l26.h DBC control limits.
use crate::{
    Controller, Error, Result, State,
    ctrl::{BAD_CONTROL, Program, live, set},
};
use cirrus_dsp::{Register, Transport};
use hw::{Diag, Sleep, lifecycle::enter};
const FLAG: u32 = 2;
const FIELDS: [(&[u8], u32, u32); 5] = [
    (b"DBC_ENV_REL_COEF", 8_384_414, 0x007f_ffff),
    (b"DBC_RISE_HEADROOM", 1_432_204, 0x007f_ffff),
    (b"DBC_FALL_HEADROOM", 750_193, 0x007f_ffff),
    (b"DBC_TX_LVL_THRESH_FS", 839, 0x007f_ffff),
    (b"DBC_TX_LVL_HOLD_OFF_MS", 10, 1000),
];
/// Optional overrides of firmware or coefficient-file defaults.
/// Values are raw DSP control words except for the millisecond delay.
/// Omit a field to retain its current value.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Tuning {
    /// Envelope release coefficient.
    pub release: Option<u32>,
    /// Rising headroom.
    pub rise: Option<u32>,
    /// Falling headroom.
    pub fall: Option<u32>,
    /// Transmit level threshold.
    pub threshold: Option<u32>,
    /// Transmit level holdoff in milliseconds.
    pub holdoff_ms: Option<u32>,
}
impl Tuning {
    const fn words(self) -> [Option<u32>; 5] {
        [
            self.release,
            self.rise,
            self.fall,
            self.threshold,
            self.holdoff_ms,
        ]
    }
    /// Validate all supplied values against the documented limits.
    pub const fn valid(self) -> bool {
        let words = self.words();
        let mut i = 0;
        while i < words.len() {
            if let Some(value) = words[i]
                && (value < FIELDS[i].1 || value > FIELDS[i].2)
            {
                return false;
            }
            i += 1;
        }
        true
    }
}
struct Plan {
    flags: Register,
    updates: [Option<(Register, u32)>; 5],
}
impl Plan {
    fn new(p: Program<'_>, tuning: Tuning) -> Result<Self> {
        if !tuning.valid() {
            return Err(BAD_CONTROL);
        }
        let id = p.info.extension();
        let flags = p.word(id, b"FLAGS", true)?;
        let mut updates = [None; 5];
        for (i, value) in tuning.words().into_iter().enumerate() {
            if let Some(value) = value {
                let reg = p.word(id, FIELDS[i].0, true)?;
                if reg == flags || updates[..i].iter().flatten().any(|&(r, _)| r == reg) {
                    return Err(BAD_CONTROL);
                }
                updates[i] = Some((reg, value));
            }
        }
        Ok(Self { flags, updates })
    }
    async fn apply<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        io: &mut T,
        h: &H,
        enabled: bool,
    ) -> Result<()> {
        for (reg, value) in self.updates.into_iter().flatten() {
            set(io, h, reg, value).await?;
        }
        let flags = live(io.read(h, self.flags).await?)?;
        let new = if enabled { flags | FLAG } else { flags & !FLAG };
        if flags != new {
            set(io, h, self.flags, new).await?;
        }
        Ok(())
    }
}
pub(crate) async fn enable<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    p: Program<'_>,
) -> Result<()> {
    Plan::new(p, Tuning::default())?.apply(io, h, true).await
}
impl Controller<'_> {
    /// Query the DBC flag on the currently running firmware.
    pub async fn dbc_enabled<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<bool> {
        let p = self.active()?.program;
        let flags = p.word(p.info.extension(), b"FLAGS", false)?;
        Ok(live(io.read(h, flags).await?)? & FLAG != 0)
    }
    /// Check all destinations, then change the requested controls and
    /// enable bit while idle. Preserve the SVC and loop bits. A failed or
    /// interrupted write requires reset before playback.
    pub async fn set_dbc<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        tuning: Tuning,
        enabled: bool,
    ) -> Result<()> {
        let plan = Plan::new(self.ready()?.program, tuning)?;
        enter(h, &mut self.state, State::Starting);
        let r = plan.apply(io, h, enabled).await;
        self.finish(h, State::Ready, r)
    }
}
