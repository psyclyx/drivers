//! Large-signal calibration. linux: cs40l26-sysfs.c
//! ls_calibration_results_show, ls_calibration_results_store,
//! cs40l26-tables.c cs40l26_ls_cal_params.
//!
//! Take a profile from successful calibration firmware, retain it with
//! its load identity in the caller, then install it in matching playback
//! firmware. The two algorithms have distinct layouts and field names.
use super::{DATA_MASK, sample};
use crate::{
    Controller, Error, Fault, Result, State,
    ctrl::{BAD_CONTROL, Program, live, set},
    wire::algorithm::{EP, LS},
};
use cirrus_dsp::{Register, Transport};
use hw::{Diag, Sleep, lifecycle::enter};

/// Number of unpacked result words, including both two-word gains.
pub const WORDS: usize = 47;
const STATUS: &[u8] = b"STATE_CAL_RETURN_CODE";
const TEMPERATURE: &[u8] = b"PARAMS_TEMPERATURE";

/// One calibrated field in hardware order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Field {
    /// XM symbol in the LS algorithm.
    pub measured: &'static [u8],
    /// Corresponding EP symbol, absent for measurement-only results.
    pub playback: Option<&'static [u8]>,
    /// Size of this field in 24-bit words.
    pub words: u8,
}
const fn field(measured: &'static [u8], playback: Option<&'static [u8]>, words: u8) -> Field {
    Field {
        measured,
        playback,
        words,
    }
}
/// Open- and closed-loop measurements, two complex pole/zero sets,
/// their gains and the measured temperature.
pub const FIELDS: [Field; 45] = [
    field(
        b"STATE_OL_RESULTS_REDC",
        Some(b"TA_TEMP_EST_INITIAL_REDC"),
        1,
    ),
    field(b"STATE_OL_RESULTS_LE", None, 1),
    field(b"STATE_OL_RESULTS_F0", None, 1),
    field(b"STATE_OL_RESULTS_RES", None, 1),
    field(b"STATE_OL_RESULTS_Q", None, 1),
    field(b"STATE_CL_RESULTS_REDC", None, 1),
    field(b"STATE_CL_RESULTS_LE", None, 1),
    field(b"STATE_CL_RESULTS_F0", None, 1),
    field(b"STATE_CL_RESULTS_RES", None, 1),
    field(b"STATE_CL_RESULTS_Q", None, 1),
    field(b"STATE_OL_ZPK_BQ1Z1_REAL", Some(b"FF_SVC_OL_ZP1_REAL"), 1),
    field(b"STATE_OL_ZPK_BQ1Z1_IMAG", Some(b"FF_SVC_OL_ZP1_IMAG"), 1),
    field(b"STATE_OL_ZPK_BQ1Z2_REAL", Some(b"FF_SVC_OL_ZP2_REAL"), 1),
    field(b"STATE_OL_ZPK_BQ1Z2_IMAG", Some(b"FF_SVC_OL_ZP2_IMAG"), 1),
    field(b"STATE_OL_ZPK_BQ1P1_REAL", Some(b"FF_SVC_OL_ZP3_REAL"), 1),
    field(b"STATE_OL_ZPK_BQ1P1_IMAG", Some(b"FF_SVC_OL_ZP3_IMAG"), 1),
    field(b"STATE_OL_ZPK_BQ1P2_REAL", Some(b"FF_SVC_OL_ZP4_REAL"), 1),
    field(b"STATE_OL_ZPK_BQ1P2_IMAG", Some(b"FF_SVC_OL_ZP4_IMAG"), 1),
    field(b"STATE_OL_ZPK_BQ2Z1_REAL", Some(b"FF_SVC_OL_ZP5_REAL"), 1),
    field(b"STATE_OL_ZPK_BQ2Z1_IMAG", Some(b"FF_SVC_OL_ZP5_IMAG"), 1),
    field(b"STATE_OL_ZPK_BQ2Z2_REAL", Some(b"FF_SVC_OL_ZP6_REAL"), 1),
    field(b"STATE_OL_ZPK_BQ2Z2_IMAG", Some(b"FF_SVC_OL_ZP6_IMAG"), 1),
    field(b"STATE_OL_ZPK_BQ2P1_REAL", Some(b"FF_SVC_OL_ZP7_REAL"), 1),
    field(b"STATE_OL_ZPK_BQ2P1_IMAG", Some(b"FF_SVC_OL_ZP7_IMAG"), 1),
    field(b"STATE_OL_ZPK_BQ2P2_REAL", Some(b"FF_SVC_OL_ZP8_REAL"), 1),
    field(b"STATE_OL_ZPK_BQ2P2_IMAG", Some(b"FF_SVC_OL_ZP8_IMAG"), 1),
    field(b"STATE_OL_ZPK_GAIN", Some(b"FF_SVC_OL_K"), 2),
    field(b"STATE_CL_ZPK_BQ1Z1_REAL", Some(b"FF_SVC_CL_ZP1_REAL"), 1),
    field(b"STATE_CL_ZPK_BQ1Z1_IMAG", Some(b"FF_SVC_CL_ZP1_IMAG"), 1),
    field(b"STATE_CL_ZPK_BQ1Z2_REAL", Some(b"FF_SVC_CL_ZP2_REAL"), 1),
    field(b"STATE_CL_ZPK_BQ1Z2_IMAG", Some(b"FF_SVC_CL_ZP2_IMAG"), 1),
    field(b"STATE_CL_ZPK_BQ1P1_REAL", Some(b"FF_SVC_CL_ZP3_REAL"), 1),
    field(b"STATE_CL_ZPK_BQ1P1_IMAG", Some(b"FF_SVC_CL_ZP3_IMAG"), 1),
    field(b"STATE_CL_ZPK_BQ1P2_REAL", Some(b"FF_SVC_CL_ZP4_REAL"), 1),
    field(b"STATE_CL_ZPK_BQ1P2_IMAG", Some(b"FF_SVC_CL_ZP4_IMAG"), 1),
    field(b"STATE_CL_ZPK_BQ2Z1_REAL", Some(b"FF_SVC_CL_ZP5_REAL"), 1),
    field(b"STATE_CL_ZPK_BQ2Z1_IMAG", Some(b"FF_SVC_CL_ZP5_IMAG"), 1),
    field(b"STATE_CL_ZPK_BQ2Z2_REAL", Some(b"FF_SVC_CL_ZP6_REAL"), 1),
    field(b"STATE_CL_ZPK_BQ2Z2_IMAG", Some(b"FF_SVC_CL_ZP6_IMAG"), 1),
    field(b"STATE_CL_ZPK_BQ2P1_REAL", Some(b"FF_SVC_CL_ZP7_REAL"), 1),
    field(b"STATE_CL_ZPK_BQ2P1_IMAG", Some(b"FF_SVC_CL_ZP7_IMAG"), 1),
    field(b"STATE_CL_ZPK_BQ2P2_REAL", Some(b"FF_SVC_CL_ZP8_REAL"), 1),
    field(b"STATE_CL_ZPK_BQ2P2_IMAG", Some(b"FF_SVC_CL_ZP8_IMAG"), 1),
    field(b"STATE_CL_ZPK_GAIN", Some(b"FF_SVC_CL_K"), 2),
    field(b"STATE_TEMPERATURE", Some(b"TA_TEMP_EST_INITIAL_TEMP"), 1),
];

/// Firmware result checked before exposing calibration data.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// A full result is available.
    Ready,
    /// Calculation still running.
    Running,
    /// Determinant failure.
    Determinant,
    /// Root finding failed.
    Roots,
    /// Saturation.
    Saturation,
    /// Second-stage frequency failure.
    Frequency,
    /// Unrecognized firmware result.
    Unknown(u32),
}
impl Status {
    /// Decode STATE_CAL_RETURN_CODE.
    pub const fn decode(raw: u32) -> Self {
        match raw {
            0 => Self::Ready,
            1 => Self::Running,
            2 => Self::Determinant,
            3 => Self::Roots,
            4 => Self::Saturation,
            5 => Self::Frequency,
            n => Self::Unknown(n),
        }
    }
}

/// All calibration results in LS order. No firmware addresses are stored.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Profile([u32; WORDS]);
impl Profile {
    /// Validate a previously saved result from the same load and firmware.
    /// The caller supplies trusted calibration and verifies load identity.
    pub fn new(words: [u32; WORDS]) -> Result<Self> {
        if words.iter().any(|&v| v > DATA_MASK) {
            return Err(BAD_CONTROL);
        }
        Ok(Self(words))
    }
    /// Borrow the complete result for persistence by the caller.
    pub const fn words(&self) -> &[u32; WORDS] {
        &self.0
    }
    /// Iterate the named results, grouping each two-word gain together.
    pub fn fields(&self) -> impl Iterator<Item = (Field, &[u32])> {
        FIELDS.into_iter().scan(self.0.as_slice(), |rest, f| {
            let (current, tail) = rest.split_at(usize::from(f.words));
            *rest = tail;
            Some((f, current))
        })
    }
}

/// Resolve every address before an EP reinitialization request. A missing
/// or overlapping destination must leave the old coefficients intact.
fn addresses(p: Program<'_>, playback: bool, guard: Register) -> Result<[Option<Register>; WORDS]> {
    let mut regs = [None; WORDS];
    let mut i = 0;
    for field in FIELDS {
        let words = usize::from(field.words);
        let target = if playback {
            field.playback
        } else {
            Some(field.measured)
        };
        if let Some(name) = target {
            let base = p.array(
                if playback { EP } else { LS },
                name,
                u32::from(field.words),
                playback,
            )?;
            for n in 0..words {
                let reg = base.at(n, 4);
                if reg == guard || regs[..i + n].contains(&Some(reg)) {
                    return Err(BAD_CONTROL);
                }
                regs[i + n] = Some(reg);
            }
        }
        i += words;
    }
    Ok(regs)
}
async fn check<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    status: Register,
) -> Result<()> {
    let raw = sample(io, h, status).await?;
    if Status::decode(raw) != Status::Ready {
        return Err(Error::Device(Fault::Load(raw)));
    }
    Ok(())
}
impl Controller<'_> {
    /// Programmed LS temperature word in firmware units.
    pub async fn load_temperature<
        T: Transport<Error = Error> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<u32> {
        sample(
            io,
            h,
            self.calibration_program()?.word(LS, TEMPERATURE, false)?,
        )
        .await
    }
    /// Configure the ambient temperature word before calibration.
    /// If interrupted, quiesce the bus and reread the value.
    pub async fn set_load_temperature<
        T: Transport<Error = Error> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        io: &mut T,
        h: &H,
        value: u32,
    ) -> Result<()> {
        let reg = self.calibration_program()?.word(LS, TEMPERATURE, true)?;
        if value > DATA_MASK {
            return Err(BAD_CONTROL);
        }
        set(io, h, reg, value).await
    }
    /// Read the calibration status after consuming the completion event.
    pub async fn load_status<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<Status> {
        let reg = self.calibration_program()?.word(LS, STATUS, false)?;
        Ok(Status::decode(sample(io, h, reg).await?))
    }
    /// Collect all measured values after a successful load calibration.
    /// Confirm status on either side of the snapshot.
    pub async fn load_profile<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<Profile> {
        let p = self.calibration_program()?;
        let status = p.word(LS, STATUS, false)?;
        check(io, h, status).await?;
        let regs = addresses(p, false, status)?;
        let mut words = [0; WORDS];
        for (dst, reg) in words.iter_mut().zip(regs) {
            *dst = sample(io, h, reg.ok_or(BAD_CONTROL)?).await?;
        }
        check(io, h, status).await?;
        Ok(Profile(words))
    }
    /// Reinitialize EP and install the runtime subset of a profile.
    /// This operation requires idle playback firmware. A failed or
    /// cancelled install requires reset before using the actuator.
    pub async fn apply_profile<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        profile: &Profile,
    ) -> Result<()> {
        let p = self.haptics()?;
        let cfg = p.word(EP, b"CFG", true)?;
        let registers = addresses(p, true, cfg)?;
        let old = live(io.read(h, cfg).await?)?;
        enter(h, &mut self.state, State::Starting);
        let r = async {
            // The EP algorithm owns the reinitialization bit once set.
            io.write(h, cfg, old | 4).await?;
            for (reg, &value) in registers.into_iter().zip(profile.words()) {
                if let Some(reg) = reg {
                    set(io, h, reg, value).await?;
                }
            }
            Ok(())
        }
        .await;
        self.finish(h, State::Ready, r)
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(46)]
fn mapping_extents() {
    let mut total = 0;
    let mut installed = 0;
    for field in FIELDS {
        assert!(field.words == 1 || field.words == 2);
        total += usize::from(field.words);
        assert!(total <= WORDS);
        if field.playback.is_some() {
            installed += usize::from(field.words);
        }
    }
    assert_eq!(total, WORDS);
    assert_eq!(installed, 38);
}
