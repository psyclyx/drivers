//! GPIO_CFG and interrupt fields.
use crate::Soc;
use gpio::{Bias, Trigger};
/// Bias field.
pub const fn pull(bias: Bias) -> u32 {
    match bias {
        Bias::None => 0,
        Bias::Down => 1,
        Bias::Up => 3,
    }
}
/// Drive field in 2 mA steps.
pub const fn drive(ma: u8) -> Option<u32> {
    if ma < 2 || ma > 16 || ma & 1 != 0 {
        None
    } else {
        Some((ma as u32 / 2) - 1)
    }
}
/// Program fields and select extended GPIO if present.
pub const fn config(old: u32, mux: u8, bias: Bias, strength: u32, oe: bool) -> u32 {
    patch(old, Some(mux), Some(bias), Some(strength), Some(oe))
}
/// Change just the selected GPIO_CFG fields. Selecting the mux enables
/// extended GPIO when present. Electrical settings alone leave it alone.
pub const fn patch(
    mut old: u32,
    mux: Option<u8>,
    bias: Option<Bias>,
    strength: Option<u32>,
    oe: Option<bool>,
) -> u32 {
    if let Some(x) = mux {
        let egpio = (old & (1 << 11)) << 1;
        old = (old & !(15 << 2)) | (((x as u32) & 15) << 2) | egpio;
    }
    if let Some(on) = oe {
        old = (old & !(1 << 9)) | ((on as u32) << 9);
    }
    if let Some(drive) = strength {
        old = (old & !(7 << 6)) | ((drive & 7) << 6);
    }
    if let Some(pull_mode) = bias {
        old = (old & !3) | pull(pull_mode);
    }
    old
}
/// Extended GPIO present in this pad. Read-only.
pub const EGPIO_PRESENT: u32 = 1 << 11;
/// The pad belongs to this TLMM. Clear means a remote owner.
pub const EGPIO_ENABLE: u32 = 1 << 12;
/// Canoe: this pad has a wake gate. Read-only.
pub const WAKE_PRESENT: u32 = 1 << 6;
/// Canoe: pass the input on to the PDC.
pub const WAKE_GATE: u32 = 1 << 7;
/// Give an extended pad to its remote owner, or take it. Pads that
/// have no other owner stay as they are.
/// linux: msm_config_group_set, MSM_PIN_CONFIG_REMOTE and _APPS.
pub const fn owner(cfg: u32, remote: bool) -> u32 {
    if cfg & EGPIO_PRESENT == 0 {
        cfg
    } else if remote {
        cfg & !EGPIO_ENABLE
    } else {
        cfg | EGPIO_ENABLE
    }
}
const fn sense(t: Trigger) -> u32 {
    match t {
        Trigger::Low => 0,
        Trigger::High => 2,
        Trigger::Rising => 6,
        Trigger::Falling => 10,
        Trigger::Both => 14,
    }
}
/// Holi: route to KPSS, enable raw status, leave masked until stale state
/// is clear.
pub const fn interrupt(old: u32, t: Trigger) -> u32 {
    route(Soc::Holi, old, t)
}
/// [`interrupt`] for either chip. KPSS is target 3, in bits 7:5 on Holi
/// and 10:8 on Canoe, which has the wake gate in between.
pub const fn route(soc: Soc, old: u32, t: Trigger) -> u32 {
    match soc {
        Soc::Holi => (old & !0xff) | 0x70 | sense(t),
        Soc::Canoe => (old & !0x71f) | 0x310 | sense(t),
    }
}
/// The static fields of the interrupt register, for readback.
pub const fn route_mask(soc: Soc) -> u32 {
    match soc {
        Soc::Holi => 0xff,
        Soc::Canoe => 0x71f | WAKE_GATE,
    }
}
