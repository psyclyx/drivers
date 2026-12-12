//! DSP core power, reset and stall (`hda-dsp.c` "DSP Core control" and
//! "Power Management" for cAVS; `mtl.c` for ACE's subsystem and primary
//! core), each a bounded, labelled wait over BAR 4.
//!
//! These are free functions over the DSP register handle: they own no
//! state (the cores' state *is* the register), so the controller, a
//! debugger or a test can drive them directly.

use core::time::Duration;
use hw::wait::{self, Bound};
use hw::{Diag, Mmio, Reg, Sleep};

use crate::ctrl::Timeouts;
use crate::error::{Error, Fault, Result, Wait};
use crate::quirks::ChipInfo;
use crate::regs::{
    Adspi, Dsp2cxctl, HDA_DSP_REG_ADSPCS, HDA_DSP_REG_ADSPIC, HFINTIPPTR_PTR_MASK, Hfdsscs,
    Hfpwrctl, Hfpwrsts, Hipcctl, IrqInten, MTL_DSP_REG_HFHIPCIE, MTL_DSP2CXCTL_PRIMARY_CORE,
    MTL_HFDSSCS, MTL_HFINTIPPTR,
};

/// `snd_sof_dsp_update_bits()`: read, change `mask` to `value`, write if
/// different. All ones is the device gone.
pub fn update32<M: Mmio>(regs: &M, reg: Reg<u32>, mask: u32, value: u32) -> Result<u32> {
    let old = regs.read(reg);
    if old == u32::MAX {
        return Err(Error::Gone);
    }
    let new = (old & !mask) | (value & mask);
    if new != old {
        regs.write(reg, new);
    }
    Ok(new)
}

const fn raw<T>(r: Reg<T>) -> Reg<u32> {
    Reg::new(r.offset)
}

fn adspcs<M: Mmio>(dsp: &M) -> Result<u32> {
    match dsp.read(HDA_DSP_REG_ADSPCS).0 {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

/// Poll a raw register under `bound` until `(v & mask) == want`.
async fn wait_masked<H, M>(
    hal: &H,
    what: Wait,
    dsp: &M,
    reg: Reg<u32>,
    mask: u32,
    want: u32,
    bound: Bound,
) -> Result<u32>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    wait::until(hal, what, bound, || match dsp.read(reg) {
        u32::MAX => Some(Err(Error::Gone)),
        v if v & mask == want => Some(Ok(v)),
        _ => None,
    })
    .await?
}

/// The `ADSPCS` mask of `field` for `cores` (`HDA_DSP_ADSPCS_*_MASK(cm)`).
#[must_use]
pub const fn cores_field(shift: u32, cores: u8) -> u32 {
    (cores as u32) << shift
}

/// `hda_dsp_core_is_enabled()`: every core of `cores` powered (`CPA` and
/// `SPA`), out of reset and running.
#[must_use]
pub const fn cores_enabled(adspcs: u32, cores: u8) -> bool {
    let cpa = cores_field(24, cores);
    let spa = cores_field(16, cores);
    adspcs & cpa == cpa
        && adspcs & spa == spa
        && adspcs & cores_field(0, cores) == 0
        && adspcs & cores_field(8, cores) == 0
}

/// Is any host-managed core enabled (`hda_dsp_core_is_enabled()` on the
/// chip's mask, as `hda_dsp_pre_fw_run()` asks)?
pub fn is_enabled<M: Mmio>(dsp: &M, cores: u8) -> Result<bool> {
    Ok(cores_enabled(adspcs(dsp)?, cores))
}

/// `hda_dsp_core_reset_enter()`.
async fn reset_enter<H, M>(hal: &H, dsp: &M, cores: u8, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    let reset = cores_field(0, cores);
    update32(dsp, raw(HDA_DSP_REG_ADSPCS), reset, reset)?;
    wait_masked(
        hal,
        Wait::CoreReset(cores),
        dsp,
        raw(HDA_DSP_REG_ADSPCS),
        reset,
        reset,
        t.core,
    )
    .await?;
    // "has core entered reset ?"
    let v = adspcs(dsp)?;
    if v & reset != reset {
        return Err(Fault::ResetEnter { adspcs: v }.into());
    }
    Ok(())
}

/// `hda_dsp_core_reset_leave()`.
async fn reset_leave<H, M>(hal: &H, dsp: &M, cores: u8, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    let crst = cores_field(0, cores);
    update32(dsp, raw(HDA_DSP_REG_ADSPCS), crst, 0)?;
    wait_masked(
        hal,
        Wait::CoreUnreset(cores),
        dsp,
        raw(HDA_DSP_REG_ADSPCS),
        crst,
        0,
        t.core,
    )
    .await?;
    let v = adspcs(dsp)?;
    if v & crst != 0 {
        return Err(Fault::ResetLeave { adspcs: v }.into());
    }
    Ok(())
}

/// `hda_dsp_core_stall_reset()`: stall, then reset.
pub async fn stall_reset<H, M>(hal: &H, dsp: &M, cores: u8, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    let stall = cores_field(8, cores);
    update32(dsp, raw(HDA_DSP_REG_ADSPCS), stall, stall)?;
    reset_enter(hal, dsp, cores, t).await
}

/// `icl_dsp_core_stall()`: stall only.
pub fn stall<M: Mmio>(dsp: &M, cores: u8) -> Result<()> {
    let stall = cores_field(8, cores);
    update32(dsp, raw(HDA_DSP_REG_ADSPCS), stall, stall).map(|_| ())
}

/// `hda_dsp_core_run()`: leave reset, unstall, check the cores run; on
/// failure stall and reset them again ("DSP start core failed").
pub async fn run<H, M>(hal: &H, dsp: &M, cores: u8, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    reset_leave(hal, dsp, cores, t).await?;
    update32(dsp, raw(HDA_DSP_REG_ADSPCS), cores_field(8, cores), 0)?;
    let v = adspcs(dsp)?;
    if !cores_enabled(v, cores) {
        hw::ignore(
            hal,
            Wait::CoreReset(cores),
            stall_reset(hal, dsp, cores, t).await,
        );
        return Err(Fault::CoreStart { adspcs: v }.into());
    }
    Ok(())
}

/// `hda_dsp_core_power_up()`: set `SPA`, wait for `CPA`, check it (the
/// caller has already restricted `cores` to the host-managed ones).
pub async fn power_up<H, M>(hal: &H, dsp: &M, cores: u8, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    if cores == 0 {
        return Ok(());
    }
    let spa = cores_field(16, cores);
    let cpa = cores_field(24, cores);
    update32(dsp, raw(HDA_DSP_REG_ADSPCS), spa, spa)?;
    wait_masked(
        hal,
        Wait::CorePowerUp(cores),
        dsp,
        raw(HDA_DSP_REG_ADSPCS),
        cpa,
        cpa,
        t.core,
    )
    .await?;
    let v = adspcs(dsp)?;
    if v & cpa != cpa {
        return Err(Fault::PowerUp { adspcs: v }.into());
    }
    Ok(())
}

/// `hda_dsp_core_power_down()`: clear `SPA`, wait for `CPA` to clear.
async fn power_down<H, M>(hal: &H, dsp: &M, cores: u8, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    let cpa = cores_field(24, cores);
    update32(dsp, raw(HDA_DSP_REG_ADSPCS), cores_field(16, cores), 0)?;
    wait_masked(
        hal,
        Wait::CorePowerDown(cores),
        dsp,
        raw(HDA_DSP_REG_ADSPCS),
        cpa,
        0,
        t.core_down,
    )
    .await
    .map(|_| ())
}

/// `hda_dsp_enable_core()`: power up and run `cores` (restricted to the
/// host-managed ones) unless they already run.
pub async fn enable<H, M>(hal: &H, dsp: &M, chip: &ChipInfo, cores: u8, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    let cores = cores & chip.host_managed_cores_mask;
    if cores == 0 || is_enabled(dsp, cores)? {
        return Ok(());
    }
    power_up(hal, dsp, cores, t).await?;
    run(hal, dsp, cores, t).await
}

/// `hda_dsp_core_reset_power_down()`: stall and reset, power down, and
/// check the cores are off.
pub async fn reset_power_down<H, M>(
    hal: &H,
    dsp: &M,
    chip: &ChipInfo,
    cores: u8,
    t: &Timeouts,
) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    let cores = cores & chip.host_managed_cores_mask;
    if cores == 0 {
        return Ok(());
    }
    stall_reset(hal, dsp, cores, t).await?;
    power_down(hal, dsp, cores, t).await?;
    let v = adspcs(dsp)?;
    if cores_enabled(v, cores) {
        return Err(Fault::CoreStillOn { adspcs: v }.into());
    }
    Ok(())
}

/// `hda_dsp_ipc_int_enable()` / `_disable()`: the IPC `BUSY`/`DONE`
/// interrupts and `ADSPIC.IPC`.
pub fn cavs_ipc_interrupts<M: Mmio>(dsp: &M, chip: &ChipInfo, on: bool) -> Result<()> {
    let both = Hipcctl::BUSY.mask() | Hipcctl::DONE.mask();
    let ipc = Adspi::IPC.mask();
    if on {
        update32(dsp, raw(chip.ipc.ctl()), both, both)?;
        update32(dsp, raw(HDA_DSP_REG_ADSPIC), ipc, ipc)?;
    } else {
        update32(dsp, raw(HDA_DSP_REG_ADSPIC), ipc, 0)?;
        update32(dsp, raw(chip.ipc.ctl()), both, 0)?;
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// ACE
// ---------------------------------------------------------------------------

/// `mtl_dsp_is_enabled()`: `HFDSSCS.CPA`.
pub fn ace_subsystem_on<M: Mmio>(dsp: &M) -> Result<bool> {
    match dsp.read(MTL_HFDSSCS) {
        v if v.is_all_ones() => Err(Error::Gone),
        v => Ok(v.is_set(Hfdsscs::CPA)),
    }
}

/// `mtl_dsp_primary_core_is_enabled()`.
pub fn ace_primary_on<M: Mmio>(dsp: &M) -> Result<bool> {
    match dsp.read(MTL_DSP2CXCTL_PRIMARY_CORE) {
        v if v.is_all_ones() => Err(Error::Gone),
        v => Ok(v.is_set(Dsp2cxctl::CPA)),
    }
}

/// `mtl_dsp_core_power_up()` for the primary core: owner = host, `SPA`,
/// the settle delay ("unstable CPA read (1 then 0 then 1)"), wait `CPA`.
pub async fn ace_primary_up<H, M>(hal: &H, dsp: &M, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    if ace_primary_on(dsp)? {
        return Ok(());
    }
    let r = raw(MTL_DSP2CXCTL_PRIMARY_CORE);
    update32(dsp, r, Dsp2cxctl::OSEL.mask(), 2 << 24)?;
    update32(dsp, r, Dsp2cxctl::SPA.mask(), Dsp2cxctl::SPA.mask())?;
    hal.sleep(t.spa_settle).await;
    let cpa = Dsp2cxctl::CPA.mask();
    wait_masked(hal, Wait::PrimaryCore, dsp, r, cpa, cpa, t.core).await?;
    Ok(())
}

/// `mtl_dsp_core_power_down()` for the primary core.
pub async fn ace_primary_down<H, M>(hal: &H, dsp: &M, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    if !ace_primary_on(dsp)? {
        return Ok(());
    }
    let r = raw(MTL_DSP2CXCTL_PRIMARY_CORE);
    update32(dsp, r, Dsp2cxctl::SPA.mask(), 0)?;
    hal.sleep(t.spa_settle).await;
    wait_masked(
        hal,
        Wait::PrimaryCore,
        dsp,
        r,
        Dsp2cxctl::CPA.mask(),
        0,
        t.core_down,
    )
    .await?;
    Ok(())
}

/// `mtl_power_down_dsp()`: the primary core, then the subsystem.
pub async fn ace_power_down<H, M>(hal: &H, dsp: &M, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    ace_primary_down(hal, dsp, t).await?;
    let r = raw(MTL_HFDSSCS);
    update32(dsp, r, Hfdsscs::SPA.mask(), 0)?;
    hal.sleep(t.spa_settle).await;
    wait_masked(hal, Wait::Subsystem, dsp, r, Hfdsscs::CPA.mask(), 0, t.core).await?;
    Ok(())
}

/// `mtl_dsp_pre_fw_run()`'s power-up half: the DSP subsystem on, then
/// the gated DSP-0 domain (`pwrctl`/`pwrsts`: `MTL_HFPWRCTL` or
/// `PTL_HFPWRCTL2`).
pub async fn ace_power_up<H, M>(
    hal: &H,
    dsp: &M,
    pwrctl: Reg<Hfpwrctl>,
    pwrsts: Reg<Hfpwrsts>,
    t: &Timeouts,
) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    let r = raw(MTL_HFDSSCS);
    update32(dsp, r, Hfdsscs::SPA.mask(), Hfdsscs::SPA.mask())?;
    hal.sleep(t.spa_settle).await;
    let cpa = Hfdsscs::CPA.mask();
    wait_masked(hal, Wait::Subsystem, dsp, r, cpa, cpa, t.core).await?;
    let bit = Hfpwrctl::WPDSPHPXPG.mask();
    update32(dsp, raw(pwrctl), bit, bit)?;
    hal.sleep(t.spa_settle).await;
    let pgs = Hfpwrsts::DSPHPXPGS.mask();
    wait_masked(hal, Wait::PowerDomain, dsp, raw(pwrsts), pgs, pgs, t.core).await?;
    Ok(())
}

/// `mtl_enable_interrupts()`: the host IPC and SoundWire enables at the
/// interrupt IP pointer, then `HfHIPCIE`, each read back.
pub async fn ace_interrupts<H, M>(hal: &H, dsp: &M, on: bool, t: &Timeouts) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    let ptr = dsp.read(MTL_HFINTIPPTR);
    if ptr == u32::MAX {
        return Err(Error::Gone);
    }
    let at = Reg::<u32>::new((ptr & HFINTIPPTR_PTR_MASK) as usize);
    let mask = IrqInten::HOST_IPC.mask() | IrqInten::SOUNDWIRE.mask();
    let val = if on { mask } else { 0 };
    update32(dsp, at, mask, val)?;
    wait_masked(hal, Wait::IrqEnable, dsp, at, mask, val, t.core).await?;
    let r = raw(MTL_DSP_REG_HFHIPCIE);
    let val = u32::from(on);
    update32(dsp, r, 1, val)?;
    wait_masked(hal, Wait::IrqEnable, dsp, r, 1, val, t.core).await?;
    Ok(())
}

/// `mtl_enable_ipc_interrupts()` / `mtl_disable_ipc_interrupts()`.
pub fn ace_ipc_interrupts<M: Mmio>(dsp: &M, chip: &ChipInfo, on: bool) -> Result<()> {
    let both = Hipcctl::BUSY.mask() | Hipcctl::DONE.mask();
    update32(dsp, raw(chip.ipc.ctl()), both, if on { both } else { 0 }).map(|_| ())
}

/// Sleep `d` unless it is zero (a fixed delay from [`Timeouts`]).
pub async fn delay<H: Sleep + ?Sized>(hal: &H, d: Duration) {
    if !d.is_zero() {
        hal.sleep(d).await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn enabled_needs_all_four_conditions() {
        let on = cores_field(24, 1) | cores_field(16, 1);
        assert!(cores_enabled(on, 1));
        assert!(!cores_enabled(on | 1, 1));
        assert!(!cores_enabled(on | (1 << 8), 1));
        assert!(!cores_enabled(cores_field(16, 1), 1));
        assert!(cores_enabled(on | cores_field(0, 2), 1));
        assert!(!cores_enabled(on, 3));
    }

    proptest! {
        #[test]
        fn cores_enabled_is_per_core_conjunction(v in any::<u32>(), cores in 1u8..) {
            let per_core = (0..8).filter(|i| cores & (1 << i) != 0).all(|i| cores_enabled(v, 1 << i));
            prop_assert_eq!(cores_enabled(v, cores), per_core);
        }
    }
}
