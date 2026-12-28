//! SDCC CM_DLL training and HS400 strobe calibration. Linux
//! `msm_init_cm_dll`, `msm_config_cm_dll_phase`, `sdhci_msm_execute_tuning`,
//! `sdhci_msm_hs400_dll_calibration` in `sdhci-msm.c`.

use hw::{DmaBuffer, Fence, Field, Hal, Mmio, wait};

use super::{Msm, Resources, clock, read, regs as r, update};
use crate::card::{Card, ops};
use crate::wire::cmd::{Command, RespType, opcode};
use crate::{CmdError, Controller, DataError, Error, Fault, Invalid, Result, Timing, Wait};

/// Process-specific tuning words in SDCC register order. Override only
/// with trim values appropriate to the controller instance.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DllConfig {
    /// DLL_CONFIG. Reset and power down are controlled separately.
    pub config: u32,
    /// DLL_CONFIG_2, or `None` to retain the hardware trim.
    pub config2: Option<u32>,
    /// DLL_CONFIG_3 on revisions with the 7 nm DLL.
    pub config3: u32,
    /// DLL_USR_CTL on revisions with the 7 nm DLL.
    pub user: u32,
    /// DDR_CONFIG.
    pub ddr: u32,
    /// Only the low half of `config` is a setting. It is ORed into the
    /// register and the rest of DLL_CONFIG keeps its hardware value.
    /// linux: `msm_init_cm_dll` with a `qcom,dll-hsr-list`.
    pub merge: bool,
}
impl DllConfig {
    /// Linux POR values including bias and fine tuning for 7 nm.
    pub const POR: Self = Self {
        config: 0x6007_642c,
        config2: None,
        config3: 0x10,
        user: 0x10800 | 1 << 26 | 1 << 27 | 1 << 29,
        ddr: 0x8004_0873,
        merge: false,
    };
    /// SD slot of the OnePlus 15, `qcom,dll-hsr-list` of
    /// `sdhci@8804000`. The vendor driver never applies the list's
    /// DLL_CONFIG_2 word, which is zero.
    pub const SM8850_SD: Self = Self {
        config: 0x0007_442c,
        config2: None,
        config3: 0x10,
        user: 0x2941_06c0,
        ddr: 0x8004_0868,
        merge: true,
    };
}

/// DLL_CONFIG_3 for revision 0x71 and later. The low byte follows the
/// source clock. linux: `msm_init_cm_dll`, `uses_tassadar_dll`.
#[must_use]
pub const fn band(config3: u32, core_hz: u32) -> u32 {
    config3 & !0xff | if core_hz < 150_000_000 { 0x08 } else { 0x10 }
}

/// Rounded number of MCLK cycles per four or eight cycles of the 19.2 MHz
/// reference. Refuse values that do not fit the feedback field.
#[must_use]
pub const fn feedback_count(hz: u32, eight: bool) -> Option<u8> {
    let n = (hz as u64 * if eight { 8 } else { 4 } + 9_600_000) / 19_200_000;
    if n == 0 || n > 255 {
        None
    } else {
        Some(n as u8)
    }
}

/// Linux `msm_find_most_appropriate_phase`. Each set bit is a valid tap.
/// The longest run may cross phase 15. Ties favour the lowest start index.
/// Pick the last tap of the first three quarters, or the only tap.
#[must_use]
pub const fn choose_phase(good: u16) -> Option<u8> {
    if good == 0 {
        return None;
    }
    let (mut best, mut longest) = (0, 0);
    let mut start = 0;
    while start < 16 {
        let len = good.rotate_right(start).trailing_ones();
        if len > longest {
            best = start;
            longest = len;
        }
        start += 1;
    }
    let offset = (longest * 3 / 4).saturating_sub(1);
    Some(((best + offset) & 15) as u8)
}

pub(super) fn cdr<M: Mmio>(m: &M, enabled: bool) {
    let old = m.read(r::DLL_CONFIG);
    let new =
        (old & !(r::CDR_EN | r::CDR_EXT_EN)) | if enabled { r::CDR_EN } else { r::CDR_EXT_EN };
    if old != u32::MAX && new != old {
        m.write(r::DLL_CONFIG, new);
    }
}

pub(super) fn needs_tuning<M: Mmio, D: DmaBuffer, R: Resources>(
    c: &Controller<M, D, Msm<R>>,
) -> bool {
    (c.timing == Timing::UhsSdr50 && c.info.sdr50_needs_tuning)
        || (matches!(c.timing, Timing::UhsSdr104 | Timing::MmcHs200)
            && c.actual_clock > clock::DLL_THRESHOLD
            && !c.ios.enhanced_strobe)
}

async fn init<M: Mmio, D: DmaBuffer, R: Resources, H: Hal>(
    c: &Controller<M, D, Msm<R>>,
    h: &H,
) -> Result<()> {
    let m = &c.regs;
    let trim = c.platform.dll;
    let t = &c.platform.timeouts;
    update(m, r::DLL_CONFIG, r::CK_OUT_EN, 0)?;
    let cfg2 = match trim.config2 {
        Some(value) => value,
        None => read(m, r::DLL_CONFIG_2)?,
    };
    let count = feedback_count(c.actual_clock, cfg2 & r::FLL_CYCLE_CNT != 0)
        .ok_or(Invalid::Clock(c.actual_clock))?;
    let cfg2 = (cfg2 & !(r::DDR_CAL_EN | 0xff << 10)) | r::DLL_CLOCK_DISABLE;
    m.write(r::DLL_CONFIG_2, cfg2);
    update(m, r::DLL_CONFIG, r::DLL_RST, r::DLL_RST)?;
    update(m, r::DLL_CONFIG, r::DLL_PDN, r::DLL_PDN)?;
    if matches!(c.platform.revision & 0xff, 0x6e | 0x71 | 0x72) {
        m.write(r::DLL_CONFIG_3, trim.config3);
        m.write(r::DLL_USR_CTL, trim.user);
    }
    m.write(r::DDR_CONFIG, trim.ddr);
    let cfg2 = cfg2 | u32::from(count) << 10;
    m.write(r::DLL_CONFIG_2, cfg2);
    h.fence(Fence::Full);
    wait::delay(h, t.feedback).await;
    let base = if trim.merge {
        read(m, r::DLL_CONFIG)? | trim.config & 0xffff
    } else {
        trim.config
    } & !(r::DLL_RST | r::DLL_PDN);
    m.write(r::DLL_CONFIG, base | r::DLL_RST | r::DLL_PDN);
    if c.platform.revision & 0xff >= 0x71 {
        m.write(r::DLL_USR_CTL, DllConfig::POR.user);
        let config3 = read(m, r::DLL_CONFIG_3)?;
        m.write(r::DLL_CONFIG_3, band(config3, c.platform.core_hz));
    }
    h.fence(Fence::Full);
    wait::delay(h, t.asserted).await;
    for state in [r::DLL_PDN, 0, r::DLL_RST, 0] {
        m.write(r::DLL_CONFIG, base | state);
    }
    m.write(r::DLL_CONFIG_2, cfg2 & !r::DLL_CLOCK_DISABLE);
    let base = if trim.merge {
        m.write(r::DLL_CONFIG, base | r::DLL_EN);
        base | r::DLL_EN
    } else {
        base
    };
    h.fence(Fence::Full);
    wait::delay(h, t.release).await;
    m.write(r::DLL_CONFIG, base | r::CK_OUT_EN);
    wait::bit(
        h,
        Wait::DllLock,
        m,
        r::DLL_STATUS,
        Field::bit(7),
        true,
        t.dll,
    )
    .await?;
    Ok(())
}

async fn set_phase<M: Mmio, D: DmaBuffer, R: Resources, H: Hal>(
    c: &Controller<M, D, Msm<R>>,
    h: &H,
    phase: u8,
) -> Result<()> {
    let m = &c.regs;
    let timeout = c.platform.timeouts.dll;
    update(
        m,
        r::DLL_CONFIG,
        r::CDR_EN | r::CK_OUT_EN | r::CDR_EXT_EN | r::DLL_EN,
        r::CDR_EXT_EN | r::DLL_EN,
    )?;
    wait::bit(
        h,
        Wait::DllOutput { enabled: false },
        m,
        r::DLL_CONFIG,
        Field::bit(18),
        false,
        timeout,
    )
    .await?;
    let gray = phase ^ (phase >> 1);
    update(m, r::DLL_CONFIG, r::CDR_SELEXT, u32::from(gray) << 20)?;
    update(m, r::DLL_CONFIG, r::CK_OUT_EN, r::CK_OUT_EN)?;
    wait::bit(
        h,
        Wait::DllOutput { enabled: true },
        m,
        r::DLL_CONFIG,
        Field::bit(18),
        true,
        timeout,
    )
    .await?;
    update(m, r::DLL_CONFIG, r::CDR_EN | r::CDR_EXT_EN, r::CDR_EN)
}

// mmc_send_tuning. An electrically bad sample invalidates only that tap.
// Transport, removal and DMA setup errors still terminate the sweep.
async fn sample<M: Mmio, D: DmaBuffer, R: Resources, H: Hal, S: DmaBuffer>(
    c: &mut Controller<M, D, Msm<R>>,
    h: &H,
    card: &Card,
    scratch: &mut S,
) -> Result<bool> {
    let pattern = crate::wire::tuning::words(c.ios.bus_width).ok_or(Invalid::BusWidth)?;
    let op = if card.is_sd() {
        opcode::SEND_TUNING_BLOCK
    } else {
        opcode::SEND_TUNING_BLOCK_HS200
    };
    let cmd = Command::new(op, 0, RespType::R1);
    let len = core::mem::size_of_val(pattern) as u16;
    match ops::read_reg(c, h, card, cmd, None, scratch, len).await {
        Ok(()) => Ok(pattern
            .iter()
            .enumerate()
            .all(|(i, v)| scratch.read_u32_le(i * 4) == *v)),
        Err(Error::Device(
            Fault::Command(CmdError::Timeout | CmdError::Crc | CmdError::EndBit | CmdError::Index)
            | Fault::Data(
                DataError::Timeout | DataError::Crc | DataError::EndBit | DataError::Tuning,
            ),
        )) => Ok(false),
        Err(e) => Err(e),
    }
}

async fn sweep<M: Mmio, D: DmaBuffer, R: Resources, H: Hal, S: DmaBuffer>(
    c: &mut Controller<M, D, Msm<R>>,
    h: &H,
    card: &Card,
    scratch: &mut S,
) -> Result<u8> {
    for remaining in (0..c.platform.sweeps).rev() {
        init(c, h).await?;
        let mut good = 0_u16;
        for tap in 0..16 {
            set_phase(c, h, tap).await?;
            if sample(c, h, card, scratch).await? {
                good |= 1 << tap;
            }
        }
        if good == u16::MAX && remaining > 0 {
            continue;
        }
        if let Some(tap) = choose_phase(good) {
            set_phase(c, h, tap).await?;
            return Ok(tap);
        }
    }
    Err(Fault::TuningFailed.into())
}

fn suspend_save<M: Mmio>(m: &M) -> Result<bool> {
    let spec = read(m, r::VENDOR_SPEC)?;
    m.write(r::VENDOR_SPEC, spec & !r::CLK_PWRSAVE);
    Ok(spec & r::CLK_PWRSAVE != 0)
}

fn finish<M: Mmio, T>(m: &M, save: bool, result: Result<T>) -> Result<T> {
    if save && !matches!(result, Err(Error::Gone)) {
        update(m, r::VENDOR_SPEC, r::CLK_PWRSAVE, r::CLK_PWRSAVE)?;
    }
    result
}

pub(super) async fn tune<M: Mmio, D: DmaBuffer, R: Resources, H: Hal, S: DmaBuffer>(
    c: &mut Controller<M, D, Msm<R>>,
    h: &H,
    card: &Card,
    scratch: &mut S,
) -> Result<Option<u32>> {
    if c.in_flight() {
        return Err(Invalid::Busy.into());
    }
    if c.timing == Timing::MmcHs400 {
        return Err(Invalid::TuningRequired.into());
    }
    if !needs_tuning(c) {
        c.hs400_tuning = false;
        c.platform.use_cdr = false;
        cdr(&c.regs, false);
        return Ok(None);
    }
    c.platform.phase = None;
    if c.hs400_tuning {
        let r = clock::program(c, h, c.clock).await;
        c.hs400_tuning = false;
        r?;
    }
    c.platform.use_cdr = true;
    let save = suspend_save(&c.regs)?;
    let result = sweep(c, h, card, scratch).await;
    if result.is_err() {
        c.platform.use_cdr = false;
    }
    c.platform.phase = Some(finish(&c.regs, save, result)?);
    Ok(Some(0))
}

pub(super) async fn restore<M: Mmio, D: DmaBuffer, R: Resources, H: Hal>(
    c: &mut Controller<M, D, Msm<R>>,
    h: &H,
    phase: u8,
) -> Result<()> {
    let save = suspend_save(&c.regs)?;
    let result = async {
        init(c, h).await?;
        set_phase(c, h, phase).await
    }
    .await;
    finish(&c.regs, save, result)?;
    c.platform.use_cdr = true;
    Ok(())
}

async fn calibrate_inner<M: Mmio, D: DmaBuffer, R: Resources, H: Hal>(
    c: &Controller<M, D, Msm<R>>,
    h: &H,
) -> Result<()> {
    init(c, h).await?;
    let m = &c.regs;
    if !c.ios.enhanced_strobe {
        let tap = c.platform.phase.ok_or(Invalid::TuningRequired)?;
        set_phase(c, h, tap).await?;
        update(m, r::DLL_CONFIG, r::CMD_DAT_TRACK_SEL, r::CMD_DAT_TRACK_SEL)?;
    }
    m.write(r::DDR_CONFIG, c.platform.dll.ddr);
    let cmdin = if c.ios.enhanced_strobe {
        r::CMDIN_RCLK_EN
    } else {
        0
    };
    update(m, r::DDR_200_CFG, r::CMDIN_RCLK_EN, cmdin)?;
    update(m, r::DLL_CONFIG_2, r::DDR_CAL_EN, r::DDR_CAL_EN)?;
    wait::bit(
        h,
        Wait::DdrLock,
        m,
        r::DLL_STATUS,
        Field::bit(11),
        true,
        c.platform.timeouts.ddr,
    )
    .await?;
    h.fence(Fence::Full);
    Ok(())
}

pub(super) async fn calibrate<M: Mmio, D: DmaBuffer, R: Resources, H: Hal>(
    c: &mut Controller<M, D, Msm<R>>,
    h: &H,
) -> Result<()> {
    let save = suspend_save(&c.regs)?;
    let result = calibrate_inner(c, h).await;
    finish(&c.regs, save, result)?;
    c.platform.use_cdr = !c.ios.enhanced_strobe;
    c.platform.calibrated = true;
    Ok(())
}
