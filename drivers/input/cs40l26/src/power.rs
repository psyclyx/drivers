//! Startup checks, boost and fault policy, and hibernate restoration.
//! linux: cs40l26_dsp_config, cs40l26_lbst_short_test,
//! cs40l26_handle_a1_errata, cs40l26_brwnout_prevention_init.
use crate::{
    Config, Error, Fault, Invalid, Part, Result, Revision, calibration,
    ctrl::{Program, Runtime, live, set},
    irq,
    regs::{
        ALIVE_DCIN_WD, BLOCK_ENABLES2, BST_DCM_CTL, BST_IPK_CTL, DIGPWM_CONFIG2, DSP1RX1_INPUT,
        DSP1RX5_INPUT, ERROR_RELEASE, GLOBAL_ENABLES, GPIO_PAD_CONTROL, IRQ1_EINT_1, IRQ1_MASK_1,
        MIXER_NGATE_CH1_CFG, NG_CONFIG, NGATE1_INPUT, PLL_REFCLK_DETECT_0, TEST_KEY_CTRL,
        TEST_LBST, TST_DAC_MSM_CONFIG, VBBR_CONFIG, VBST_CTL_1, VBST_CTL_2, VPBR_CONFIG,
    },
    wire::{
        self, CALIBRATION, Rail,
        algorithm::{GPIO, PM, VIBEGEN},
    },
    wseq::{Op, Sequence},
};
use cirrus_dsp::{Register, Transport};
use hw::{Diag, Sleep, wait::delay};

const INVALID: Error = Error::Invalid(Invalid::Options);
const POWER: &[u8] = b"POWER_ON_SEQUENCE";
const ACTIVE: &[u8] = b"ACTIVE_SEQUENCE";
async fn sequence<'a, T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    p: Program<'_>,
    name: &[u8],
    space: &'a mut [u8],
) -> Result<(Register, Sequence<'a>)> {
    let symbol = p.symbol(PM, name)?;
    let bytes = space
        .get_mut(..symbol.control.len as usize)
        .ok_or(Error::Invalid(Invalid::Space))?;
    io.read_block(h, symbol.register, bytes).await?;
    Ok((symbol.register, Sequence::parse(bytes)?))
}
async fn short_test<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    c: &Config,
) -> Result<()> {
    let voltage = live(io.read(h, VBST_CTL_1).await?)?;
    let source = live(io.read(h, VBST_CTL_2).await?)?;
    let en = live(io.read(h, GLOBAL_ENABLES).await?)?;
    if en & 1 != 0 {
        return Err(Error::Invalid(Invalid::State));
    }
    set(io, h, VBST_CTL_1, voltage & !255).await?;
    let r = async {
        set(io, h, VBST_CTL_2, source & !3).await?;
        io.write(h, GLOBAL_ENABLES, en | 1).await?;
        delay(h, c.timeouts.boost).await;
        if live(io.read(h, ERROR_RELEASE).await?)? & 4 != 0 {
            return Err(Error::Device(Fault::Short));
        }
        Ok(())
    }
    .await;
    // Remove global enable before undoing the forced low voltage.
    set(io, h, GLOBAL_ENABLES, en).await?;
    set(io, h, VBST_CTL_1, voltage).await?;
    set(io, h, VBST_CTL_2, source).await?;
    r
}
pub(crate) async fn prepare<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    c: &Config,
    part: Part,
    p: Program<'_>,
    workspace: &mut [u8],
) -> Result<()> {
    // Validate both programs before the first persistent edit.
    sequence(io, h, p, ACTIVE, workspace).await?;
    let (base, mut seq) = sequence(io, h, p, POWER, workspace).await?;
    seq.high(TST_DAC_MSM_CONFIG, 0x1133_0000)?;
    if part.revision != Revision::B2 {
        seq.put(Op::Full(PLL_REFCLK_DETECT_0.offset as u32, 0), false)?;
        if !c.limits.explicit {
            for (r, v) in [
                (TEST_KEY_CTRL, 0x55),
                (TEST_KEY_CTRL, 0xaa),
                (TEST_LBST, 0x0100_c080),
                (TEST_KEY_CTRL, 0),
            ] {
                seq.put(Op::Full(r.offset as u32, v), false)?;
            }
            short_test(io, h, c).await?;
        }
    }
    io.write_block(h, base, seq.bytes()).await
}
async fn clip<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    seq: &mut Sequence<'_>,
    code: u8,
) -> Result<()> {
    io.write(h, TEST_KEY_CTRL, 0x55).await?;
    let r = async {
        io.write(h, TEST_KEY_CTRL, 0xaa).await?;
        let value =
            (live(io.read(h, DIGPWM_CONFIG2).await?)? & !0x0003_f000) | (u32::from(code) << 12);
        set(io, h, DIGPWM_CONFIG2, value).await?;
        let address = TEST_KEY_CTRL.offset as u32;
        for op in [
            Op::Low(address, 0x55),
            Op::Short(address as u8, 0xaa),
            Op::Full(DIGPWM_CONFIG2.offset as u32, value),
            Op::Low(address, 0),
        ] {
            seq.put(op, false)?;
        }
        Ok(())
    }
    .await;
    io.write(h, TEST_KEY_CTRL, 0).await?;
    r
}
async fn converter<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    c: &Config,
    seq: &mut Sequence<'_>,
) -> Result<()> {
    let limits = c.limits;
    let code = limits.codes().ok_or(Error::Invalid(Invalid::Limits))?;
    let dcm = live(io.read(h, BST_DCM_CTL).await?)? & !1 | u32::from(limits.dcm);
    set(io, h, BST_DCM_CTL, dcm).await?;
    seq.full(BST_DCM_CTL, dcm)?;
    for (reg, v) in [(BST_IPK_CTL, code.peak), (VBST_CTL_1, code.boost)] {
        set(io, h, reg, u32::from(v)).await?;
        seq.low(reg, u32::from(v))?;
    }
    let limit = live(io.read(h, VBST_CTL_2).await?)? | 4;
    set(io, h, VBST_CTL_2, limit).await?;
    seq.full(VBST_CTL_2, limit)?;
    clip(io, h, seq, code.clip).await
}
async fn brownout<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    c: &Config,
    seq: &mut Sequence<'_>,
) -> Result<()> {
    let mut en = live(io.read(h, BLOCK_ENABLES2).await?)? & !0x3000;
    for (cfg, rail, reg, bit) in [
        (c.vp, Rail::Vp, VPBR_CONFIG, 12),
        (c.vbst, Rail::Vbst, VBBR_CONFIG, 13),
    ] {
        if let Some(b) = cfg {
            let v = (live(io.read(h, reg).await?)? & 0xff00_0000)
                | b.encode(rail).ok_or(Error::Invalid(Invalid::Brownout))?;
            set(io, h, reg, v).await?;
            seq.high(reg, v)?;
            seq.low(reg, v)?;
            en |= 1 << bit;
        }
    }
    set(io, h, BLOCK_ENABLES2, en).await?;
    seq.full(BLOCK_ENABLES2, en)?;
    if let Some(w) = c.watchdog {
        let value = u32::from(w.encode().ok_or(INVALID)?);
        set(io, h, ALIVE_DCIN_WD, value).await?;
        seq.low(ALIVE_DCIN_WD, value)?;
    }
    Ok(())
}
async fn interrupts<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    c: &Config,
    seq: &mut Sequence<'_>,
) -> Result<()> {
    let mut enable =
        irq::PROTECTION | irq::MAILBOX | irq::IPK | irq::WAKE_ANY | irq::WAKE_GPIO1 | irq::WAKE_I2C;
    if !c.monitor_pin {
        enable |= 1;
    }
    if c.watchdog.is_some() {
        enable |= irq::WATCHDOG;
    }
    let br = (u32::from(c.vp.is_some()) * irq::VP) | (u32::from(c.vbst.is_some()) * irq::VBST);
    for (i, mask, active) in [(0, irq::SOURCES, enable), (1, irq::VP | irq::VBST, br)] {
        let reg = IRQ1_MASK_1.at(i, 4);
        let new = io.read(h, reg).await? & !mask | (!active & mask);
        io.write(h, IRQ1_EINT_1.at(i, 4), mask).await?;
        set(io, h, reg, new).await?;
        if mask >> 16 != 0 {
            seq.high(reg, new)?;
        }
        if mask & 0xffff != 0 {
            seq.low(reg, new)?;
        }
    }
    Ok(())
}
async fn gpio<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    rt: Runtime<'_>,
    monitor: bool,
    seq: &mut Sequence<'_>,
) -> Result<()> {
    for i in 0..2 {
        set(io, h, rt.events.at(i, 4), 0x1ff).await?;
    }
    if monitor {
        let pad = live(io.read(h, GPIO_PAD_CONTROL).await?)? & !(7 << 16) | (1 << 16);
        set(io, h, GPIO_PAD_CONTROL, pad).await?;
        seq.full(GPIO_PAD_CONTROL, pad)?;
        for (name, value) in [
            (b"GPI_ENABLE_BITMASK".as_slice(), 0),
            (b"GPO_ENABLE_BITMASK", 1),
            (b"SUP_GPI_COUNT", 0),
        ] {
            set(io, h, rt.program.reg(GPIO, name)?, value).await?;
        }
    }
    Ok(())
}
async fn effects<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    c: &Config,
    rt: Runtime<'_>,
) -> Result<()> {
    let p = rt.program;
    set(io, h, rt.timeout, 0).await?;
    if c.zero_cross {
        set(io, h, p.reg(VIBEGEN, b"PWLE_EXTEND_ZERO_CROSS")?, 1).await?;
    }
    if c.dbc {
        crate::dbc::enable(io, h, p).await?;
    }
    calibration::configure(io, h, c, p).await?;
    let attenuation = wire::attenuation(c.gain).ok_or(INVALID)?;
    set(io, h, rt.gain, u32::from(attenuation)).await
}
pub(crate) async fn configure<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    c: &Config,
    part: Part,
    rt: Runtime<'_>,
    workspace: &mut [u8],
) -> Result<()> {
    let (base, mut seq) = sequence(io, h, rt.program, POWER, workspace).await?;
    let b2 = part.revision == Revision::B2;
    gpio(io, h, rt, c.monitor_pin, &mut seq).await?;
    converter(io, h, c, &mut seq).await?;
    let mut gate = c.gate;
    if b2 && rt.program.info.id == CALIBRATION {
        gate.enable = false;
    }
    let main = gate.encode(false).ok_or(INVALID)?;
    set(io, h, NG_CONFIG, main).await?;
    seq.full(NG_CONFIG, main)?;
    for (reg, src) in [(NGATE1_INPUT, 0x35), (DSP1RX1_INPUT, 8), (DSP1RX5_INPUT, 9)] {
        io.write(h, reg, src).await?;
        seq.low(reg, src)?;
    }
    let aux = c.aux_gate.encode(true).ok_or(INVALID)?;
    if !b2 {
        seq.full(MIXER_NGATE_CH1_CFG, aux)?;
    }
    brownout(io, h, c, &mut seq).await?;
    effects(io, h, c, rt).await?;
    interrupts(io, h, c, &mut seq).await?;
    io.write_block(h, base, seq.bytes()).await?;
    if b2 {
        let (active, mut aseq) = sequence(io, h, rt.program, ACTIVE, workspace).await?;
        aseq.full(MIXER_NGATE_CH1_CFG, aux)?;
        io.write_block(h, active, aseq.bytes()).await?;
    }
    Ok(())
}
