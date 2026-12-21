//! Revision errata, factory trim writes, boost programming and B2 sleep.
use crate::{
    Config, Controller, Detected, Error, Fault, Invalid, Options, Result, Sharing, State,
    Unsupported, Wait,
    ctrl::{self, Revision, live, wait},
    irq, otp,
    regs::{
        AMP_DIG_VOL_CTRL, AMP_GAIN_CTRL, AMP_OUT_MUTE, ASP_TX1_SRC, ASP_TX2_SRC, ASP_TX3_SRC,
        ASP_TX4_SRC, BSTCVRT_COEFF, BSTCVRT_DCM_CTRL, BSTCVRT_PEAK_CUR, BSTCVRT_SLOPE_LBST,
        BSTCVRT_VCTRL1, BSTCVRT_VCTRL2, CLASSH_CFG, DAC_PCM1_SRC, DEVID, DSP_MBOX_2,
        DSP_VIRT1_MBOX_1, DSP1_CCM_CORE_CTRL, DSP1_RX1_RATE, DSP1_RX1_SRC, DSP1_RX2_SRC,
        DSP1_TX1_RATE, DSP1_XM_ACCEL_PL0_PRI, DSP1_YM_ACCEL_PL0_PRI, DTEMP_WARN_THLD,
        GPIO_PAD_CONTROL, GPIO1_CTRL1, IRQ1_DB3, IRQ1_MASK1, IRQ1_MASK2, IRQ1_MASK3, IRQ1_STATUS2,
        IRQ1_STATUS3, IRQ1_STATUS4, IRQ2_DB3, IRQ2_STATUS2, MDSYNC_EN, MIXER_NGATE_CH1_CFG,
        MIXER_NGATE_CH2_CFG, NG_CFG, OTP_MEM0, OTP_TRIM_30, OTPID, PWR_CTRL1, PWR_CTRL2, PWR_CTRL3,
        PWRMGT_CTL, PWRMGT_STS, REVID, SP_FRAME_RX_SLOT, SP_FRAME_TX_SLOT, SP_HIZ_CTRL, TEST_54,
        TEST_2084, TEST_3014, TEST_3854, TEST_4310, TEST_KEY_CTL, VIMON_SPKMON_RESYNC,
        VPVBST_FS_SEL, WAKESRC_CTL, WKFET_CFG,
    },
};
use cirrus_dsp::{Register, Transport};
use hw::{Bound, Diag, Sleep, lifecycle::enter, wait::Paced};

const CONTROL: [Register; 15] = [
    DAC_PCM1_SRC,
    DSP1_RX1_SRC,
    DSP1_RX2_SRC,
    ASP_TX1_SRC,
    ASP_TX2_SRC,
    ASP_TX3_SRC,
    ASP_TX4_SRC,
    SP_FRAME_RX_SLOT,
    SP_FRAME_TX_SLOT,
    AMP_GAIN_CTRL,
    AMP_DIG_VOL_CTRL,
    PWR_CTRL1,
    PWR_CTRL2,
    BSTCVRT_VCTRL1,
    BSTCVRT_VCTRL2,
];
/// Cached only for a suspend cycle. linux: cs35l41_trim_cache_regs,
/// cs35l41_ctl_cache_regs.
pub(crate) struct Cache {
    trim: [u32; otp::COUNT],
    controls: [u32; 15],
}
impl Cache {
    pub(crate) const fn new() -> Self {
        Self {
            trim: [0; otp::COUNT],
            controls: [0; 15],
        }
    }
}

async fn identify<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
) -> Result<Detected> {
    let id = live(io.read(h, DEVID).await?)?;
    let rev = live(io.read(h, REVID).await?)?;
    let expected = if rev & 1 == 0 {
        0x0003_5a40
    } else {
        0x0003_5b40
    };
    if id != expected {
        return Err(Error::Unsupported(Unsupported::Device(id)));
    }
    let revision = match rev {
        0xa0 => Revision::A0,
        0xb0 => Revision::B0,
        0xb2 => Revision::B2,
        _ => return Err(Error::Unsupported(Unsupported::Revision(rev))),
    };
    let raw = live(io.read(h, OTPID).await?)?;
    let otp = otp::Map::parse(raw).ok_or(Error::Unsupported(Unsupported::Otp(raw)))?;
    Ok(Detected { id, revision, otp })
}
async fn key<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    wide: bool,
    unlock: bool,
) -> Result<()> {
    let scale = if wide { 0x101 } else { 1 };
    let pair = if unlock { [0x55, 0xaa] } else { [0xcc, 0x33] };
    for value in pair {
        io.write(h, TEST_KEY_CTL, value * scale).await?;
    }
    Ok(())
}
// linux: cs35l41_reva0_errata_patch and revb0/revb2_errata_patch.
async fn errata<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    revision: Revision,
) -> Result<()> {
    let a0 = revision == Revision::A0;
    key(io, h, true, true).await?;
    let r = async {
        if a0 {
            io.write(h, TEST_3854, 0x0518_0240).await?;
        }
        for reg in [VIMON_SPKMON_RESYNC, TEST_4310, VPVBST_FS_SEL] {
            io.write(h, reg, 0).await?;
        }
        if a0 {
            io.write(h, OTP_TRIM_30, 0x9091_a1c8).await?;
            io.write(h, TEST_3014, 0x0200_ee0e).await?;
        }
        io.write(h, BSTCVRT_DCM_CTRL, 0x51).await?;
        if a0 {
            io.write(h, TEST_54, 4).await?;
            io.write(h, IRQ1_DB3, 0).await?;
            io.write(h, IRQ2_DB3, 0).await?;
        }
        io.write(h, DSP1_YM_ACCEL_PL0_PRI, 0).await?;
        io.write(h, DSP1_XM_ACCEL_PL0_PRI, 0).await
    }
    .await;
    key(io, h, true, false).await?;
    r
}
// linux: cs35l41_pup_patch / cs35l41_pdn_patch.
pub(crate) async fn output_patch<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    up: bool,
) -> Result<()> {
    key(io, h, false, true).await?;
    let r = io
        .write(h, TEST_2084, if up { 0x002f_1aa0 } else { 0x002f_1aa3 })
        .await;
    key(io, h, false, false).await?;
    r
}
// linux: cs35l41_otp_unpack. Read the complete OTP before unlocking.
async fn calibrate<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    map: otp::Map,
) -> Result<()> {
    let mut bytes = [0; 128];
    io.read_block(h, OTP_MEM0, &mut bytes).await?;
    let words = core::array::from_fn(|i| u32::from_be_bytes(bytes.as_chunks::<4>().0[i]));
    key(io, h, false, true).await?;
    let r = async {
        for trim in otp::decode(&words, map) {
            io.update(h, trim.reg, trim.mask, trim.value).await?;
            if io.read(h, trim.reg).await? & trim.mask != trim.value {
                return Err(Error::Device(Fault::Readback(trim.reg.offset)));
            }
        }
        Ok(())
    }
    .await;
    key(io, h, false, false).await?;
    r
}
// linux: cs35l41_irq_gpio_config.
async fn pads<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    options: Options,
) -> Result<()> {
    for (i, pad) in options.pads.into_iter().enumerate() {
        if let Some(p) = pad {
            let val = u32::from(!p.output) << 31 | u32::from(p.inverted) << 12;
            io.update(h, GPIO1_CTRL1.at(i, 4), 0x8000_1000, val).await?;
            let (mask, shift) = if i == 0 {
                (0x0003_0000, 16)
            } else {
                (0x0700_0000, 24)
            };
            io.update(h, GPIO_PAD_CONTROL, mask, u32::from(p.function) << shift)
                .await?;
        }
    }
    Ok(())
}
async fn masks<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    sharing: Sharing,
) -> Result<()> {
    io.write(h, IRQ1_MASK1, irq::INT1_MASK_DEFAULT).await?;
    io.update(h, IRQ1_MASK2, irq::MBOX_WR, 0).await?;
    if sharing == Sharing::Passive {
        io.write(h, IRQ1_MASK3, 0xffff_87fd).await?;
    }
    Ok(())
}
// linux: cs35l41_set_pdata, cs35l41_boost_config.
async fn settings<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    cfg: &Config,
    limit: Option<u8>,
) -> Result<()> {
    let b = cfg.boost.encode().ok_or(Error::Invalid(Invalid::Boost))?;
    ctrl::checked(io, h, BSTCVRT_COEFF, 0xffff, u32::from(b.coefficient)).await?;
    ctrl::checked(io, h, BSTCVRT_SLOPE_LBST, 0xff03, u32::from(b.slope)).await?;
    ctrl::checked(
        io,
        h,
        BSTCVRT_PEAK_CUR,
        0x7f,
        u32::from(limit.unwrap_or(b.peak)),
    )
    .await?;
    if let Some(v) = b.voltage {
        ctrl::checked(io, h, BSTCVRT_VCTRL1, 0xff, u32::from(v)).await?;
    }
    let options = cfg.options;
    if let Some(v) = options.hiz {
        io.update(h, SP_HIZ_CTRL, 3, u32::from(v)).await?;
    }
    if let Some(v) = options.warn {
        io.update(h, DTEMP_WARN_THLD, 3, u32::from(v)).await?;
    }
    io.update(h, AMP_GAIN_CTRL, 0x400, u32::from(options.zero_cross) << 10)
        .await?;
    io.update(
        h,
        AMP_DIG_VOL_CTRL,
        0x4007,
        u32::from(options.inverted) << 14 | u32::from(options.soft_ramp),
    )
    .await?;
    io.update(h, PWR_CTRL3, 1 << 20, u32::from(options.dre) << 20)
        .await?;
    if let Some(channels) = options.gate_mask {
        io.update(h, NG_CFG, 0x3f00, u32::from(channels) << 8)
            .await?;
    }
    if let Some(gate) = options.gate {
        io.update(
            h,
            NG_CFG,
            0x77,
            u32::from(gate.delay) << 4 | u32::from(gate.threshold),
        )
        .await?;
    }
    if let Some(gate) = options.dsp_gate {
        let val = 0x1_0000 | u32::from(gate.delay) << 8 | u32::from(gate.threshold);
        for reg in [MIXER_NGATE_CH1_CFG, MIXER_NGATE_CH2_CFG] {
            io.update(h, reg, 0x0001_0f07, val).await?;
        }
    }
    if let Some(ch) = options.class_h {
        io.update(h, BSTCVRT_VCTRL2, 4, u32::from(ch.limit) << 2)
            .await?;
        io.update(
            h,
            CLASSH_CFG,
            0x007f_ff07,
            u32::from(ch.depth) | u32::from(ch.release) << 8 | u32::from(ch.headroom) << 16,
        )
        .await?;
        io.update(
            h,
            WKFET_CFG,
            0xf1c,
            u32::from(ch.weak_delay) << 2 | u32::from(ch.weak_threshold) << 8,
        )
        .await?;
    }
    match cfg.boost.sharing {
        Sharing::Active => {
            io.write(h, MDSYNC_EN, 0x3200).await?;
            io.write(h, BSTCVRT_VCTRL2, 2).await?;
            io.write(h, PWR_CTRL3, 0x0100_0110).await?;
        }
        Sharing::Passive => {
            io.write(h, GPIO_PAD_CONTROL, 0x0200_0000).await?;
            io.write(h, MDSYNC_EN, 0x1200).await?;
            io.write(h, PWR_CTRL2, 0x3300).await?;
            io.write(h, BSTCVRT_VCTRL2, 1).await?;
            io.write(h, PWR_CTRL3, 0x0100_0010).await?;
        }
        Sharing::Independent => {
            io.update(h, PWR_CTRL2, 0x30, 0x20).await?;
        }
    }
    Ok(())
}
// linux: cs35l41_dsp_init.
async fn dsp_sources<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
) -> Result<()> {
    for (i, source) in [8, 9, 0x18, 0x19, 0x28, 0x21, 0x3a, 0x3b]
        .into_iter()
        .enumerate()
    {
        io.write(h, DSP1_RX1_SRC.at(i, 4), source).await?;
    }
    Ok(())
}
pub(crate) async fn initialize<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    cfg: &Config,
) -> Result<Detected> {
    wait(io, h, IRQ1_STATUS4, 2, 2, Wait::Otp, cfg.timeouts.otp).await?;
    if live(io.read(h, IRQ1_STATUS3).await?)? & 0x8000_0000 != 0 {
        return Err(Error::Device(Fault::Otp));
    }
    let id = identify(io, h).await?;
    if live(io.read(h, PWR_CTRL1).await?)? & 1 != 0 {
        return Err(Error::Invalid(Invalid::State));
    }
    ctrl::checked(io, h, AMP_OUT_MUTE, 0x10, 0x10).await?;
    pads(io, h, cfg.options).await?;
    masks(io, h, cfg.boost.sharing).await?;
    errata(io, h, id.revision).await?;
    calibrate(io, h, id.otp).await?;
    io.write(h, DSP1_CCM_CORE_CTRL, 0).await?;
    // linux: cs35l41_fs_errata_patch.
    for base in [DSP1_RX1_RATE, DSP1_TX1_RATE] {
        for i in 0..8 {
            io.write(h, base.at(i, 8), 1).await?;
        }
    }
    dsp_sources(io, h).await?;
    settings(io, h, cfg, None).await?;
    output_patch(io, h, false).await?;
    Ok(id)
}
async fn clear_mailbox<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
) -> Result<()> {
    io.write(h, IRQ2_STATUS2, 1 << 20).await?;
    io.write(h, IRQ1_STATUS2, irq::MBOX_WR).await
}
impl Controller {
    /// Suspend a B2 chip after stopping its stream. Retains calibration,
    /// mixer state, firmware and the configured stream. Gate the parent IRQ
    /// until wake completes. linux: cs35l41_enter_hibernate.
    pub async fn hibernate<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        self.check_idle()?;
        self.settled()?;
        if self.dsp.is_none() || self.detected.map(|d| d.revision) != Some(Revision::B2) {
            return Err(Error::Unsupported(Unsupported::Hibernate));
        }
        enter(h, &mut self.state, State::Starting);
        let r = async {
            self.pause_dsp(io, h).await?;
            for (value, reg) in self.cache.trim.iter_mut().zip(otp::registers()) {
                *value = io.read(h, reg).await?;
            }
            for (value, reg) in self.cache.controls.iter_mut().zip(CONTROL) {
                *value = io.read(h, reg).await?;
            }
            io.write(h, IRQ1_MASK1, u32::MAX).await?;
            if self.cfg.boost.sharing == Sharing::Passive {
                io.write(h, IRQ1_MASK3, 0xffff_87ff).await?;
            }
            clear_mailbox(io, h).await?;
            io.write(h, WAKESRC_CTL, 0x88).await?;
            io.write(h, WAKESRC_CTL, 0x188).await?;
            io.write(h, DSP_VIRT1_MBOX_1, 5).await
        }
        .await;
        self.finish(h, State::Sleeping, r)
    }
    /// Wake and restore the chip. linux: cs35l41_exit_hibernate.
    pub async fn wake<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Sleeping {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Starting);
        let r = self.restore(io, h).await;
        let next = if self.stream.is_some() {
            State::Configured
        } else {
            State::Ready
        };
        self.finish(h, next, r)
    }
    async fn restore<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        let mut bound = t.wake;
        for attempt in 0..self.cfg.retries.wake {
            match wake_command(io, h, bound).await {
                Ok(()) => break,
                Err(Error::Timeout {
                    waiting_for: Wait::Wake,
                    ..
                }) if attempt + 1 < self.cfg.retries.wake => {
                    for (reg, v) in [(WAKESRC_CTL, 0x88), (WAKESRC_CTL, 0x188), (PWRMGT_CTL, 3)] {
                        wait(io, h, PWRMGT_STS, 2, 0, Wait::PowerManager, t.power_manager).await?;
                        io.write(h, reg, v).await?;
                    }
                    bound = t.wake_retry;
                }
                Err(e) => return Err(e),
            }
        }
        clear_mailbox(io, h).await?;
        let id = identify(io, h).await?;
        if self.detected != Some(id) {
            return Err(Error::Device(Fault::Changed));
        }
        ctrl::checked(io, h, AMP_OUT_MUTE, 0x10, 0x10).await?;
        key(io, h, false, true).await?;
        let r: Result<()> = async {
            for (reg, v) in otp::registers().zip(self.cache.trim) {
                io.write(h, reg, v).await?;
            }
            Ok(())
        }
        .await;
        key(io, h, false, false).await?;
        r?;
        // Restore fixed monitor sources before the cached RX1/RX2 muxes.
        dsp_sources(io, h).await?;
        for (reg, v) in CONTROL.into_iter().zip(self.cache.controls) {
            io.write(h, reg, v).await?;
        }
        pads(io, h, self.cfg.options).await?;
        masks(io, h, self.cfg.boost.sharing).await?;
        errata(io, h, id.revision).await?;
        settings(io, h, &self.cfg, self.limit).await?;
        if let Some(stream) = self.stream {
            ctrl::serial(io, h, stream, stream.fields()?).await?;
        }
        Ok(())
    }
}
async fn wake_command<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    bound: Bound,
) -> Result<()> {
    let mut pace = Paced::start(h, Wait::Wake, bound);
    loop {
        io.write(h, DSP_VIRT1_MBOX_1, 6).await?;
        pace.not_yet_unread().await?;
        let v = live(io.read(h, DSP_MBOX_2).await?)?;
        if v == 1 {
            return pace.ready(Ok(()));
        }
        if pace.expired() {
            pace.not_yet(v).await?;
        }
    }
}
