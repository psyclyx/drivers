//! MAX77779 battery model transfer. linux: max77779_fg_model.c.
//! This updates shadow registers. There is no OTP or flash commit.
use crate::{
    Error, Fault, Gauge, Invalid, Result, Unsupported, Wait,
    error::bus,
    gauge::{ALL, INT_STS, Learned, POR},
};
use hw::{Diag, Sleep, wait::Paced};
use i2c::{Addr, Client, I2c};

const BOOT: u8 = 0x40;
const HIB_CFG: u8 = 2;
const MODEL: u8 = 0x80;
const CONFIG2: u8 = 0xab;
const LOAD: u16 = 1 << 15;
const DPACC: u8 = 0x46;
/// Caller-supplied register image for a validated cell type. The
/// learned values may be restored from a previous successful sample
/// of the same pack and model version.
#[derive(Clone, Copy, Debug)]
pub struct Model {
    /// Entire open-circuit voltage curve.
    pub ocv: [u16; 32],
    /// Pack-specific learned values or factory seeds.
    pub learned: Learned,
    /// Nominal pack capacity, raw.
    pub design: u16,
    /// Percentage accumulator.
    pub dpacc: u16,
    /// Charge termination current.
    pub termination: u16,
    /// Empty voltage and recovery.
    pub empty: u16,
    /// Learning configuration.
    pub learn: u16,
    /// Relaxation settings.
    pub relax: u16,
    /// Main gauge settings.
    pub config: u16,
    /// Config2 without the LdMdl bit.
    pub config2: u16,
    /// Full SOC threshold.
    pub full_soc: u16,
    /// Miscellaneous settings.
    pub misc: u16,
    /// Thermistor configuration.
    pub therm: u16,
    /// NVCfg0.
    pub nv: u16,
    /// Measurement filter.
    pub filter: u16,
}
/// Repeated dPAcc verification, separate from readiness polling.
#[derive(Clone, Copy, Debug)]
pub struct Retries {
    /// Number of writes including the first attempt.
    pub dpacc: u8,
}
impl Retries {
    /// linux: max77779_update_custom_parameters.
    pub const LINUX: Self = Self { dpacc: 3 };
}
impl Gauge {
    /// Program and verify the model, then clear POR and relock.
    /// `shadow` is the second fuel-gauge target. `firmware` comes from
    /// [`crate::Detected`]. Keep the bus powered throughout. If cancelled
    /// or disconnected, call [`Gauge::secure`] once the bus is available
    /// and repeat the full load before trusting measurements.
    pub async fn load<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        shadow: Addr,
        firmware: (u8, u8),
        model: &Model,
        retries: Retries,
    ) -> Result<()> {
        if firmware == (0, 0) {
            return Err(Error::Unsupported(Unsupported::Firmware));
        }
        if shadow == self.c.addr
            || model.design == 0
            || model.dpacc == 0
            || model.config2 & LOAD != 0
            || retries.dpacc == 0
        {
            return Err(Error::Invalid(Invalid::Model));
        }
        self.wait(b, h, (Wait::Boot, self.timeouts.boot), BOOT, 0x82, 0x82)
            .await?;
        self.ready(b, h).await?;
        self.counter = None;
        self.loading = true;
        let result = async {
            self.locks(b, h, ALL, false).await?;
            let saved = self.read(b, h, HIB_CFG).await?;
            self.write(b, h, HIB_CFG, 0).await?;
            let result = async {
                self.curve(b, h, &model.ocv).await?;
                self.parameters(
                    b,
                    h,
                    Client::new(shadow),
                    model,
                    if saved == 0 { 0x0909 } else { saved },
                    (firmware, retries),
                )
                .await?;
                self.commit(b, h, firmware, model.config2).await
            }
            .await;
            if result.is_err() && result != Err(Error::Gone) {
                self.write(b, h, HIB_CFG, saved).await?;
            }
            result
        }
        .await;
        self.finish(b, h, ALL, result).await?;
        self.loading = false;
        self.adjustment = None;
        Ok(())
    }
    async fn curve<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        ocv: &[u16; 32],
    ) -> Result<()> {
        self.write(b, h, 0x06, 0).await?;
        let mut payload = [0; 65];
        payload[0] = MODEL;
        for (dst, word) in payload[1..].as_chunks_mut::<2>().0.iter_mut().zip(ocv) {
            dst.copy_from_slice(&word.to_le_bytes());
        }
        self.c.send(b, h, &payload).await.map_err(bus)?;
        self.c
            .write_read(b, h, &[MODEL], &mut payload[1..])
            .await
            .map_err(bus)?;
        for (pair, word) in payload[1..].as_chunks::<2>().0.iter().zip(ocv) {
            if *pair != word.to_le_bytes() {
                return Err(Error::Device(Fault::Model));
            }
        }
        Ok(())
    }
    async fn parameters<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        n: Client,
        m: &Model,
        hib: u16,
        options: ((u8, u8), Retries),
    ) -> Result<()> {
        let (fw, retries) = options;
        let learned = m.learned;
        for (reg, v) in [(0xb3, m.design), (0xa9, learned.full_rep)] {
            n.write_reg16_le(b, h, reg, v).await.map_err(bus)?;
        }
        let mut poll = Paced::start(h, Wait::Accumulator, self.timeouts.dpacc);
        for remaining in (0..retries.dpacc).rev() {
            self.write(b, h, DPACC, m.dpacc).await?;
            poll.not_yet_unread().await?;
            if self.read(b, h, DPACC).await? == m.dpacc {
                poll.ready(());
                break;
            }
            if remaining == 0 {
                return Err(Error::Device(Fault::Mismatch(DPACC)));
            }
        }
        for (reg, v) in [
            (0xa5, learned.full_nom),
            (0x9c, m.termination),
            (0xc6, m.empty),
            (0xa6, learned.rcomp0),
            (0xa7, learned.tempco),
            (0xa4, learned.cycles),
            (0xa0, learned.residual[0]),
            (0xa1, learned.residual[1]),
            (0xa2, learned.residual[2]),
            (0xa3, learned.residual[3]),
            (0xbb, hib),
        ] {
            n.write_reg16_le(b, h, reg, v).await.map_err(bus)?;
        }
        if fw < (2, 6) {
            n.update_reg16_le(b, h, 0x9e, 0x8000, 0)
                .await
                .map_err(bus)?;
        }
        n.write_reg16_le(b, h, 0x9f, m.learn).await.map_err(bus)?;
        if n.read_reg16_le(b, h, 0x9f).await.map_err(bus)? != m.learn {
            return Err(Error::Device(Fault::Mismatch(0x9f)));
        }
        n.write_reg16_le(b, h, 0xb6, m.relax).await.map_err(bus)?;
        self.write(b, h, 0x0c, m.config).await?;
        for (reg, v) in [
            (0xbc, m.full_soc),
            (0xb2, m.misc),
            (0xca, m.therm),
            (0xc0, m.nv),
            (0x9d, m.filter),
        ] {
            n.write_reg16_le(b, h, reg, v).await.map_err(bus)?;
        }
        Ok(())
    }
    async fn commit<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        fw: (u8, u8),
        config2: u16,
    ) -> Result<()> {
        let old = self.read(b, h, CONFIG2).await?;
        self.write(b, h, CONFIG2, old | LOAD).await?;
        self.wait(b, h, (Wait::Load, self.timeouts.load), CONFIG2, LOAD, 0)
            .await?;
        self.write(b, h, CONFIG2, config2).await?;
        if fw < (3, 8) {
            hw::wait::delay(h, self.timeouts.settle).await;
        }
        let mut wait = Paced::start(h, Wait::Reset, self.timeouts.reset);
        loop {
            self.write(b, h, INT_STS, POR).await?;
            wait.not_yet_unread().await?;
            let status = self.read(b, h, INT_STS).await?;
            if status & POR == 0 {
                wait.ready(());
                return Ok(());
            }
        }
    }
}
