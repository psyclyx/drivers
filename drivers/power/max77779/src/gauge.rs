//! Fuel gauge, signed coulomb counter, interrupts and user locks.
use crate::{Error, Fault, Result, Sense, Wait, error::bus, wire};
use hw::{Bound, Diag, Sleep, time::ms, wait::Paced};
use i2c::{Addr, Client, I2c};

use crate::ctrl::alarm::Alerts;
const STATUS: u8 = 0x00;
const REP_CAP: u8 = 0x06;
const FULL_CAP_REP: u8 = 0x10;
pub(crate) const CYCLES: u8 = 0x17;
const TTF: u8 = 0x20;
const MIX_CAP: u8 = 0x26;
const VFOCV: u8 = 0x37;
const FSTAT: u8 = 0x3d;
const QH: u8 = 0x4d;
pub(crate) const INT_STS: u8 = 0xe0;
const INT_MASK: u8 = 0xe1;
const USR: u8 = 0xff;
pub(crate) const VLOCK: u16 = 4;
const RLOCK: u16 = 8;
pub(crate) const ALL: u16 = 14;
pub(crate) const POR: u16 = 2;
const ABSENT: u16 = 8;
/// Bounded readiness and model programming waits.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// dPAcc latch and verify.
    pub dpacc: Bound,
    /// Settling time on firmware before 3.8.
    pub settle: core::time::Duration,
    /// Boot check.
    pub boot: Bound,
    /// FStat.DNR.
    pub ready: Bound,
    /// Config2.LDMDL.
    pub load: Bound,
    /// Interrupt POR clear.
    pub reset: Bound,
}
impl Timeouts {
    /// linux: max77779_load_gauge_model.
    pub const LINUX: Self = Self {
        dpacc: Bound::new(ms(20), ms(2)),
        settle: ms(200),
        boot: Bound::new(ms(200), ms(10)),
        ready: Bound::new(ms(200), ms(10)),
        load: Bound::new(ms(200), ms(10)),
        reset: Bound::new(ms(1000), ms(100)),
    };
}
/// Gauge measurements. Voltage is in microvolts, current in microamps,
/// capacity in microamp hours and time in seconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sample {
    /// RepSOC, units of 1/256 percent.
    pub soc: u16,
    /// Reported remaining capacity.
    pub remaining: i64,
    /// Full capacity learned by the gauge.
    pub full: i64,
    /// Pack design capacity.
    pub design: i64,
    /// Coulomb count integrated from the first mixed capacity.
    pub charge: i64,
    /// Cell voltage.
    pub voltage: u32,
    /// Average voltage.
    pub avg_voltage: u32,
    /// Open circuit voltage estimate.
    pub ocv: u32,
    /// Signed instantaneous current.
    pub current: i64,
    /// Signed average current.
    pub avg_current: i64,
    /// Cell temperature in tenths of a degree Celsius.
    pub temperature: i16,
    /// Quarter cycles.
    pub cycles: u16,
    /// Time to empty.
    pub empty: Option<u32>,
    /// Time to full.
    pub time_to_full: Option<u32>,
}
/// Convert the Cycles register from quarters to whole cycles with
/// ties rounded up. linux: max77779_fg.c reg_to_cycles.
pub const fn cycle_count(quarters: u16) -> u16 {
    ((quarters as u32 + 2) / 4) as u16
}

impl Sample {
    /// Equivalent full cycles for battery policy. Use only after
    /// restoring the pack's cycle count after a gauge reset.
    pub const fn cycle_count(self) -> u16 {
        cycle_count(self.cycles)
    }
    /// Normalize the Q8.8 SOC for charging decisions. Reject a stale
    /// or invalid measurement above 100 percent.
    pub const fn pack(self) -> Option<charger::Pack> {
        if self.soc > 100 * 256 {
            return None;
        }
        charger::Pack::new(
            self.voltage,
            self.current,
            self.temperature as i32 * 100,
            (self.soc as u32 * 100 / 256) as u16,
        )
    }
}
/// The caller discards the cached sample on pack loss or expiry.
impl thermal::Zones for Sample {
    type Id = ();
    fn cached_temperature(&self, (): ()) -> Option<i32> {
        Some(i32::from(self.temperature) * 100)
    }
}
/// Snapshot of the learned parameters that can seed a later load.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Learned {
    /// Residual charge table, cold through hot.
    pub residual: [u16; 4],
    /// Resistance compensation.
    pub rcomp0: u16,
    /// Temperature coefficient.
    pub tempco: u16,
    /// Nominal full capacity.
    pub full_nom: u16,
    /// Reported full capacity.
    pub full_rep: u16,
    /// Quarter cycles.
    pub cycles: u16,
}
/// Fuel-gauge address, measurement scale and local counter state.
pub struct Gauge {
    pub(crate) c: Client,
    pub(crate) scale: Sense,
    pub(crate) timeouts: Timeouts,
    pub(crate) loading: bool,
    pub(crate) adjustment: Option<crate::health::Update>,
    pub(crate) counter: Option<(u16, i32)>,
}
impl Gauge {
    /// Attach to a calibrated pack. Call load on a model change or POR.
    pub const fn new(addr: Addr, scale: Sense, timeouts: Timeouts) -> Self {
        Self {
            c: Client::new(addr),
            scale,
            timeouts,
            loading: false,
            adjustment: None,
            counter: None,
        }
    }
    pub(crate) async fn read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u8,
    ) -> Result<u16> {
        self.c.read_reg16_le(b, h, r).await.map_err(bus)
    }
    pub(crate) async fn write<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u8,
        v: u16,
    ) -> Result<()> {
        self.c.write_reg16_le(b, h, r, v).await.map_err(bus)
    }
    pub(crate) async fn wait<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        (label, bound): (Wait, Bound),
        reg: u8,
        mask: u16,
        expected: u16,
    ) -> Result<()> {
        let mut poll = Paced::start(h, label, bound);
        loop {
            let v = self.read(b, h, reg).await?;
            if v & mask == expected {
                poll.ready(());
                return Ok(());
            }
            poll.not_yet(v).await?;
        }
    }
    pub(crate) async fn ready<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.wait(b, h, (Wait::Ready, self.timeouts.ready), FSTAT, 1, 0)
            .await
    }
    pub(crate) async fn valid<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.adjustment.is_some() {
            return Err(crate::Invalid::State.into());
        }
        self.healthy(b, h).await
    }
    pub(crate) async fn healthy<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.loading {
            return Err(Error::Device(Fault::Reset));
        }
        let v = self.read(b, h, STATUS).await?;
        if v & (ABSENT | POR) != 0 {
            self.counter = None;
            return Err(Error::Device(if v & ABSENT != 0 {
                Fault::Missing
            } else {
                Fault::Reset
            }));
        }
        Ok(())
    }
    /// Reset the integration anchor, e.g. after replacing the battery.
    pub fn reset_counter(&mut self) {
        self.counter = None;
    }
    /// Read contiguous groups and reject a reset or pack removal during
    /// sampling. Sample frequently enough to observe less than half the
    /// QH counter range between updates.
    pub async fn sample<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Sample> {
        self.ready(b, h).await?;
        self.valid(b, h).await?;
        let mut data = [0; 14];
        self.c
            .write_read(b, h, &[CYCLES], &mut data)
            .await
            .map_err(bus)?;
        let mut cap = [0; 4];
        self.c
            .write_read(b, h, &[REP_CAP], &mut cap)
            .await
            .map_err(bus)?;
        let mut full = [0; 4];
        self.c
            .write_read(b, h, &[FULL_CAP_REP], &mut full)
            .await
            .map_err(bus)?;
        let time = self.read(b, h, TTF).await?;
        let ocv = self.read(b, h, VFOCV).await?;
        let qh = self.read(b, h, QH).await?;
        let charge = if let Some((old, count)) = self.counter {
            count
                .checked_add(i32::from(qh.wrapping_sub(old).cast_signed()))
                .ok_or(Error::Device(Fault::Counter))?
        } else {
            i32::from(self.read(b, h, MIX_CAP).await?)
        };
        self.valid(b, h).await?;
        self.counter = Some((qh, charge));
        let word = |i: usize| u16::from_le_bytes([data[2 * i], data[2 * i + 1]]);
        Ok(Sample {
            soc: u16::from_le_bytes([cap[2], cap[3]]),
            remaining: self
                .scale
                .capacity_uah(u16::from_le_bytes([cap[0], cap[1]]).into()),
            full: self
                .scale
                .capacity_uah(u16::from_le_bytes([full[0], full[1]]).into()),
            design: self.scale.capacity_uah(word(1).into()),
            charge: self.scale.capacity_uah(charge),
            voltage: wire::voltage_uv(word(3)),
            avg_voltage: wire::voltage_uv(word(2)),
            ocv: wire::voltage_uv(ocv),
            current: self.scale.current_ua(word(5)),
            avg_current: self.scale.current_ua(word(6)),
            temperature: wire::temperature(word(4)),
            cycles: word(0),
            empty: wire::seconds(u16::from_le_bytes([full[2], full[3]])),
            time_to_full: wire::seconds(time),
        })
    }
    /// Read learned values after checking the model is still valid.
    pub async fn learned<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        shadow: Addr,
    ) -> Result<Learned> {
        self.ready(b, h).await?;
        self.valid(b, h).await?;
        if shadow == self.c.addr {
            return Err(Error::Invalid(crate::Invalid::Model));
        }
        let n = Client::new(shadow);
        let d = Learned {
            residual: [
                self.read(b, h, 0x12).await?,
                self.read(b, h, 0x22).await?,
                self.read(b, h, 0x32).await?,
                self.read(b, h, 0x42).await?,
            ],
            rcomp0: n.read_reg16_le(b, h, 0xa6).await.map_err(bus)?,
            tempco: n.read_reg16_le(b, h, 0xa7).await.map_err(bus)?,
            full_nom: self.read(b, h, 0x23).await?,
            full_rep: self.read(b, h, FULL_CAP_REP).await?,
            cycles: self.read(b, h, CYCLES).await?,
        };
        self.valid(b, h).await?;
        Ok(d)
    }
    /// Read child interrupt bits. POR is sticky until a successful model load.
    pub async fn pending<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u16> {
        self.read(b, h, INT_STS).await
    }
    pub(crate) async fn locks<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        mask: u16,
        on: bool,
    ) -> Result<()> {
        let old = self.read(b, h, USR).await?;
        let value = if on { old | mask } else { old & !mask };
        // The part requires two consecutive, identical writes.
        self.write(b, h, USR, value).await?;
        self.write(b, h, USR, value).await?;
        if self.read(b, h, USR).await? & mask != value & mask {
            return Err(Error::Device(Fault::Mismatch(USR)));
        }
        Ok(())
    }
    /// Reinstate all user locks after a cancelled transaction.
    pub async fn secure<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.locks(b, h, ALL, true).await
    }
    pub(crate) async fn finish<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        mask: u16,
        result: Result<()>,
    ) -> Result<()> {
        if result != Err(Error::Gone) {
            self.locks(b, h, mask, true).await?;
        }
        result
    }
    async fn protected<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        r: u8,
        v: u16,
    ) -> Result<()> {
        let result = async {
            self.locks(b, h, RLOCK, false).await?;
            self.write(b, h, r, v).await
        }
        .await;
        self.finish(b, h, RLOCK, result).await
    }
    /// Write the active-high interrupt mask.
    pub async fn mask<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mask: u16,
    ) -> Result<()> {
        if !Alerts::MASK.contains(Alerts(mask)) {
            return Err(Error::Invalid(crate::Invalid::Mask));
        }
        self.protected(b, h, INT_MASK, mask).await?;
        if self.read(b, h, INT_MASK).await? & Alerts::MASK.0 != mask {
            return Err(Fault::Mismatch(INT_MASK).into());
        }
        Ok(())
    }
    /// Enabled gauge causes. Acknowledge only handled events. A reset
    /// needs model reload. Presence is a live state.
    pub async fn alerts<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Alerts> {
        let mask = self.read(b, h, INT_MASK).await?;
        Ok(Alerts(self.pending(b, h).await? & !mask & Alerts::MASK.0))
    }
    /// Clear only handled events. Leave POR for model reload and avoid
    /// writing battery presence and reserved bits. Delay IRQ rearming by
    /// 500 ms as in max77779_fg_irq_thread_fn.
    pub async fn ack<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        handled: u16,
    ) -> Result<()> {
        let bits = handled & Alerts::EVENTS.0;
        if bits != 0 {
            self.protected(b, h, INT_STS, bits).await?;
        }
        Ok(())
    }
}
