//! ADC_TM5 and ADC_TM7 threshold measurement workers.
use crate::{
    Channel, Config, Error, Fault, Generation, Invalid, Result, Revision, Sampling, Unsupported,
    Wait, error::bus, mailbox::Model, wire::Fields,
};
use hw::{Diag, Sleep, wait::Paced};
use spmi::Spmi;
mod irq;

const HS: u8 = 0x0d;
const SLOTS: u8 = 0x0f;
const EN: u8 = 0x46;
const REQ: u8 = 0x47;
const ENABLE: u8 = 0x80;
/// TM5 global sampling and measurement interval codes.
#[derive(Clone, Copy, Debug)]
pub struct Timers {
    /// All slots on the peripheral use this sampling rate.
    pub sampling: Sampling,
    /// Timer 1, 2, 3 hardware selectors.
    pub intervals: [u8; 3],
}
impl Timers {
    /// linux: adc-tm.h ADC_TM_TIMER1..3.
    pub const LINUX: Self = Self {
        sampling: Sampling {
            decimation: 840,
            average: 1,
        },
        intervals: [3, 10, 4],
    };
}
/// Raw comparator thresholds and interval selector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Window {
    /// Low-code trip.
    pub low: Option<u16>,
    /// High-code trip.
    pub high: Option<u16>,
    /// Measurement interval code, 0..=3.
    pub interval: u8,
}
impl Window {
    /// Four threshold bytes followed by enables.
    pub fn encode(self) -> Result<[u8; 5]> {
        let low = self.low.unwrap_or(0);
        let high = self.high.unwrap_or(0x7fff);
        if self.interval > 3
            || self.low.is_none() && self.high.is_none()
            || high > 0x7fff
            || low > 0x7fff
            || matches!((self.low,self.high),(Some(l),Some(h)) if l>=h)
        {
            return Err(Error::Invalid(Invalid::Window));
        }
        let en = ENABLE | u8::from(self.low.is_some()) | (u8::from(self.high.is_some()) << 1);
        let [l0, l1] = low.to_le_bytes();
        let [h0, h1] = high.to_le_bytes();
        Ok([l0, l1, h0, h1, en])
    }
    /// Enables followed by four threshold bytes, as the mailbox takes them.
    /// Its ratios fill 16 bits on Gen4 and an off side takes the end of the
    /// range. linux: adc_tm5_gen3_configure.
    pub fn limits(self, model: Model) -> Result<[u8; 5]> {
        let end = match model {
            Model::Gen3 => 0x7fff,
            Model::Gen4 => u16::MAX,
        };
        let low = self.low.unwrap_or(0);
        let high = self.high.unwrap_or(end);
        if !(2..=4).contains(&self.interval)
            || self.low.is_none() && self.high.is_none()
            || low >= high
            || high > end
        {
            return Err(Invalid::Window.into());
        }
        let en = u8::from(self.low.is_some()) | (u8::from(self.high.is_some()) << 1);
        let [l0, l1] = low.to_le_bytes();
        let [h0, h1] = high.to_le_bytes();
        Ok([en, l0, l1, h0, h1])
    }
}
/// IRQ events for armed slots. Read at most eight held codes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Irq {
    /// Bitmap of low events.
    pub low: u8,
    /// Bitmap of high events.
    pub high: u8,
    /// Codes indexed by slot. Only fired indices are populated.
    pub codes: [Option<u16>; 8],
}
#[derive(Clone, Copy)]
struct Armed {
    fields: Fields,
    interval: u8,
    thresholds: [u8; 5],
}
/// Exclusive owner of one threshold bank.
pub struct Monitor {
    cfg: Config,
    count: u8,
    timers: Option<Timers>,
    armed: [Option<Armed>; 8],
    delivery: irq::Delivery,
}
impl Monitor {
    /// Hardware generation of this bank.
    pub const fn generation(&self) -> Generation {
        self.cfg.generation
    }

    /// Attach without changing existing monitoring.
    pub const fn new(cfg: Config) -> Self {
        Self {
            cfg,
            count: 0,
            timers: None,
            armed: [None; 8],
            delivery: irq::Delivery::EMPTY,
        }
    }
    /// Discover the slot count. Supply the shared timers for TM5 and
    /// None for TM7. Stop or disable all owned slots before restarting.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        timers: Option<Timers>,
    ) -> Result<u8> {
        if self.pending() || self.armed.iter().any(Option::is_some) {
            return Err(Error::Invalid(Invalid::State));
        }
        if timers.is_some() != (self.cfg.generation == Generation::Adc5) {
            return Err(Error::Invalid(Invalid::Rate));
        }
        let page = self.cfg.page;
        let count = page.byte(b, h, SLOTS).await.map_err(bus)?;
        if !(1..=8).contains(&count) {
            return Err(Error::Unsupported(Unsupported::Slots(count)));
        }
        if let Some(t) = timers {
            let (dec, avg) = t.sampling.fields(Generation::Adc5)?;
            let [first, second, third] = t.intervals;
            if second > 15 || third > 15 {
                return Err(Error::Invalid(Invalid::Rate));
            }
            let timers = [dec, avg | 128, first, (second << 4) | third];
            page.write(b, h, 0x42, &timers).await.map_err(bus)?;
            self.cfg
                .verify(b, h, 0x42, &timers, [3, 0x87, 0xff, 0xff])
                .await?;
        }
        self.timers = timers;
        self.count = count;
        Ok(count)
    }
    /// Configure or replace a slot. The slot index includes any slots
    /// reserved to firmware. Only pass slots assigned to this owner.
    pub async fn arm<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        slot: u8,
        channel: Channel,
        window: Window,
    ) -> Result<()> {
        if self.pending() {
            return Err(Invalid::State.into());
        }
        if slot >= self.count {
            return Err(Error::Invalid(Invalid::Window));
        }
        if self.timers.is_some_and(|t| t.sampling != channel.sampling) {
            return Err(Error::Invalid(Invalid::Rate));
        }
        let fields = channel.fields(self.cfg.generation, Revision { major: 5, minor: 3 })?;
        let arm = Armed {
            fields,
            interval: window.interval,
            thresholds: window.encode()?,
        };
        // Track ownership before a command can reach the device. A failed
        // or cancelled handshake still needs disable during recovery.
        self.armed[usize::from(slot)] = Some(arm);
        self.program(b, h, slot, arm).await?;
        Ok(())
    }
    async fn program<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        slot: u8,
        arm: Armed,
    ) -> Result<()> {
        let page = self.cfg.page;
        let [lo, lo_msb, hi, hi_msb, en] = arm.thresholds;
        let f = arm.fields;
        let tm7 = self.cfg.generation == Generation::Adc7;
        if tm7 {
            // The 14-byte region includes three command registers.
            // Split at both sides to avoid replaying a pending command.
            let mut data = [0; 6];
            page.read(b, h, 0x40, &mut data).await.map_err(bus)?;
            data[0] = f.sid;
            data[1] = (data[1] & 0x13) | (slot << 5) | (arm.interval << 2);
            data[2] = (data[2] & 0xc3) | (f.digital & 0x3c);
            data[3] = f.average | 128;
            data[4] = f.mux;
            data[5] = f.delay;
            page.write(b, h, 0x40, &data).await.map_err(bus)?;
            self.cfg
                .verify(b, h, 0x40, &data, [15, 0xec, 0x3c, 0x87, 0xff, 15])
                .await?;
            page.write(b, h, 0x49, &arm.thresholds).await.map_err(bus)?;
            self.cfg
                .verify(b, h, 0x49, &arm.thresholds, [0xff, 0x7f, 0xff, 0x7f, 0x83])
                .await?;
        } else {
            let base = 0x60 + slot * 8;
            if !page
                .update_checked(b, h, base + 7, 0x83, 0)
                .await
                .map_err(bus)?
            {
                return Err(Fault::Comparator(slot).into());
            }
            if en == 0 {
                return Ok(());
            }
            let control = (f.digital & 0x70) | f.delay;
            let data = [f.mux, lo, lo_msb, hi, hi_msb, arm.interval, control, en];
            page.write(b, h, base, &data).await.map_err(bus)?;
            self.cfg
                .verify(
                    b,
                    h,
                    base,
                    &data,
                    [0xff, 0xff, 0x7f, 0xff, 0x7f, 3, 0x3f, 0x83],
                )
                .await?;
        }
        page.write(b, h, EN, &[ENABLE]).await.map_err(bus)?;
        if tm7 {
            page.write(b, h, HS, &[1]).await.map_err(bus)?;
        }
        page.write(b, h, REQ, &[ENABLE]).await.map_err(bus)?;
        if tm7 {
            let mut wait = Paced::start(h, Wait::Handshake, self.cfg.timeouts.handshake);
            loop {
                let status = page.byte(b, h, HS).await.map_err(bus)?;
                if status & 1 == 0 {
                    wait.ready(());
                    break;
                }
                wait.not_yet(status).await?;
            }
        }
        Ok(())
    }
    /// Disable one previously programmed measurement and discard its events.
    pub async fn disable<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        slot: u8,
    ) -> Result<()> {
        let index = usize::from(slot);
        let mut arm = self
            .armed
            .get(index)
            .copied()
            .flatten()
            .ok_or(Error::Invalid(Invalid::Window))?;
        self.unhold(b, h).await?;
        arm.thresholds[4] = 0;
        self.program(b, h, slot, arm).await?;
        self.retire(b, h, slot).await?;
        self.armed[index] = None;
        Ok(())
    }
    /// Disable all owned comparators.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        for slot in 0..self.count {
            if self.armed[usize::from(slot)].is_some() {
                self.disable(b, h, slot).await?;
            }
        }
        self.count = 0;
        Ok(())
    }
}
