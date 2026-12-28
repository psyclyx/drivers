//! ADC5 Gen3 and Gen4: conversions and threshold monitors requested
//! through shared memory pages (SDAM) of the primary PMIC.
//! linux: qcom-spmi-adc5-gen3.c.
//!
//! The ADC firmware owns the converters of every PMIC on both buses. A
//! request is eight or twelve bytes in a page followed by the doorbell.
//! Each page has eight slots. Slot 0 of the first page takes immediate
//! conversions, the others are periodic measurements with thresholds.
use crate::{
    Calibration, Channel, Error, Fault, Generation, Invalid, Irq, Result, Revision, State,
    Unsupported, Wait, Window,
    channel::Voltage,
    error::bus,
    ntc::{Scale, Trips},
    scale::Temperature,
};
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::Paced,
};
use spmi::{Peripheral, Spmi};

const HS: u8 = 0x45;
const STATUS1: u8 = 0x46;
const EOC_CLR: u8 = 0x4b;
const TM_HIGH_STS_CLR: u8 = 0x4c;
const CONV_ERR_CLR: u8 = 0x4e;
const SID: u8 = 0x4f;
const PERPH_CH: u8 = 0x50;
const CH_EN: u8 = 0x56;
const DATA: u8 = 0x5c;
const CONV_ERROR_STS: u8 = 0x6e;
const CONV_REQ: u8 = 0xe5;
const REQUEST: u8 = 0x80;
const IMMEDIATE: u8 = 1;
const FAULT: u8 = 0x80;

/// Mailbox revision. It fixes the ratiometric full scale and the reach of
/// a virtual channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Model {
    /// One bus, 14-bit ratios.
    Gen3,
    /// Two buses, 16-bit ratios.
    Gen4,
}
/// Mailbox timings.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// The firmware takes the previous request.
    pub ready: Bound,
    /// End of an immediate conversion.
    pub conversion: Bound,
}
impl Timeouts {
    /// linux: adc5_gen3_poll_wait_hs, adc5_gen3_do_conversion. Linux looks
    /// every 50 ms because it also takes the interrupt. This driver polls
    /// at the ADC7 interval within the same deadline.
    pub const LINUX: Self = Self {
        ready: Bound::new(ms(15), us(100)),
        conversion: Bound::new(ms(500), ms(1)),
    };
}
/// Request bytes at SID, before the threshold fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request {
    sid: u8,
    digital: u8,
    average: u8,
    mux: u8,
    delay: u8,
}
impl Request {
    /// Encode a virtual channel: the mux input in bits 7:0, the slave in
    /// bits 12:8 and the bus in bits 14:13.
    /// linux: adc5_get_dt_channel_data, adc5_gen3_configure.
    pub fn new(channel: Channel, model: Model) -> Result<Self> {
        let limit = match model {
            Model::Gen3 => 0x1000,
            Model::Gen4 => 0x8000,
        };
        if channel.id >= limit {
            return Err(Invalid::Channel.into());
        }
        if channel.fresh {
            return Err(Unsupported::Recalibration.into());
        }
        let local = Channel {
            id: channel.id & 0xff,
            ..channel
        };
        let f = local.fields(Generation::Adc7, Revision { major: 5, minor: 3 })?;
        Ok(Self {
            sid: (channel.id >> 8) as u8,
            digital: f.digital,
            average: f.average,
            mux: f.mux,
            delay: f.delay,
        })
    }
    /// Fill in a request, keeping the reserved bits of its old bytes.
    pub fn apply(self, slot: u8, timer: u8, data: &mut [u8; 7]) {
        data[0] = self.sid;
        data[1] = REQUEST | slot;
        data[2] = timer;
        data[3] = (data[3] & 0xc3) | self.digital;
        data[4] = (data[4] & 0x78) | self.average | 0x80;
        data[5] = self.mux;
        data[6] = (data[6] & 0xf0) | self.delay;
    }
}
#[derive(Clone, Copy)]
struct Armed {
    request: Request,
    interval: u8,
    limits: [u8; 5],
}
/// What one page has to deliver. It survives a dropped future.
#[derive(Clone, Copy)]
struct Bank {
    armed: [Option<Armed>; 8],
    // Statuses to clear once the events below are complete.
    ack: Option<[u8; 2]>,
    events: Irq,
    faulted: u8,
}
/// Threshold crossings of one page.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Crossings {
    /// Events by slot within the page.
    pub irq: Irq,
    /// Slots whose measurement stopped on a converter fault and that this
    /// call requested again.
    pub restarted: u8,
}
/// Owner of all the ADC pages. Slot numbers run across them.
pub struct Mailbox<const N: usize> {
    model: Model,
    pages: [Peripheral; N],
    timeouts: Timeouts,
    state: State,
    // An immediate request has been rung and not cleaned up.
    issued: bool,
    banks: [Bank; N],
}
impl<const N: usize> Mailbox<N> {
    /// Attach without a bus transfer. The pages keep the device tree order.
    #[must_use]
    pub const fn new(model: Model, pages: [Peripheral; N], timeouts: Timeouts) -> Self {
        Self {
            model,
            pages,
            timeouts,
            state: State::Attached,
            issued: false,
            banks: [Bank {
                armed: [None; 8],
                ack: None,
                events: Irq {
                    low: 0,
                    high: 0,
                    codes: [None; 8],
                },
                faulted: 0,
            }; N],
        }
    }
    /// Current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Revision given at construction.
    #[must_use]
    pub const fn model(&self) -> Model {
        self.model
    }
    /// Check that every page answers. The pages have no revision to read.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if N == 0 {
            return Err(Invalid::State.into());
        }
        for page in self.pages {
            page.byte(b, h, HS).await.map_err(bus)?;
        }
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    fn running(&self) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => Err(Invalid::State.into()),
            _ => Ok(()),
        }
    }
    /// linux: adc5_gen3_poll_wait_hs.
    async fn ready<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        page: Peripheral,
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Mailbox, self.timeouts.ready);
        loop {
            let status = page.byte(b, h, HS).await.map_err(bus)?;
            if status == 1 && page.byte(b, h, CONV_REQ).await.map_err(bus)? == 0 {
                wait.ready(());
                return Ok(());
            }
            wait.not_yet(status).await?;
        }
    }
    /// Ring for the status clears written before. Without REQUEST in
    /// PERPH_CH the firmware only takes those.
    async fn clear<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        page: Peripheral,
        b: &mut B,
        h: &H,
        offset: u8,
        status: &[u8],
    ) -> Result<()> {
        page.write(b, h, offset, status).await.map_err(bus)?;
        page.write(b, h, PERPH_CH, &[0]).await.map_err(bus)?;
        page.write(b, h, CONV_REQ, &[1]).await.map_err(bus)
    }
    /// Take and clear a converter fault. The slots of periodic
    /// measurements stay noted for the next service.
    /// linux: adc5_gen3_isr, adc5_gen3_clear_conv_fault.
    async fn take_fault<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        bank: usize,
    ) -> Result<u8> {
        let page = self.pages[bank];
        let slots = page.byte(b, h, CONV_ERROR_STS).await.map_err(bus)?;
        self.banks[bank].faulted |= slots;
        Self::clear(page, b, h, CONV_ERR_CLR, &[slots]).await?;
        Ok(slots)
    }
    /// Wait for the immediate conversion in slot 0.
    async fn finished<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let page = self.pages[0];
        let mut wait = Paced::start(h, Wait::Conversion, self.timeouts.conversion);
        loop {
            let mut status = [0; 5];
            page.read(b, h, STATUS1, &mut status).await.map_err(bus)?;
            let [flags, .., done] = status;
            if flags & FAULT != 0 && self.take_fault(b, h, 0).await? & 1 != 0 {
                self.banks[0].faulted &= !1;
                self.issued = false;
                return Err(Fault::Conversion(flags).into());
            }
            if done & 1 != 0 {
                wait.ready(());
                return Ok(());
            }
            wait.not_yet(flags).await?;
        }
    }
    async fn retire<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        Self::clear(self.pages[0], b, h, EOC_CLR, &[1]).await?;
        self.issued = false;
        Ok(())
    }
    /// Collect a conversion whose reader went away, so its end is not
    /// taken for that of the next one. Linux holds a mutex instead.
    async fn settle<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.issued {
            match self.finished(b, h).await {
                Ok(()) | Err(Error::Timeout { .. }) => self.retire(b, h).await?,
                Err(Error::Device(Fault::Conversion(_))) => {}
                Err(e) => return Err(e),
            }
        }
        Ok(())
    }
    /// Convert one channel now. A failed or cancelled request is collected
    /// by the next one. linux: adc5_gen3_do_conversion.
    pub async fn read<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        channel: Channel,
    ) -> Result<u16> {
        self.running()?;
        let request = Request::new(channel, self.model)?;
        enter(h, &mut self.state, State::Converting);
        let value = self.convert(b, h, request).await;
        let next = if value.is_ok() {
            State::Ready
        } else {
            State::Failed
        };
        enter(h, &mut self.state, next);
        value
    }
    async fn convert<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        request: Request,
    ) -> Result<u16> {
        self.settle(b, h).await?;
        let page = self.pages[0];
        self.ready(b, h, page).await?;
        let mut data = [0; 7];
        page.read(b, h, SID, &mut data).await.map_err(bus)?;
        request.apply(0, IMMEDIATE, &mut data);
        store(b, h, page, SID, &data).await?;
        self.issued = true;
        page.write(b, h, CONV_REQ, &[1]).await.map_err(bus)?;
        self.finished(b, h).await?;
        let mut code = [0; 2];
        page.read(b, h, DATA, &mut code).await.map_err(bus)?;
        self.retire(b, h).await?;
        match (self.model, u16::from_le_bytes(code)) {
            // linux: adc5_gen3_read_voltage_data.
            (Model::Gen3, 0x8000) => Err(Fault::Data.into()),
            (_, code) => Ok(code),
        }
    }
    fn locate(slot: u8) -> Result<(usize, u8)> {
        let bank = usize::from(slot / 8);
        if slot == 0 || bank >= N {
            return Err(Invalid::Window.into());
        }
        Ok((bank, slot % 8))
    }
    /// Measure a channel periodically and report when it leaves the
    /// window. The interval is 2, 3 or 4 for 50 ms, 100 ms or 1 s.
    /// linux: adc_tm5_gen3_configure.
    pub async fn arm<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        slot: u8,
        channel: Channel,
        window: Window,
    ) -> Result<()> {
        self.running()?;
        let (bank, index) = Self::locate(slot)?;
        let arm = Armed {
            request: Request::new(channel, self.model)?,
            interval: window.interval,
            limits: window.limits(self.model)?,
        };
        if self.banks[bank].ack.is_some() {
            return Err(Invalid::State.into());
        }
        self.settle(b, h).await?;
        // Own the slot before a request can reach it, so that a failed
        // or cancelled one can still be disabled.
        self.banks[bank].armed[usize::from(index)] = Some(arm);
        self.banks[bank].faulted &= !(1 << index);
        self.program(b, h, bank, index, arm).await
    }
    async fn program<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        bank: usize,
        index: u8,
        arm: Armed,
    ) -> Result<()> {
        let page = self.pages[bank];
        self.ready(b, h, page).await?;
        let mut data = [0; 7];
        page.read(b, h, SID, &mut data).await.map_err(bus)?;
        arm.request.apply(index, arm.interval, &mut data);
        store(b, h, page, SID, &data).await?;
        store(b, h, page, CH_EN, &arm.limits).await?;
        page.write(b, h, CONV_REQ, &[1]).await.map_err(bus)
    }
    /// Arm a 100 kΩ thermistor between two temperatures.
    /// linux: adc_tm5_gen3_set_trip_temp.
    pub async fn arm_thermal<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        slot: u8,
        channel: Channel,
        trips: Trips,
    ) -> Result<()> {
        let gen4 = matches!(trips.scale, Scale::Gen4 | Scale::Gen4Linux);
        if channel.calibration != Calibration::Ratiometric
            || trips.scale == Scale::Tm5
            || gen4 != (self.model == Model::Gen4)
        {
            return Err(Invalid::Scale.into());
        }
        let window = trips.resolve()?;
        self.arm(b, h, slot, channel, window).await
    }
    /// Stop one periodic measurement and drop its events.
    /// linux: adc5_gen3_exit.
    pub async fn disable<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        slot: u8,
    ) -> Result<()> {
        let (bank, index) = Self::locate(slot)?;
        if self.banks[bank].armed[usize::from(index)].is_none() {
            return Err(Invalid::Window.into());
        }
        self.settle(b, h).await?;
        let page = self.pages[bank];
        self.ready(b, h, page).await?;
        store(b, h, page, PERPH_CH, &[REQUEST | index, 0]).await?;
        page.write(b, h, CONV_REQ, &[1]).await.map_err(bus)?;
        let state = &mut self.banks[bank];
        let keep = !(1 << index);
        state.armed[usize::from(index)] = None;
        state.faulted &= keep;
        state.events.low &= keep;
        state.events.high &= keep;
        state.events.codes[usize::from(index)] = None;
        Ok(())
    }
    /// Stop every measurement of this owner and refuse new requests.
    /// After an error call it again. linux: adc5_gen3_exit.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.settle(b, h).await?;
        for slot in 1..8 * N {
            if self.banks[slot / 8].armed[slot % 8].is_some() {
                self.disable(b, h, slot as u8).await?;
            }
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Collect the crossings of one page from its interrupt. The samples
    /// are saved before their status is cleared, so call again after a bus
    /// error or a dropped future. A crossed slot stays armed and reports
    /// again on its next measurement: give it a new window.
    /// linux: adc5_gen3_isr, tm_handler_work, tm_err_handler_work.
    pub async fn take_irq<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        bank: usize,
    ) -> Result<Crossings> {
        self.running()?;
        let page = *self.pages.get(bank).ok_or(Invalid::Window)?;
        if self.banks[bank].ack.is_none() {
            let mut status = [0; 4];
            page.read(b, h, STATUS1, &mut status).await.map_err(bus)?;
            let [flags, _, high, low] = status;
            if flags & FAULT != 0 {
                let slots = self.take_fault(b, h, bank).await?;
                if bank == 0 && slots & 1 != 0 {
                    // The abandoned immediate conversion ended here.
                    self.issued = false;
                }
            }
            if high | low != 0 {
                let mut data = [0; 16];
                let (front, back) = data.split_at_mut(8);
                page.read(b, h, DATA, front).await.map_err(bus)?;
                page.read(b, h, DATA + 8, back).await.map_err(bus)?;
                let state = &mut self.banks[bank];
                state.events = Irq::default();
                for (i, (arm, code)) in state.armed.iter().zip(data.as_chunks::<2>().0).enumerate()
                {
                    let Some(arm) = arm else { continue };
                    let bit = 1 << i;
                    state.events.low |= low & bit & ((arm.limits[0] & 1) << i);
                    state.events.high |= high & bit & ((arm.limits[0] >> 1) << i);
                    if (state.events.low | state.events.high) & bit != 0 {
                        state.events.codes[i] = Some(u16::from_le_bytes(*code));
                    }
                }
                state.ack = Some([high, low]);
            }
        }
        if let Some(status) = self.banks[bank].ack {
            Self::clear(page, b, h, TM_HIGH_STS_CLR, &status).await?;
            self.banks[bank].ack = None;
        }
        let mut restarted = 0;
        for index in 0..8 {
            let state = &self.banks[bank];
            let bit = 1 << index;
            if state.faulted & bit == 0 {
                continue;
            }
            if let Some(arm) = state.armed[usize::from(index)] {
                self.program(b, h, bank, index, arm).await?;
                restarted |= bit;
            }
            self.banks[bank].faulted &= !bit;
        }
        Ok(Crossings {
            irq: core::mem::take(&mut self.banks[bank].events),
            restarted,
        })
    }
}
/// Write request bytes and read them back. The pages are plain memory
/// until the doorbell, so all bits must hold.
async fn store<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized, const L: usize>(
    b: &mut B,
    h: &H,
    page: Peripheral,
    offset: u8,
    data: &[u8; L],
) -> Result<()> {
    page.write(b, h, offset, data).await.map_err(bus)?;
    let mut now = [0; L];
    page.read(b, h, offset, &mut now).await.map_err(bus)?;
    match now.iter().zip(data).position(|(a, b)| a != b) {
        Some(i) => Err(Fault::Settings(offset.saturating_add(i as u8)).into()),
        None => Ok(()),
    }
}
impl<B: Spmi + ?Sized, const N: usize> adc::Voltage<B> for Mailbox<N> {
    type Channel = Voltage;
    type Error = Error;
    async fn microvolts<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        channel: Voltage,
    ) -> Result<u32> {
        channel.check()?;
        let code = self.read(b, h, channel.channel).await?;
        Ok(channel.divider.voltage(code)?.cast_unsigned())
    }
}
/// One temperature input on a borrowed mailbox.
pub struct Thermometer<'a, const N: usize> {
    /// Conversion engine after start.
    pub adc: &'a mut Mailbox<N>,
    /// Virtual channel and sampling.
    pub channel: Channel,
    /// Transfer function. `Ratio` codes must have the scale of the model.
    pub scale: Temperature<'a>,
}
impl<B: Spmi + ?Sized, const N: usize> thermal::Sensor<B> for Thermometer<'_, N> {
    type Error = Error;
    async fn temperature<H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H) -> Result<i32> {
        let wanted = match (self.scale, self.adc.model) {
            (Temperature::Ratio(..), Model::Gen3) | (Temperature::Ratio16(..), Model::Gen4) => {
                Calibration::Ratiometric
            }
            (Temperature::Die | Temperature::DieLite | Temperature::Charger7, _) => {
                Calibration::Absolute
            }
            _ => return Err(Invalid::Scale.into()),
        };
        if self.channel.calibration != wanted {
            return Err(Invalid::Scale.into());
        }
        let code = self.adc.read(b, h, self.channel).await?;
        self.scale.convert(code, crate::scale::Divider::UNITY)
    }
}
