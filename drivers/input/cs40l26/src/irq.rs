//! Threaded event worker. linux: cs40l26_handle_pre_irq,
//! cs40l26_mbox_buffer_read, cs40l26_handle_mbox_buffer and
//! cs40l26_error_release.
use crate::{
    Calibration, Controller, Error, Fault, Result, State, Wait,
    ctrl::{Runtime, live, set},
    regs::{
        ERROR_RELEASE, IRQ1_EINT_1, IRQ1_MASK_1, IRQ1_STATUS, PWRMGT_STS, VBBR_STATUS, VPBR_STATUS,
    },
};
use cirrus_dsp::{Register, Transport};
use hw::{Bound, Diag, Sleep, lifecycle::enter, wait::Paced};
/// Native active-low level used by the threaded shared IRQ.
pub const TRIGGER: gpio::Trigger = gpio::Trigger::Low;
/// Combined wake source.
pub const WAKE_ANY: u32 = 1 << 8;
/// Wake by GP1.
pub const WAKE_GPIO1: u32 = 1 << 9;
/// Wake by control-port access.
pub const WAKE_I2C: u32 = 1 << 14;
/// Boost overvoltage, undervoltage or short, thermal shutdown or amplifier short.
pub const PROTECTION: u32 = 0x0c70_0000;
/// Boost current limit.
pub const IPK: u32 = 1 << 23;
/// DC watchdog edges.
pub const WATCHDOG: u32 = 3 << 28;
/// HALO event queued.
pub const MAILBOX: u32 = 1 << 31;
/// Implemented interrupts in the first bank.
pub const SOURCES: u32 = 0x7fff | PROTECTION | IPK | WATCHDOG | MAILBOX;
/// VP brownout and attenuation clear, second bank.
pub const VP: u32 = 3 << 17;
/// VBST brownout and attenuation clear, second bank.
pub const VBST: u32 = 3 << 19;
/// Decoded HALO mailbox notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// Host effect started.
    Triggered,
    /// Host effect completed.
    Complete,
    /// Edge-triggered effect started.
    GpioTriggered,
    /// Edge-triggered effect completed.
    GpioComplete,
    /// ASP stream started.
    AspTriggered,
    /// ASP stream stopped.
    AspComplete,
    /// Firmware initialized.
    Init,
    /// PM wake.
    Awake,
    /// Calibration started.
    Started(Calibration),
    /// Calibration completed.
    Done(Calibration),
    /// Load characterization failed.
    CalibrationError,
    /// System command acknowledged.
    Ack,
    /// Logger watermark payload.
    Watermark(u32),
    /// DSP panic with firmware-specific code.
    Panic(u32),
    /// Unrecognized firmware message.
    Other(u32),
}

impl Event {
    /// Retain unknown payloads for the caller.
    pub const fn decode(message: u32) -> Self {
        match message {
            0x0100_0000 => Self::Complete,
            0x0100_0001 => Self::GpioComplete,
            0x0100_0002 => Self::AspComplete,
            0x0100_0010 => Self::Triggered,
            0x0100_0011 => Self::GpioTriggered,
            0x0100_0012 => Self::AspTriggered,
            0x0200_0000 => Self::Init,
            0x0200_0002 => Self::Awake,
            0x0700_0010 => Self::Started(Calibration::Load),
            0x0700_0011 => Self::Started(Calibration::Resonance),
            0x0700_0012 => Self::Started(Calibration::Resistance),
            0x0700_0014 => Self::Started(Calibration::Inductance),
            0x0700_0018 => Self::Started(Calibration::Equalizer),
            0x0700_0021 => Self::Done(Calibration::Resonance),
            0x0700_0022 => Self::Done(Calibration::Resistance),
            0x0700_0024 => Self::Done(Calibration::Inductance),
            0x0700_0028 => Self::Done(Calibration::Equalizer),
            0x0700_0030 => Self::Done(Calibration::Load),
            0x0700_0040 => Self::CalibrationError,
            0x0a00_0000 => Self::Ack,
            word if word & 0x1f00_0000 == 0x0c00_0000 => Self::Panic(word & 0x00ff_ffff),
            word if word & 0x1f00_0000 == 0x0d00_0000 => Self::Watermark(word & 0x00ff_ffff),
            word => Self::Other(word),
        }
    }
}
/// One interrupt and up to one queued event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    /// Unmasked events before acknowledgement.
    pub active: [u32; 2],
    /// Latched wake sources.
    pub wake: Option<u8>,
    /// Raw VP attenuation on a brownout event.
    pub vp: Option<u8>,
    /// Raw VBST attenuation on a brownout event.
    pub vbst: Option<u8>,
    /// Mailbox notification, if any.
    pub event: Option<Event>,
    /// Queue still contains data, call the worker again.
    pub more: bool,
}

/// Validated event read and next cursor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Queue {
    /// Absolute register address of oldest event.
    pub read: u32,
    /// Next read pointer to publish.
    pub next: u32,
    /// At least one more message remains.
    pub more: bool,
}

impl Queue {
    /// Decode QUEUE_BASE, length in words, write pointer and read pointer.
    /// Never follow an unchecked DSP-provided host register address.
    pub fn parse([base, len, write, read]: [u32; 4]) -> Result<Option<Self>> {
        let bad = Error::Device(Fault::Queue);
        let end = base
            .checked_add(len.checked_mul(4).ok_or(bad)?)
            .ok_or(bad)?;
        let valid = [
            (0x0240_0000, 0x0240_6000),
            (0x0280_0000, 0x0280_8000),
            (0x0300_0000, 0x0300_0ffc),
            (0x0340_0000, 0x0340_1ff8),
        ]
        .iter()
        .any(|&(min, max)| base >= min && end <= max);
        if !valid
            || len < 2
            || (base | read | write) & 3 != 0
            || !(base..end).contains(&read)
            || !(base..end).contains(&write)
        {
            return Err(bad);
        }
        if read == write {
            return Ok(None);
        }
        let next = if read + 4 == end { base } else { read + 4 };
        Ok(Some(Self {
            read,
            next,
            more: next != write,
        }))
    }
}
async fn queue<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    rt: Runtime<'_>,
) -> Result<Option<Queue>> {
    let mut bytes = [0; 16];
    io.read_block(h, rt.queue, &mut bytes).await?;
    let status = live(io.read(h, rt.status).await?)?;
    if status != 0 {
        return Err(Error::Device(Fault::Overflow(status)));
    }
    let desc = core::array::from_fn(|i| u32::from_be_bytes(bytes.as_chunks::<4>().0[i]));
    Queue::parse(desc)
}
async fn pop<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    rt: Runtime<'_>,
    state: &mut State,
) -> Result<(Option<Event>, bool)> {
    let Some(q) = queue(io, h, rt).await? else {
        return Ok((None, false));
    };
    let event = Event::decode(io.read(h, Register::new(q.read as usize)).await?);
    if *state != State::Starting {
        enter(h, state, State::Starting);
    }
    set(io, h, rt.read, q.next).await?;
    Ok((Some(event), q.more))
}
async fn release<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    active: u32,
) -> Result<()> {
    for (bit, strobe) in [(20, 3), (21, 4), (22, 2), (26, 6), (27, 1)] {
        if active & (1 << bit) == 0 {
            continue;
        }
        let hold = live(io.read(h, ERROR_RELEASE).await?)? & !(1 << strobe);
        for value in [hold, hold | 1 << strobe, hold] {
            io.write(h, ERROR_RELEASE, value).await?;
        }
        if live(io.read(h, ERROR_RELEASE).await?)? & (1 << strobe) != 0 {
            return Err(Error::Device(Fault::Readback(ERROR_RELEASE.offset)));
        }
    }
    Ok(())
}
pub(crate) async fn protection<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
) -> Result<u32> {
    let status = live(io.read(h, IRQ1_EINT_1).await?)?;
    if status & PROTECTION != 0 {
        return Err(Error::Device(Fault::Protection(status & PROTECTION)));
    }
    Ok(status)
}
impl Controller<'_> {
    /// More queued events were observed. Consume them with [Self::wait],
    /// [Self::service_irq] or [Self::next_event]. A false result does not
    /// exclude events that have arrived since the last observation.
    pub const fn pending_events(&self) -> bool {
        self.pending
    }
    /// Effect and calibration notices carry no host token. Do not let
    /// an old completion settle the next operation.
    pub(crate) async fn before_request<
        T: Transport<Error = Error> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        io: &mut T,
        h: &H,
        rt: Runtime<'_>,
    ) -> Result<()> {
        let status = protection(io, h).await?;
        if self.pending || (status & MAILBOX != 0 && queue(io, h, rt).await?.is_some()) {
            self.pending = true;
            return Err(Error::Invalid(crate::Invalid::Pending));
        }
        Ok(())
    }
    fn track<H: Diag + ?Sized>(&mut self, h: &H, event: Event) -> Result<()> {
        match event {
            Event::GpioTriggered => self.gpio_playing = true,
            Event::GpioComplete => self.gpio_playing = false,
            Event::Complete if matches!(self.state, State::Playing | State::Stopping) => {
                self.playing = None;
                enter(h, &mut self.state, State::Ready);
            }
            Event::Done(what) if self.calibration == Some(what) => {
                self.calibration = None;
                enter(h, &mut self.state, State::Ready);
            }
            Event::CalibrationError => {
                self.calibration = None;
                enter(h, &mut self.state, State::Failed);
                return Err(Error::Device(Fault::Calibration));
            }
            Event::Panic(code) => {
                enter(h, &mut self.state, State::Failed);
                return Err(Error::Device(Fault::Panic(code)));
            }
            _ => {}
        }
        Ok(())
    }
    pub(crate) async fn event<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        rt: Runtime<'_>,
    ) -> Result<Option<Event>> {
        let previous = self.state;
        let result = pop(io, h, rt, &mut self.state).await;
        let (event, more) = if previous == self.state {
            result?
        } else {
            self.finish(h, previous, result)?
        };
        self.pending = more;
        if let Some(event) = event {
            self.track(h, event)?;
        }
        Ok(event)
    }
    /// Poll one queue message without requiring a GPIO interrupt. Useful
    /// if interrupts are masked during power transitions. Once a message
    /// is read, verify the host read pointer before reporting it. On
    /// cancellation in [State::Starting] or failed publication, reset.
    pub async fn next_event<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<Option<Event>> {
        let rt = self.active()?;
        self.event(io, h, rt).await
    }
    /// Service one hardware snapshot and one firmware message. Drain
    /// while `more` is set, then resample the parent line. An active
    /// protection bit is reported even after its release pulse. Reset
    /// before continuing if acknowledgement fails or cancellation leaves
    /// the controller in [State::Starting].
    pub async fn service_irq<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<Option<Report>> {
        if self.state == State::Sleeping {
            self.resume(io, h).await?;
        }
        let rt = self.active()?;
        let mut active = [0u32; 2];
        if live(io.read(h, IRQ1_STATUS).await?)? & 1 != 0 {
            for (i, v) in active.iter_mut().enumerate() {
                *v = live(io.read(h, IRQ1_EINT_1.at(i, 4)).await?)?
                    & !io.read(h, IRQ1_MASK_1.at(i, 4)).await?;
            }
        }
        if active == [0, 0] && !self.pending {
            return Ok(None);
        }
        let previous = self.state;
        enter(h, &mut self.state, State::Starting);
        let result = self.acknowledge_irq(io, h, rt, active).await;
        let report = self.finish(h, previous, result)?;
        self.pending = report.more;
        if let Some(event) = report.event {
            self.track(h, event)?;
        }
        Ok(Some(report))
    }
    async fn acknowledge_irq<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        rt: Runtime<'_>,
        active: [u32; 2],
    ) -> Result<Report> {
        self.pending |= active[0] & MAILBOX != 0;
        for (i, &mask) in active.iter().enumerate() {
            if mask != 0 {
                io.write(h, IRQ1_EINT_1.at(i, 4), mask).await?;
            }
        }
        let wake = if active[0] & WAKE_ANY != 0 {
            Some(((live(io.read(h, PWRMGT_STS).await?)? >> 4) & 0x3f) as u8)
        } else {
            None
        };
        let vp = if active[1] & VP != 0 {
            Some(live(io.read(h, VPBR_STATUS).await?)? as u8)
        } else {
            None
        };
        let vbst = if active[1] & VBST != 0 {
            Some(live(io.read(h, VBBR_STATUS).await?)? as u8)
        } else {
            None
        };
        release(io, h, active[0]).await?;
        let (event, more) = if self.pending {
            pop(io, h, rt, &mut self.state).await?
        } else {
            (None, false)
        };
        Ok(Report {
            active,
            wake,
            vp,
            vbst,
            event,
            more,
        })
    }
    /// Wait for a pending effect or calibration. Pass every decoded
    /// message to the caller, including unrelated GPIO and logger events.
    pub async fn wait<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        bound: Bound,
        mut observe: impl FnMut(Event),
    ) -> Result<()> {
        let rt = self.active()?;
        if self.state == State::Streaming {
            return Err(crate::ctrl::BAD_STATE);
        }
        let mut pace = Paced::start(h, Wait::Completion, bound);
        while self.state != State::Ready || self.gpio_playing || self.pending {
            if let Some(event) = self.event(io, h, rt).await? {
                observe(event);
            }
            if self.state == State::Ready && !self.gpio_playing && !self.pending {
                break;
            }
            pace.not_yet_unread().await?;
        }
        pace.ready(Ok(()))
    }
}
