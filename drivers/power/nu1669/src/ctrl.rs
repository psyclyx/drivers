//! Command buffer, power paths, events and in-band packets.
use crate::error::bus;
use crate::wire::{self, info, reg};
use crate::{
    Error, Events, Fault, FodMode, Invalid, Limits, Message, Profile, Result, Sample, Trip,
    Unsupported, Wait,
};
use core::time::Duration;
use gpio::{Gpio, Line};
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::ms,
    wait::{Paced, delay},
};
use i2c::{Addr, Client, I2c};

/// Hardware waits.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// Command buffer. I2C_BUSY_WAIT polls of 1 ms.
    pub buffer: Bound,
    /// Direct path settling.
    pub direct: Duration,
    /// Standby exit.
    pub wake: Duration,
    /// Firmware self-check.
    pub check: Duration,
    /// Programming access. MTP_UNLOCK_TIMES polls of 1 ms.
    pub unlock: Bound,
    /// Memory word. MTP_BUSY_WAIT polls of 100 µs.
    pub program: Bound,
    /// Restart after programming.
    pub restart: Duration,
}
impl Timeouts {
    /// Values in the vendor driver.
    pub const LINUX: Self = Self {
        buffer: Bound::new(ms(30), ms(1)),
        direct: ms(50),
        wake: ms(10),
        check: ms(100),
        unlock: Bound::new(ms(10), ms(1)),
        program: Bound::new(ms(12), hw::time::us(100)),
        restart: ms(30),
    };
}
/// Board settings.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Seven-bit target address.
    pub address: Addr,
    /// Ceilings for setpoints and measurements.
    pub limits: Limits,
    /// Waits.
    pub timeouts: Timeouts,
}
impl Config {
    /// Vendor waits.
    #[must_use]
    pub const fn new(address: Addr, limits: Limits) -> Self {
        Self {
            address,
            limits,
            timeouts: Timeouts::LINUX,
        }
    }
}
/// The RX enable signal, low on the pin when enabled on this phone.
pub struct Enable<'a, G: Gpio + ?Sized> {
    /// GPIO controller.
    pub gpio: &'a mut G,
    /// Pin and polarity.
    pub line: Line<G::Pin>,
}
impl<G: Gpio + ?Sized> Enable<'_, G> {
    fn set(&mut self, on: bool) -> Result<()> {
        self.line
            .write(self.gpio, on)
            .map_err(|_| Fault::Gpio.into())
    }
}
/// Power path state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Not touched.
    Attached,
    /// A power change or programming is in progress or was cancelled.
    Changing,
    /// Receiving through the regulator.
    Receiving,
    /// Receiving through the direct path.
    Direct,
    /// Transmitting.
    Transmitting,
    /// Power paths off.
    Stopped,
    /// Stopped by a fault. Power paths off.
    Failed,
    /// Power may still flow.
    Unconfirmed,
    /// The I²C adapter was removed. RX enable is off.
    Gone,
}
hw::staged! {
    State{
        Attached=>Attached,Changing=>Handoff,Receiving=>Running,Direct=>Running,
        Transmitting=>Running,Stopped=>Stopped,Failed=>Failed,Unconfirmed=>Failed,
        Gone=>Failed,
    }
}
/// Result of an event interrupt.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Serviced {
    /// Acknowledged flags.
    pub events: Events,
    /// Packet from the transmitter, if one arrived.
    pub packet: Option<[u8; 6]>,
}

/// One NU1669.
pub struct Controller {
    pub(crate) cfg: Config,
    client: Client,
    pub(crate) state: State,
    // The buffer is marked busy by this driver and was not triggered.
    owned: bool,
    trip: Option<Trip>,
}
impl Controller {
    /// Check settings without accessing the device.
    pub fn new(cfg: Config) -> Result<Self> {
        if cfg.address.is_ten_bit() || !cfg.address.is_valid_strict() {
            return Err(Invalid::Address(cfg.address.raw()).into());
        }
        cfg.limits.validate()?;
        Ok(Self {
            cfg,
            client: Client::new(cfg.address),
            state: State::Attached,
            owned: false,
            trip: None,
        })
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Reason for the last protective stop.
    #[must_use]
    pub const fn last_trip(&self) -> Option<Trip> {
        self.trip
    }

    pub(crate) async fn read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        at: u16,
        out: &mut [u8],
    ) -> Result<()> {
        self.client
            .write_read(b, h, &at.to_be_bytes(), out)
            .await
            .map_err(bus)
    }
    pub(crate) async fn write<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        at: u16,
        value: u8,
    ) -> Result<()> {
        let [hi, lo] = at.to_be_bytes();
        self.client.send(b, h, &[hi, lo, value]).await.map_err(bus)
    }
    pub(crate) async fn info<const N: usize, B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        at: u8,
    ) -> Result<[u8; N]> {
        let mut v = [0; N];
        self.read(b, h, reg::INFO + u16::from(at), &mut v).await?;
        Ok(v)
    }
    /// Wait until the firmware took the last buffered write.
    async fn released<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Buffer, self.cfg.timeouts.buffer);
        loop {
            let mut v = [0];
            self.read(b, h, reg::BUSY, &mut v).await?;
            if v == [0] {
                return wait.ready(Ok(()));
            }
            wait.not_yet(v[0]).await?;
        }
    }
    /// Buffered write, `__nu1669_reg_write`. The vendor driver goes ahead
    /// when the buffer stays busy. This one does so only if it marked the
    /// buffer itself and never triggered it.
    pub(crate) async fn put<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        at: u8,
        data: &[u8],
    ) -> Result<()> {
        if data.is_empty() || data.len() > wire::MAX_WRITE {
            return Err(Invalid::Length(data.len()).into());
        }
        match self.released(b, h).await {
            Err(Error::Timeout { .. }) if self.owned => {}
            r => r?,
        }
        self.owned = true;
        self.write(b, h, reg::BUSY, 1).await?;
        let len = u8::try_from(data.len()).unwrap_or(0);
        self.write(b, h, reg::LENGTH, len).await?;
        let mut frame = [0; wire::MAX_WRITE + 2];
        let [hi, lo] = reg::DATA.to_be_bytes();
        frame[0] = hi;
        frame[1] = lo;
        frame[2..2 + data.len()].copy_from_slice(data);
        self.client
            .send(b, h, &frame[..2 + data.len()])
            .await
            .map_err(bus)?;
        self.write(b, h, reg::OFFSET, at).await?;
        self.owned = false;
        Ok(())
    }

    const fn receiving(&self) -> Result<()> {
        match self.state {
            State::Receiving | State::Direct => Ok(()),
            _ => Err(Error::Invalid(Invalid::State)),
        }
    }
    const fn stopped(&self) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped | State::Failed => Ok(()),
            _ => Err(Error::Invalid(Invalid::State)),
        }
    }
    /// The device carries firmware for this customer. `nu1669_ic_fw_is_valid`.
    pub(crate) async fn identity<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let [lo, hi, hardware, customer] = self.info(b, h, info::IDENTITY).await?;
        let chip = u16::from_le_bytes([lo, hi]);
        if (chip, hardware, customer) != (wire::CHIP, wire::HARDWARE, wire::CUSTOMER) {
            return Err(Unsupported::Identity(chip, hardware, customer).into());
        }
        Ok(())
    }
    /// Ask the firmware to check itself and return its version, or zero
    /// or 0xff if the check failed. `nu1669_checksum_fw`.
    pub(crate) async fn checksum<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        self.put(b, h, info::CHECK, &[1]).await?;
        delay(h, self.cfg.timeouts.check).await;
        Ok(self.info::<1, _, _>(b, h, info::VERSION).await?[0])
    }

    /// Open the direct path and confirm it.
    async fn open<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.put(b, h, info::DIRECT, &[0]).await?;
        delay(h, self.cfg.timeouts.direct).await;
        if self.info::<1, _, _>(b, h, info::DIRECT_STATE).await?[0] & 1 != 0 {
            return Err(Fault::Unconfirmed.into());
        }
        Ok(())
    }
    /// Stop power in both directions. RX enable goes first because it
    /// does not depend on the bus or the firmware.
    async fn cut<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rx: &mut Enable<'_, G>,
        transmitter: bool,
        after: State,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Changing);
        let gate = rx.set(false);
        let sent = if transmitter {
            // The coil is off once the firmware took the command.
            match self.put(b, h, info::COMMAND, &[0]).await {
                Ok(()) => self.released(b, h).await,
                r => r,
            }
        } else {
            self.open(b, h).await
        };
        // With RX enable off the receiver may lose power and stop
        // answering. The transmitter runs from the boost supply, so only
        // its command counts.
        if gate.is_err() || (transmitter && sent.is_err()) {
            enter(h, &mut self.state, State::Unconfirmed);
            return Err(Fault::Unconfirmed.into());
        }
        if sent == Err(Error::Gone) {
            enter(h, &mut self.state, State::Gone);
            return Err(Error::Gone);
        }
        hw::ignore(h, Wait::Buffer, sent);
        enter(h, &mut self.state, after);
        Ok(())
    }
    /// Cut power, then report `why`.
    async fn fail<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rx: &mut Enable<'_, G>,
        why: Error,
    ) -> Error {
        if let Error::Device(Fault::Tripped(t)) = why {
            self.trip = Some(t);
        }
        let transmitter = self.state == State::Transmitting;
        self.cut(b, h, rx, transmitter, State::Failed)
            .await
            .err()
            .unwrap_or(why)
    }

    /// Enable the receiver and check its firmware. RX enable is released
    /// again if that fails.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rx: &mut Enable<'_, G>,
    ) -> Result<()> {
        self.stopped()?;
        enter(h, &mut self.state, State::Changing);
        let r = match rx.set(true) {
            Ok(()) => self.identity(b, h).await,
            Err(e) => Err(e),
        };
        if let Err(e) = r {
            return Err(self.fail(b, h, rx, e).await);
        }
        enter(h, &mut self.state, State::Receiving);
        Ok(())
    }
    /// Set the regulator output. `nu1669_set_vout`.
    pub async fn set_output<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        millivolts: u16,
    ) -> Result<()> {
        self.receiving()?;
        if millivolts == 0 || millivolts > self.cfg.limits.output_mv {
            return Err(Invalid::Output(millivolts).into());
        }
        self.put(b, h, info::OUTPUT, &millivolts.to_le_bytes())
            .await
    }
    /// Read measurements without judging them.
    pub async fn sample<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Sample> {
        self.receiving()?;
        Ok(Sample::decode(self.info(b, h, info::SAMPLE).await?))
    }
    /// Transmitter protocol and capability.
    pub async fn profile<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Profile> {
        self.receiving()?;
        Ok(Profile::decode(self.info(b, h, info::PROFILE).await?))
    }
    /// Transmitter manufacturer code, after [`Events::MANUFACTURER`].
    pub async fn manufacturer<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u16> {
        self.receiving()?;
        Ok(u16::from_le_bytes(
            self.info(b, h, info::MANUFACTURER).await?,
        ))
    }
    /// Read measurements and cut power if a limit is exceeded or they
    /// cannot be read.
    pub async fn supervise<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rx: &mut Enable<'_, G>,
    ) -> Result<Sample> {
        let powered = self.state == State::Direct;
        let e = match self.sample(b, h).await {
            Ok(s) => match self.cfg.limits.check(s, powered) {
                Ok(()) => return Ok(s),
                Err(t) => Fault::Tripped(t).into(),
            },
            Err(e @ Error::Invalid(_)) => return Err(e),
            Err(e) => e,
        };
        Err(self.fail(b, h, rx, e).await)
    }
    /// Close the direct path. The measurements must be inside the limits
    /// first. `nu1669_set_direct_charge_enable`.
    pub async fn direct<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rx: &mut Enable<'_, G>,
    ) -> Result<()> {
        if self.state != State::Receiving {
            return Err(Invalid::State.into());
        }
        self.supervise(b, h, rx).await?;
        enter(h, &mut self.state, State::Changing);
        let r = match self.put(b, h, info::DIRECT, &[1]).await {
            Ok(()) => {
                delay(h, self.cfg.timeouts.direct).await;
                self.info::<1, _, _>(b, h, info::DIRECT_STATE).await
            }
            Err(e) => Err(e),
        };
        let e = match r {
            Ok([v]) if v & 1 != 0 && v != u8::MAX => {
                enter(h, &mut self.state, State::Direct);
                return Ok(());
            }
            Ok(_) => Fault::Refused.into(),
            Err(e) => e,
        };
        Err(self.fail(b, h, rx, e).await)
    }
    /// Return from the direct path to the regulator. Power is cut if the
    /// path does not open.
    pub async fn regulated<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rx: &mut Enable<'_, G>,
    ) -> Result<()> {
        if self.state != State::Direct {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Changing);
        if let Err(e) = self.open(b, h).await {
            return Err(self.fail(b, h, rx, e).await);
        }
        enter(h, &mut self.state, State::Receiving);
        Ok(())
    }
    /// Start transmitting. The caller has the boost supply on. RX enable
    /// is released first. `nu1669_set_tx_start`.
    pub async fn transmit<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rx: &mut Enable<'_, G>,
    ) -> Result<()> {
        self.stopped()?;
        enter(h, &mut self.state, State::Changing);
        let ready = match rx.set(false) {
            Ok(()) => self.ready(b, h).await,
            Err(e) => Err(e),
        };
        if let Err(e) = ready {
            let next = if e == Error::Gone {
                State::Gone
            } else {
                State::Failed
            };
            enter(h, &mut self.state, next);
            return Err(e);
        }
        // From here a failure can leave the coil driven.
        enter(h, &mut self.state, State::Transmitting);
        if let Err(e) = self.put(b, h, info::COMMAND, &[1]).await {
            return Err(self.fail(b, h, rx, e).await);
        }
        Ok(())
    }
    async fn ready<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.write(b, h, reg::SP_CTRL0, 0x80).await?;
        delay(h, self.cfg.timeouts.wake).await;
        self.identity(b, h).await?;
        match self.checksum(b, h).await? {
            v @ (0 | u8::MAX) => Err(Fault::Firmware(v).into()),
            _ => Ok(()),
        }
    }
    /// Begin looking for a receiver. `nu1669_set_tx_enable`.
    pub async fn ping<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Transmitting {
            return Err(Invalid::State.into());
        }
        self.put(b, h, info::COMMAND, &[3]).await
    }
    /// Handle the event interrupt. A protection flag or an unreadable
    /// flag word cuts power before it is acknowledged. So does a failed
    /// packet read or acknowledge, because later flags could be missed.
    pub async fn service<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rx: &mut Enable<'_, G>,
    ) -> Result<Serviced> {
        let transmitting = self.state == State::Transmitting;
        if !transmitting {
            self.receiving()?;
        }
        let events = match self.info(b, h, info::FLAGS).await {
            Ok(v) => Events(u32::from_le_bytes(v)),
            Err(e) => return Err(self.fail(b, h, rx, e).await),
        };
        if events.unreadable() {
            let e = Fault::Tripped(Trip::Reading).into();
            return Err(self.fail(b, h, rx, e).await);
        }
        let faults = events.faults(transmitting);
        if faults != 0 {
            let e = Fault::Tripped(Trip::Interrupt(faults)).into();
            let e = self.fail(b, h, rx, e).await;
            if self.state == State::Failed {
                // linux: nu1669_clear_irq() result ignored in nu1669_event_process()
                let r = self.put(b, h, info::CLEAR, &events.0.to_le_bytes()).await;
                hw::ignore(h, Wait::Buffer, r);
            }
            return Err(e);
        }
        if events.0 == 0 {
            return Ok(Serviced::default());
        }
        match self.acknowledge(b, h, events, transmitting).await {
            Ok(packet) => Ok(Serviced { events, packet }),
            Err(e) => Err(self.fail(b, h, rx, e).await),
        }
    }
    async fn acknowledge<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        events: Events,
        transmitting: bool,
    ) -> Result<Option<[u8; 6]>> {
        let packet = if !transmitting && events.has(Events::RECEIVED) {
            Some(self.info(b, h, info::RECEIVED).await?)
        } else {
            None
        };
        self.put(b, h, info::CLEAR, &events.0.to_le_bytes()).await?;
        Ok(packet)
    }
    /// Send a packet to the transmitter. [`Events::SENT`] or
    /// [`Events::SEND_TIMEOUT`] follows.
    pub async fn send<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        message: Message,
    ) -> Result<()> {
        self.receiving()?;
        let (data, len) = message.encode();
        self.put(b, h, info::SEND, &data[..len]).await
    }
    /// Stop in-band modulation. `nu1669_set_silent`.
    pub async fn silence<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.receiving()?;
        self.put(b, h, info::MODULATION, &[0x0f]).await
    }
    /// EPP reference frequency and quality factor.
    pub async fn set_reference<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        reference: [u8; 2],
    ) -> Result<()> {
        self.receiving()?;
        self.put(b, h, info::REFERENCE, &reference).await
    }
    /// Replace foreign object coefficients. The load command goes last,
    /// so a failed call leaves the old set in use. `nu1669_set_fod_parm`.
    pub async fn set_fod<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: FodMode,
        cover: bool,
        coefficients: &[u8],
    ) -> Result<()> {
        self.receiving()?;
        let n = coefficients.len();
        let Some(count) = u8::try_from(n).ok().filter(|n| (1..=40).contains(n)) else {
            return Err(Invalid::Length(n).into());
        };
        let mut all = [0; wire::MAX_FOD];
        all[..n].copy_from_slice(coefficients);
        self.put(b, h, info::COVER, &[u8::from(cover)]).await?;
        self.put(b, h, info::FOD_LENGTH, &[count]).await?;
        for (at, block) in info::FOD.iter().zip(all.as_chunks::<10>().0) {
            self.put(b, h, *at, block).await?;
        }
        self.put(b, h, info::FOD_LOAD, &[mode as u8]).await
    }
    /// The caller removed the boost supply and the RX enable signal, so no
    /// path can conduct. This leaves [`State::Unconfirmed`] and
    /// [`State::Changing`] when the chip no longer answers.
    pub fn power_removed<H: Diag + ?Sized>(&mut self, h: &H) {
        if self.state != State::Gone {
            enter(h, &mut self.state, State::Changing);
            enter(h, &mut self.state, State::Stopped);
            self.owned = false;
        }
    }
    /// Stop power in both directions. Valid in every state, and the way
    /// back from a cancelled call.
    pub async fn shutdown<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rx: &mut Enable<'_, G>,
    ) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped | State::Failed | State::Gone => {
                enter(h, &mut self.state, State::Changing);
                rx.set(false)?;
                enter(h, &mut self.state, State::Stopped);
                Ok(())
            }
            State::Receiving | State::Direct => self.cut(b, h, rx, false, State::Stopped).await,
            State::Transmitting => self.cut(b, h, rx, true, State::Stopped).await,
            // The direction is not known, so stop the transmitter first
            // and treat a missing answer as unconfirmed.
            State::Changing | State::Unconfirmed => {
                self.cut(b, h, rx, true, State::Changing).await?;
                self.cut(b, h, rx, false, State::Stopped).await
            }
        }
    }
}
