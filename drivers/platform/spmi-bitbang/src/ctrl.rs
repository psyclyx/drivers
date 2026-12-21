//! GPIO clocking, bus turnaround and adapter ownership.
//!
//! linux: spmi_bit_bang.c spmi_{enable,disable,bus_arbitrate,send_ssc,
//! send,recv,bus_park_cycle,recv_ack_nak_one_device}.
use crate::{
    Address, Error, Fault, Invalid, Result,
    error::pin,
    wire::{Command, Frame},
};
use core::time::Duration;
use gpio::{Direction, Line};
use hw::{Diag, Sleep, error::BusError, lifecycle::enter, time::us, wait};
use spmi::{Data, Peripheral, Spmi};

/// Timing for each clock phase.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Minimum high or low time.
    pub half_period: Duration,
}
impl Timeouts {
    /// Default when the host supplies no other timing.
    pub const LINUX: Self = Self {
        half_period: us(100),
    };
}
/// Line assignment and timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<P> {
    /// SCLK.
    pub clock: Line<P>,
    /// Bidirectional SDATA.
    pub data: Line<P>,
    /// Minimum phase delays.
    pub timeouts: Timeouts,
}
/// Bus ownership state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No pin operation yet.
    New,
    /// Released between transfers.
    Ready,
    /// Transfer in progress or cancelled.
    Active,
    /// Pins may still be driven.
    Failed,
    /// Released at shutdown.
    Stopped,
}
hw::staged! {
    State{New=>Attached,Ready=>Running,Active=>Running,Failed=>Failed,Stopped=>Stopped}
}
/// One software bus. Dropping it never changes pin state.
#[must_use]
pub struct Controller<P> {
    config: Config<P>,
    state: State,
}
impl<P: Copy + Eq> Controller<P> {
    /// Check that the lines can support bidirectional access.
    pub fn new(config: Config<P>) -> Result<Self> {
        if config.clock.pin == config.data.pin {
            return Err(Invalid::Wiring.into());
        }
        if config.timeouts.half_period.is_zero() {
            return Err(Invalid::Timing.into());
        }
        Ok(Self {
            config,
            state: State::New,
        })
    }
}
impl<P: Copy> Controller<P> {
    /// Controller configuration.
    pub const fn config(&self) -> &Config<P> {
        &self.config
    }
    /// Current transfer state.
    pub const fn state(&self) -> State {
        self.state
    }
    fn release<G: Direction<Pin = P, Error: BusError> + ?Sized>(&self, g: &mut G) -> Result<()> {
        let clk = self.config.clock.set_direction(g, None).map_err(pin);
        let dat = self.config.data.set_direction(g, None).map_err(pin);
        combine(clk, dat)
    }
    fn released<G: Direction<Pin = P, Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
        h: &(impl Diag + ?Sized),
        state: State,
    ) -> Result<()> {
        let result = self.release(g);
        enter(
            h,
            &mut self.state,
            if result.is_ok() { state } else { State::Failed },
        );
        result
    }
    /// Start with both lines released.
    pub fn start<G: Direction<Pin = P, Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
        h: &(impl Diag + ?Sized),
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.released(g, h, State::Ready)
    }
    /// Release both lines after interruption or GPIO recovery. Verify the
    /// target's state before retrying an interrupted write.
    pub fn recover<G: Direction<Pin = P, Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
        h: &(impl Diag + ?Sized),
    ) -> Result<()> {
        if !matches!(self.state, State::Active | State::Failed) {
            return Err(Invalid::State.into());
        }
        self.released(g, h, State::Ready)
    }
    /// Release both lines before returning the pads to the host.
    pub fn stop<G: Direction<Pin = P, Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
        h: &(impl Diag + ?Sized),
    ) -> Result<()> {
        self.released(g, h, State::Stopped)
    }
    /// Borrow the pin provider only while the SPMI client needs it.
    pub fn port<'a, G: Direction<Pin = P> + ?Sized>(&'a mut self, g: &'a mut G) -> Port<'a, G> {
        Port { c: self, g }
    }
}

fn combine(first: Result<()>, second: Result<()>) -> Result<()> {
    match (first, second) {
        (Err(Error::Gone), _) | (_, Err(Error::Gone)) => Err(Error::Gone),
        (r, Ok(())) | (_, r) => r,
    }
}

/// Temporary exclusive adapter implementing [`Spmi`].
pub struct Port<'a, G: Direction + ?Sized> {
    c: &'a mut Controller<G::Pin>,
    g: &'a mut G,
}
impl<G: Direction<Error: BusError> + ?Sized> Port<'_, G> {
    /// Run a simple, extended or extended long register command.
    /// Read data are published only after checking the full response
    /// and releasing both pins. Failed writes are never replayed here.
    pub async fn transaction<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        sid: u8,
        address: Address,
        data: Data<'_>,
    ) -> Result<()> {
        if self.c.state != State::Ready {
            return Err(Invalid::State.into());
        }
        let command = Command::new(sid, address, matches!(data, Data::Read(_)), data.len())?;
        enter(h, &mut self.c.state, State::Active);
        let mut bytes = [0; 16];
        let mut bus = Bus {
            g: self.g,
            h,
            cfg: self.c.config,
        };
        let result = bus.run(command, &data, &mut bytes).await;
        let release = self.c.release(self.g);
        let next = if release.is_ok()
            && matches!(
                result,
                Ok(()) | Err(Error::Device(Fault::Parity(_) | Fault::Nack))
            ) {
            State::Ready
        } else {
            State::Failed
        };
        enter(h, &mut self.c.state, next);
        combine(result, release)?;
        if let Data::Read(dst) = data {
            dst.copy_from_slice(&bytes[..dst.len()]);
        }
        Ok(())
    }
}
impl<G: Direction<Error: BusError> + ?Sized> Spmi for Port<'_, G> {
    type Error = Error;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        page: Peripheral,
        offset: u8,
        data: Data<'_>,
    ) -> Result<()> {
        self.transaction(h, page.sid(), Address::Long(page.address(offset)), data)
            .await
    }
}

struct Bus<'a, G: Direction + ?Sized, H: ?Sized> {
    g: &'a mut G,
    h: &'a H,
    cfg: Config<G::Pin>,
}
impl<G: Direction<Error: BusError> + ?Sized, H: Sleep + ?Sized> Bus<'_, G, H> {
    fn clock(&mut self, high: bool) -> Result<()> {
        self.cfg.clock.write(self.g, high).map_err(pin)
    }
    fn set(&mut self, high: bool) -> Result<()> {
        self.cfg.data.write(self.g, high).map_err(pin)
    }
    fn drive(&mut self, level: Option<bool>) -> Result<()> {
        self.cfg.data.set_direction(self.g, level).map_err(pin)
    }
    fn sample(&self) -> Result<bool> {
        self.cfg.data.read(self.g).map_err(pin)
    }
    async fn delay(&mut self) {
        wait::delay(self.h, self.cfg.timeouts.half_period).await;
    }
    async fn fall(&mut self) -> Result<()> {
        self.delay().await;
        self.clock(false)?;
        self.delay().await;
        Ok(())
    }
    async fn bit(&mut self, v: bool) -> Result<()> {
        self.clock(true)?;
        self.set(v)?;
        self.fall().await
    }
    async fn begin(&mut self) -> Result<()> {
        // The fixed arbitration sequence is for the sole active master.
        self.cfg
            .clock
            .set_direction(self.g, Some(false))
            .map_err(pin)?;
        self.drive(Some(false))?;
        let t = self.cfg.timeouts.half_period;
        wait::delay(self.h, t.saturating_mul(2)).await;
        self.set(true)?;
        wait::delay(self.h, t.saturating_mul(5)).await;
        self.clock(true)?;
        self.fall().await?;
        self.bit(false).await?; // park
        self.bit(true).await?; // C
        self.clock(true)?;
        self.set(false)?;
        self.drive(None)?; // A
        self.fall().await?;
        for _ in 0..4 {
            // extra clock, MPL0, MPL1 and MPL2
            self.clock(true)?;
            self.fall().await?;
        }
        self.clock(true)?;
        self.drive(Some(true))?; // MPL3
        self.fall().await?;
        self.set(false)?;
        // Sequence start condition with SCLK held low.
        self.set(true)?;
        self.delay().await;
        self.set(false)?;
        self.delay().await;
        Ok(())
    }
    async fn send(&mut self, frame: Frame) -> Result<()> {
        for i in (0..frame.width()).rev() {
            self.bit(frame.word() & (1 << i) != 0).await?;
        }
        Ok(())
    }
    async fn receive(&mut self) -> Result<Option<u8>> {
        let mut frame = 0;
        for _ in 0..9 {
            self.clock(true)?;
            frame = frame << 1 | u16::from(self.sample()?);
            self.fall().await?;
        }
        Ok(Frame::decode(frame))
    }
    async fn park(&mut self) -> Result<()> {
        self.clock(true)?;
        self.set(false)?;
        self.delay().await;
        self.drive(None)?;
        self.clock(false)?;
        self.delay().await;
        Ok(())
    }
    async fn ack(&mut self) -> Result<bool> {
        self.clock(true)?;
        self.delay().await;
        self.clock(false)?;
        let bit = self.sample()?;
        self.delay().await;
        Ok(bit)
    }
    async fn run(&mut self, command: Command, data: &Data<'_>, bytes: &mut [u8; 16]) -> Result<()> {
        self.begin().await?;
        self.send(command.frame()).await?;
        for &a in command.address() {
            self.send(Frame::data(a)).await?;
        }
        let result = match data {
            Data::Read(dst) => {
                self.park().await?;
                let mut r = Ok(());
                for (i, slot) in bytes[..dst.len()].iter_mut().enumerate() {
                    match self.receive().await? {
                        Some(byte) => *slot = byte,
                        None if r.is_ok() => r = Err(Fault::Parity(i as u8).into()),
                        None => {}
                    }
                }
                r
            }
            Data::Write(src) => {
                for &byte in *src {
                    self.send(Frame::data(byte)).await?;
                }
                self.park().await?;
                if self.ack().await? {
                    Ok(())
                } else {
                    Err(Fault::Nack.into())
                }
            }
        };
        // The target owns the final park. Keep SDATA released.
        self.clock(true)?;
        self.fall().await?;
        result
    }
}
