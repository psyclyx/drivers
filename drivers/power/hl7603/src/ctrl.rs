//! Start-up, setpoints and status. `hl7603_hardware_init`.
use crate::{
    CurrentLimit, Error, Fault, Invalid, Output, Path, Result, Switching, Unsupported, Variant,
    error::bus, wire,
};
use hw::{Diag, Sleep, lifecycle::enter};
use i2c::{Addr, Client, I2c};

/// Board settings.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Seven-bit target address.
    pub address: Addr,
    /// Output at start.
    pub output: Output,
    /// Highest output the load accepts.
    pub ceiling: Output,
    /// Current limit.
    pub current: CurrentLimit,
    /// Switching mode.
    pub switching: Switching,
}
/// Driver state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Not touched.
    Attached,
    /// Registers may be partly written.
    Configuring,
    /// Settings are in the chip.
    Running,
    /// The caller stopped using the chip. Its output is unchanged.
    Stopped,
    /// A write failed.
    Failed,
    /// The I²C adapter was removed.
    Gone,
}
hw::staged! {
    State{
        Attached=>Attached,Configuring=>Handoff,Running=>Running,Stopped=>Stopped,
        Failed=>Failed,Gone=>Failed,
    }
}
/// One converter.
pub struct Controller {
    cfg: Config,
    client: Client,
    state: State,
}
impl Controller {
    /// Check settings without accessing the device.
    pub fn new(cfg: Config) -> Result<Self> {
        if cfg.address.is_ten_bit() || !cfg.address.is_valid_strict() {
            return Err(Invalid::Address(cfg.address.raw()).into());
        }
        if cfg.output > cfg.ceiling {
            return Err(Invalid::Output(cfg.output.millivolts()).into());
        }
        Ok(Self {
            cfg,
            client: Client::new(cfg.address),
            state: State::Attached,
        })
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    async fn read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        at: u8,
    ) -> Result<u8> {
        self.client.read_reg8(b, h, at).await.map_err(bus)
    }
    async fn write<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        at: u8,
        v: u8,
    ) -> Result<()> {
        self.client.write_reg8(b, h, at, v).await.map_err(bus)
    }
    async fn verified<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        at: u8,
        v: u8,
    ) -> Result<()> {
        self.write(b, h, at, v).await?;
        if self.read(b, h, at).await? != v {
            return Err(Fault::Verify(at).into());
        }
        Ok(())
    }
    fn settle<H: Diag + ?Sized>(&mut self, h: &H, r: Result<()>) -> Result<()> {
        let next = match r {
            Ok(()) => State::Running,
            Err(Error::Gone) => State::Gone,
            Err(_) => State::Failed,
        };
        enter(h, &mut self.state, next);
        r
    }
    /// Identify the chip and install the settings. The vendor driver goes
    /// on after a failed correction or a wrong readback. This one fails.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Variant> {
        if matches!(self.state, State::Running | State::Gone) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        let r = self.configure(b, h).await;
        self.settle(h, r.map(|_| ()))?;
        r
    }
    async fn configure<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Variant> {
        let id = self.read(b, h, wire::ID).await?;
        let variant = Variant::decode(id).ok_or(Unsupported::Identity(id))?;
        self.correct(b, h).await?;
        self.verified(b, h, wire::VOUT, self.cfg.output.code())
            .await?;
        self.verified(b, h, wire::ILIM, self.cfg.current.code())
            .await?;
        let old = self.read(b, h, wire::CONFIG_1).await?;
        self.verified(b, h, wire::CONFIG_1, self.cfg.switching.encode(old))
            .await?;
        Ok(variant)
    }
    /// Clear the backflow bit, in at most two attempts, and leave test
    /// mode closed. `check_boost_control_twice`.
    async fn correct<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let mut v = self.read(b, h, wire::BOOST_CONTROL).await?;
        for _ in 0..2 {
            if v & wire::BACKFLOW == 0 {
                break;
            }
            self.write(b, h, wire::TEST_MODE, wire::OPEN).await?;
            let written = self
                .write(b, h, wire::BOOST_CONTROL, v & !wire::BACKFLOW)
                .await;
            // Close test mode before looking at the result.
            self.write(b, h, wire::TEST_MODE, wire::CLOSE).await?;
            written?;
            v = self.read(b, h, wire::BOOST_CONTROL).await?;
        }
        if self.read(b, h, wire::TEST_MODE).await? != 0 {
            self.write(b, h, wire::TEST_MODE, wire::CLOSE).await?;
            if self.read(b, h, wire::TEST_MODE).await? != 0 {
                return Err(Fault::TestMode.into());
            }
        }
        if v & wire::BACKFLOW != 0 {
            return Err(Fault::Verify(wire::BOOST_CONTROL).into());
        }
        Ok(())
    }
    /// Change the output. It takes effect at once and a restart uses it.
    pub async fn set_output<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        output: Output,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if output > self.cfg.ceiling {
            return Err(Invalid::Output(output.millivolts()).into());
        }
        enter(h, &mut self.state, State::Configuring);
        let r = self.verified(b, h, wire::VOUT, output.code()).await;
        self.settle(h, r)?;
        self.cfg.output = output;
        Ok(())
    }
    /// Active power path.
    pub async fn status<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Path> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        Ok(Path::decode(self.read(b, h, wire::STATUS).await?))
    }
    /// Stop using the chip. The load may depend on the output, so it
    /// stays on, as in the vendor driver.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) {
        if self.state != State::Gone {
            enter(h, &mut self.state, State::Stopped);
        }
    }
}
