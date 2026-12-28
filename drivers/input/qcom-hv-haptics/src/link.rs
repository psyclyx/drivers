//! Playback of an audio stream over SoundWire.
//! linux: asoc/codecs/swr-haptics.c, hap_enable_swr_dac_port.
use crate::{Invalid, Result, error::bus};
use hw::{Diag, Sleep, lifecycle::enter};
use soundwire::{Bus, Client, Id};

const READ_DATA: u16 = 0x3080;
const PLAY: u16 = 0x3081;
const VMAX: u16 = 0x3082;
const SENSE_GAIN: u16 = 0x3083;
const ON: u8 = 0x80;
const SOURCE: u8 = 4;
/// Highest voltage, also the limit of the Oplus mixer control.
pub const MAX_MV: u16 = 10_000;
/// Voltage while the V/I sense stream is on.
pub const SENSE_MV: u16 = 8700;
/// Identity of PMIH010x: Qualcomm part 0xf003, instance 0. It is `reg` of
/// `swr_haptics@f0170220` in MIPI byte order, the reverse of the order in
/// which the vendor driver joins the enumerator registers.
/// linux: swrm_get_logical_dev_num.
#[must_use]
pub const fn identity() -> Option<Id> {
    Id::from_raw(ID)
}
const ID: u64 = 0x2002_17f0_0300;

/// Lifecycle of the stream.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum LinkState {
    /// Not playing.
    Idle,
    /// Partial update. Only `stop` is accepted.
    Changing,
    /// Voltage set, waiting for the data port.
    Prepared,
    /// Playing the stream.
    Playing,
}
hw::staged! {
    LinkState {
        Idle => Attached,
        Changing => Configured,
        Prepared => Configured,
        Playing => Running,
    }
}
/// The SoundWire side of the block. Create it again after the device got a
/// new number.
pub struct Link {
    device: Client,
    state: LinkState,
    sense: bool,
}
impl Link {
    /// Use an enumerated device. No transfer.
    #[must_use]
    pub const fn new(device: Client) -> Self {
        Self {
            device,
            state: LinkState::Idle,
            sense: false,
        }
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> LinkState {
        self.state
    }
    /// Set the voltage. With `sense` the V/I stream also runs and the
    /// voltage is fixed at [`SENSE_MV`]. Enable the data port after this.
    /// Returns the code the block reports, 50 mV each, which Linux only
    /// logs.
    pub async fn prepare<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mv: u16,
        sense: bool,
    ) -> Result<u8> {
        if self.state != LinkState::Idle {
            return Err(Invalid::State.into());
        }
        if mv > MAX_MV {
            return Err(Invalid::Voltage(mv).into());
        }
        enter(h, &mut self.state, LinkState::Changing);
        let code = (if sense { SENSE_MV } else { mv } / 50) as u8;
        let device = self.device;
        device.write(b, h, VMAX, code).await.map_err(bus)?;
        // A read of a register fetches it into the data register.
        device.read(b, h, VMAX).await.map_err(bus)?;
        let got = device.read(b, h, READ_DATA).await.map_err(bus)?;
        self.sense = sense;
        enter(h, &mut self.state, LinkState::Prepared);
        Ok(got)
    }
    /// Play the stream. The data port must be enabled.
    pub async fn start<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != LinkState::Prepared {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, LinkState::Changing);
        let device = self.device;
        device.write(b, h, PLAY, ON | SOURCE).await.map_err(bus)?;
        if self.sense {
            device.write(b, h, SENSE_GAIN, 0x14).await.map_err(bus)?;
        }
        enter(h, &mut self.state, LinkState::Playing);
        Ok(())
    }
    /// End the stream, also after a failed or dropped call. Disable the
    /// data port after this.
    pub async fn stop<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != LinkState::Idle {
            enter(h, &mut self.state, LinkState::Changing);
            self.device.write(b, h, PLAY, SOURCE).await.map_err(bus)?;
            enter(h, &mut self.state, LinkState::Idle);
        }
        Ok(())
    }
}
