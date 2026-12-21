//! SPMI single-shot conversions, bounded by end-of-conversion polling.
use crate::{Channel, Error, Fault, Generation, Invalid, Result, Revision, Wait, error::bus};
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::Paced,
};
use spmi::{Peripheral, Spmi};
const STATUS1: u8 = 8;
const APP_SID: u8 = 0x40;
const DIG_PARAM: u8 = 0x42;
const CONV_REQ: u8 = 0x47;
const DATA: u8 = 0x50;
/// Conversion and TM7 handshake timings.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// ADC5 end of conversion.
    pub adc5: Bound,
    /// ADC7 end of conversion.
    pub adc7: Bound,
    /// TM7 configuration handshake.
    pub handshake: Bound,
}
impl Timeouts {
    /// linux: adc5_poll_wait_eoc, adc7_do_conversion, adc_tm7_conv_req.
    pub const LINUX: Self = Self {
        adc5: Bound::new(ms(400), ms(10)),
        adc7: Bound::new(ms(501), ms(1)),
        handshake: Bound::new(us(300), us(100)),
    };
}
/// Parameters for an ADC or TM peripheral.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// SPMI peripheral address.
    pub page: Peripheral,
    /// Register layout.
    pub generation: Generation,
    /// Operation deadlines.
    pub timeouts: Timeouts,
}
impl Config {
    // Check only stable data. Never compare a sampled status bit or replay
    // a command to verify an SPMI transfer.
    pub(crate) async fn verify<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized, const N: usize>(
        self,
        b: &mut B,
        h: &H,
        offset: u8,
        expected: &[u8; N],
        mask: [u8; N],
    ) -> Result<()> {
        let mut actual = [0; N];
        self.page
            .read(b, h, offset, &mut actual)
            .await
            .map_err(bus)?;
        for i in 0..N {
            if (actual[i] ^ expected[i]) & mask[i] != 0 {
                return Err(Fault::Settings(offset.saturating_add(i as u8)).into());
            }
        }
        Ok(())
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Unprobed.
    Attached,
    /// Revision known.
    Ready,
    /// Waiting for conversion.
    Converting,
    /// No requests accepted.
    Stopped,
    /// Reset or re-probe needed.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Ready => Configured,
        Converting => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Owner of a single conversion engine.
pub struct Controller {
    cfg: Config,
    revision: Option<Revision>,
    state: State,
}
impl Controller {
    /// Attach without a bus transfer.
    pub const fn new(cfg: Config) -> Self {
        Self {
            cfg,
            revision: None,
            state: State::Attached,
        }
    }
    /// ADC register layout and full-scale convention.
    pub const fn generation(&self) -> Generation {
        self.cfg.generation
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Discover hardware settling-time support.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Revision> {
        let mut rev = [0; 2];
        self.cfg.page.read(b, h, 0, &mut rev).await.map_err(bus)?;
        let revision = Revision {
            major: rev[1],
            minor: rev[0],
        };
        self.revision = Some(revision);
        enter(h, &mut self.state, State::Ready);
        Ok(revision)
    }
    /// Trigger a fresh conversion. After a timeout, quiesce the device
    /// and re-probe before accepting a new request.
    pub async fn read<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        channel: Channel,
    ) -> Result<u16> {
        if self.state != State::Ready {
            return Err(Error::Invalid(Invalid::State));
        }
        let revision = self.revision.ok_or(Error::Invalid(Invalid::State))?;
        let generation = self.cfg.generation;
        let fields = channel.fields(generation, revision)?;
        let page = self.cfg.page;
        enter(h, &mut self.state, State::Converting);
        let value = async {
            let mut request = [0; 6];
            let (width, bound) = match generation {
                Generation::Adc5 => (6, self.cfg.timeouts.adc5),
                Generation::Adc7 => {
                    if !page
                        .update_checked(b, h, APP_SID, 15, fields.sid)
                        .await
                        .map_err(bus)?
                    {
                        return Err(Fault::Settings(APP_SID).into());
                    }
                    (4, self.cfg.timeouts.adc7)
                }
            };
            page.read(b, h, DIG_PARAM, &mut request[..width])
                .await
                .map_err(bus)?;
            fields.apply(&mut request, generation);
            page.write(b, h, DIG_PARAM, &request[..width])
                .await
                .map_err(bus)?;
            // A stale EOC alone does not identify the converter input.
            // Check mux and acquisition fields before accepting a sample.
            let [digital, average, mux, delay, _, _] = request;
            self.cfg
                .verify(
                    b,
                    h,
                    DIG_PARAM,
                    &[digital, average, mux, delay],
                    [0x3c, 0x07, 0xff, 0x0f],
                )
                .await?;
            if generation == Generation::Adc7 {
                page.write(b, h, CONV_REQ, &[128]).await.map_err(bus)?;
            }
            let mut wait = Paced::start(h, Wait::Conversion, bound);
            loop {
                let status = page.byte(b, h, STATUS1).await.map_err(bus)?;
                if status & 0x80 != 0 {
                    return Err(Error::Device(Fault::Conversion(status)));
                }
                if status & 3 == 1 {
                    wait.ready(());
                    break;
                }
                wait.not_yet(status).await?;
            }
            let mut data = [0; 2];
            page.read(b, h, DATA, &mut data).await.map_err(bus)?;
            match u16::from_le_bytes(data) {
                0x8000 => Err(Error::Device(Fault::Data)),
                v => Ok(v),
            }
        }
        .await;
        enter(
            h,
            &mut self.state,
            if value.is_ok() {
                State::Ready
            } else {
                State::Failed
            },
        );
        value
    }
    /// Quiesce local requests. The PMIC owns converter power.
    pub fn stop(&mut self, h: &impl Diag) {
        self.revision = None;
        enter(h, &mut self.state, State::Stopped);
    }
}
