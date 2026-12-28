//! Hardware identity, shared policy and restart.
//! linux: bolero_soc_codec_probe, tx_macro_init, va_macro_init,
//! rx_macro_init and rx_macro_init_bcl_pmic_reg. Codec 2.8: the
//! lpass_cdc functions of the same names.
use crate::{
    Adaptive, Channel, Error, Fault, Invalid, Result, Unsupported, Windows, capture,
    clock::{Demand, vote},
    error::{BUSY, RATE, STATE},
    filter, playback,
    regs::{
        PATH, RX_BCL_VBAT_DECODE_CFG1, RX_BCL_VBAT_DECODE_CTL1, TX0_TX_PATH_SEC7,
        VA_TOP_CSR_CORE_ID_0, VA_TOP_CSR_SWR_MIC_CTL0,
    },
};
use core::time::Duration;
use hw::{Diag, Mmio, Sleep, lifecycle::enter, time::ms};
use lpass_clock::{Clocks, Mask};
const TX_MASK: u8 = 0x3f;
const TX_SETUP: u8 = 0x0a;
/// Digital codec generation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Version {
    /// 2.0.
    V2p0,
    /// 2.1.
    V2p1,
    /// 2.8, the LPASS codec of SM8850.
    V2p8,
}
impl Version {
    /// Distance between two interpolators.
    pub const fn interpolator(self) -> usize {
        match self {
            Self::V2p0 | Self::V2p1 => PATH,
            Self::V2p8 => 0xc0,
        }
    }
    /// Distance between two companders.
    pub const fn compander(self) -> usize {
        match self {
            Self::V2p0 | Self::V2p1 => 0x40,
            Self::V2p8 => 0x60,
        }
    }
}

/// Revision and decimator capacities.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Digital codec version.
    pub version: Version,
    /// Transmit decimators.
    pub tx: u8,
    /// Voice activation decimators.
    pub va: u8,
}

impl Detected {
    /// Decode both core ID bytes.
    pub const fn decode(id0: u8, id1: u8) -> Result<Self> {
        match (id0, id1) {
            (1, 15) => Ok(Self {
                version: Version::V2p0,
                tx: 8,
                va: 4,
            }),
            (2, 14) => Ok(Self {
                version: Version::V2p1,
                tx: 4,
                va: 2,
            }),
            _ => Err(Error::Unsupported(Unsupported::Version(
                u16::from_le_bytes([id0, id1]),
            ))),
        }
    }
    /// Decode the core ID bytes including the revision, which tells 2.8
    /// from 2.1. linux: lpass-cdc.c lpass_cdc_set_version, and
    /// lpass-va-macro.c for the macro bits of the second byte.
    pub const fn identify(ids: [u8; 3]) -> Result<Self> {
        match ids {
            [2, macros, revision] if revision >> 4 == 8 && macros & 0xe == 0xe => Ok(Self {
                version: Version::V2p8,
                tx: 8,
                va: 4,
            }),
            [id0, id1, _] => Self::decode(id0, id1),
        }
    }
    /// Available paths in a capture bank.
    pub const fn paths(self, bank: Bank) -> u8 {
        match bank {
            Bank::Tx => self.tx,
            Bank::Va => self.va,
        }
    }
}
/// Capture macro.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bank {
    /// Transmit.
    Tx,
    /// Voice activation.
    Va,
}

/// Receive master clock selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Family {
    /// Integer sample rates.
    Integer,
    /// Rates derived from 44.1 kHz.
    Native,
}

/// Sample rate code and required receive clock family.
/// linux: rx-macro.c sr_val_tbl, tx_macro_hw_params.
pub const fn rate_code(hz: u32) -> Result<(u8, Family)> {
    let code = match hz {
        8000 => 0,
        16_000 => 1,
        32_000 => 3,
        48_000 => 4,
        96_000 => 5,
        192_000 => 6,
        384_000 => 7,
        44_100 => 9,
        88_200 => 10,
        176_400 => 11,
        352_800 => 12,
        _ => return Err(RATE),
    };
    Ok((
        code,
        if code >= 9 {
            Family::Native
        } else {
            Family::Integer
        },
    ))
}
pub(crate) fn gain(value: i8) -> Result<u8> {
    if (-84..=40).contains(&value) {
        Ok(value.cast_unsigned())
    } else {
        Err(Error::Invalid(Invalid::Gain))
    }
}
/// Default core clock for a macro.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Root {
    /// Shared transmit core.
    Transmit,
    /// Its own clock.
    Dedicated,
    /// A copy of the receive core at the transmit rate, on codec 2.8.
    /// Receive only.
    Paired,
}
impl Root {
    /// Clock behind the integer rates of the receive macro.
    pub(crate) const fn receive(self) -> Mask {
        match self {
            Self::Transmit => Mask::TX,
            Self::Dedicated => Mask::RX,
            Self::Paired => Mask::RX_TX,
        }
    }
}

/// Digital microphone clock divider from 9.6 MHz.
#[derive(PartialOrd, Ord, Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Divider {
    /// 4.8 MHz.
    Div2,
    /// 3.2 MHz.
    Div3,
    /// 2.4 MHz.
    Div4,
    /// 1.6 MHz.
    Div6,
    /// 1.2 MHz.
    Div8,
    /// 0.6 MHz.
    Div16,
}

impl Divider {
    /// Exact selectable local microphone frequency.
    pub const fn from_hz(hz: u32) -> Option<Self> {
        match hz {
            4_800_000 => Some(Self::Div2),
            3_200_000 => Some(Self::Div3),
            2_400_000 => Some(Self::Div4),
            1_600_000 => Some(Self::Div6),
            1_200_000 => Some(Self::Div8),
            600_000 => Some(Self::Div16),
            _ => None,
        }
    }
    /// Frequency in Hz.
    pub const fn hz(self) -> u32 {
        match self {
            Self::Div2 => 4_800_000,
            Self::Div3 => 3_200_000,
            Self::Div4 => 2_400_000,
            Self::Div6 => 1_600_000,
            Self::Div8 => 1_200_000,
            Self::Div16 => 600_000,
        }
    }
}
/// Battery current limiter interrupt decoder.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bcl {
    /// PMIC interrupt group, zero or one.
    pub group: u8,
    /// Four-bit PMIC slave ID.
    pub sid: u8,
    /// PMIC peripheral ID.
    pub ppid: u8,
}

/// Analog and digital microphone startup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Local high-pass gate settle.
    pub gate: Duration,
    /// Gain latch settle.
    pub latch: Duration,
    /// Initial digital microphone mute.
    pub dmic: Duration,
    /// Initial analog microphone mute.
    pub analog: Duration,
    /// Startup high-pass interval.
    pub corner: Duration,
}

impl Timeouts {
    /// Linux TX and VA decimator work delays.
    pub const LINUX: Self = Self {
        gate: ms(1),
        latch: ms(6),
        dmic: ms(40),
        analog: ms(100),
        corner: ms(300),
    };
}
/// Supplied LPASS integration choices.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Hardware votes during codec ownership, any subset of AUDIO and MACRO.
    pub hardware: Mask,
    /// NPL gates present in addition to the core clocks.
    pub npl: Mask,
    /// Integer receive clock source.
    pub rx_root: Root,
    /// Source for voice mode when the transmit core is idle.
    pub va_root: Root,
    /// Register window hosting the capture SoundWire controller.
    pub capture_bus: Bank,
    /// Pulse the reset of each SoundWire host when its clock first runs.
    /// Wanted once after the subsystem starts. On a host that has been used
    /// since, the pulse can leave the command FIFO counters inconsistent, so
    /// clear this if an earlier owner may have run the links. A later
    /// [`Controller::offline`] requests the pulse regardless.
    pub reset_links: bool,
    /// Own and sequence the VA frame generator.
    pub frame_sync: bool,
    /// Transmit microphone divider.
    pub tx_dmic: Divider,
    /// Voice microphone divider.
    pub va_dmic: Divider,
    /// Optional battery current limiter decoder.
    pub bcl: Option<Bcl>,
    /// Capture timing.
    pub timeouts: Timeouts,
}

impl Config {
    fn check(self) -> Result<()> {
        if !(Mask::MACRO | Mask::AUDIO).contains(self.hardware)
            || !(Mask::TX_NPL | Mask::RX_NPL | Mask::VA_NPL).contains(self.npl)
            || self.va_root == Root::Paired
            || self.bcl.is_some_and(|b| b.group > 1 || b.sid > 15)
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(())
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Policy checked, hardware untouched.
    Attached,
    /// Acquiring LPASS resources.
    Starting,
    /// Ready to route.
    Running,
    /// Clock or path transition in progress.
    Changing,
    /// Clocks released. The codec and its managers retain their configuration.
    Suspended,
    /// All resources released.
    Stopped,
    /// Audio service lost.
    Offline,
    /// Reset required.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Changing => Handoff,
        Suspended => Stopped,
        Stopped => Stopped,
        Offline => Stopped,
        Failed => Failed,
    }
}
/// Digital codec owner. Reuse one LPASS clock manager slot throughout.
pub struct Controller<M> {
    pub(crate) io: Windows<M>,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) chip: Option<Detected>,
    pub(crate) demand: Demand,
    pub(crate) reset: u8,
    pub(crate) haptics: Option<M>,
    pub(crate) adaptive: Option<Adaptive>,
    pub(crate) pcm: bool,
    pub(crate) capture: capture::Paths,
    pub(crate) playback: [Option<playback::Active>; 3],
    pub(crate) filters: filter::Routes,
}
impl<M: Mmio> Controller<M> {
    /// Validate platform policy without touching hardware.
    pub fn new(io: Windows<M>, cfg: Config) -> Result<Self> {
        cfg.check()?;
        Ok(Self {
            io,
            cfg,
            state: State::Attached,
            chip: None,
            demand: Demand::IDLE,
            reset: if cfg.reset_links { 7 } else { 0 },
            haptics: None,
            adaptive: None,
            pcm: false,
            capture: capture::Paths::new(),
            playback: [None; 3],
            filters: filter::Routes::new(),
        })
    }
    /// Own the clock registers of the second speaker macro too. Codec 2.8
    /// runs the SoundWire link of the haptic amplifier there.
    pub fn with_haptics(mut self, window: M) -> Self {
        self.haptics = Some(window);
        self
    }
    /// Run the TX decimators of codec 2.8 through their adaptive block.
    pub fn with_adaptive(mut self, adaptive: Adaptive) -> Result<Self> {
        adaptive.check()?;
        self.adaptive = Some(adaptive);
        Ok(self)
    }
    /// Caller policy.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Last successfully identified chip.
    pub const fn detected(&self) -> Option<Detected> {
        self.chip
    }
    /// Controller lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    pub(crate) fn running(&self) -> Result<Detected> {
        if self.state != State::Running {
            return Err(STATE);
        }
        self.chip.ok_or(STATE)
    }
    pub(crate) fn begin<H: Diag + ?Sized>(&mut self, h: &H) {
        enter(h, &mut self.state, State::Changing);
    }
    pub(crate) fn finish<H: Diag + ?Sized, T>(&mut self, h: &H, res: Result<T>) -> Result<T> {
        enter(
            h,
            &mut self.state,
            if res.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        res
    }
    fn identify(&self) -> Result<Detected> {
        let low = self.io.read(VA_TOP_CSR_CORE_ID_0)?;
        let high = self.io.read(VA_TOP_CSR_CORE_ID_0.at(1, 4))?;
        let revision = if low == 2 {
            self.io.read(VA_TOP_CSR_CORE_ID_0.at(2, 4))?
        } else {
            0
        };
        let id = Detected::identify([low, high, revision])?;
        // The other revisions lack the clocks and the block.
        if id.version != Version::V2p8
            && (self.cfg.rx_root == Root::Paired
                || self.haptics.is_some()
                || self.adaptive.is_some()
                || self.pcm)
        {
            return Err(Error::Unsupported(Unsupported::Extension));
        }
        // The second input of its receive mux is the paired clock.
        if id.version == Version::V2p8 && self.cfg.rx_root == Root::Transmit {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(id)
    }
    pub(crate) fn check_decoder(&self) -> Result<()> {
        let Some(b) = self.cfg.bcl else {
            return Err(Error::Invalid(Invalid::Config));
        };
        let group = usize::from(b.group);
        let bit = 2 >> group;
        self.io.expect(RX_BCL_VBAT_DECODE_CTL1, bit, bit)?;
        self.io
            .expect(RX_BCL_VBAT_DECODE_CFG1.at(group, 8), 0xf, b.sid)?;
        self.io
            .expect(RX_BCL_VBAT_DECODE_CFG1.at(1 - group, 4), 0xff, b.ppid)
    }
    fn setup(&self, id: Detected) -> Result<()> {
        self.io.latch(TX0_TX_PATH_SEC7, TX_MASK, TX_SETUP)?;
        let paths = Channel::ALL.map(|c| playback::Regs::new(c, id.version));
        for r in &paths {
            self.io.set(r.sec7, 7, 2)?;
        }
        for (i, r) in paths.iter().enumerate() {
            self.io.set(r.cfg3, 3, 2)?;
            if id.version != Version::V2p0 {
                self.io.set(VA_TOP_CSR_SWR_MIC_CTL0.at(i, 4), 0xee, 0xcc)?;
            }
        }
        if let Some(b) = self.cfg.bcl {
            let group = usize::from(b.group);
            self.io.bits(RX_BCL_VBAT_DECODE_CTL1, 2 >> group, true)?;
            self.io
                .set(RX_BCL_VBAT_DECODE_CFG1.at(group, 8), 0xf, b.sid)?;
            // linux: rx_macro_init_bcl_pmic_reg uses CFG1 for MC_PPID1.
            self.io
                .write(RX_BCL_VBAT_DECODE_CFG1.at(1 - group, 4), b.ppid);
            self.check_decoder()?;
        }
        Ok(())
    }
    async fn boot<C: Clocks + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
        restart: bool,
    ) -> Result<Detected> {
        vote(c, h, self.cfg.hardware).await?;
        let id = match self.identify() {
            Ok(id) => id,
            Err(e @ (Error::Unsupported(_) | Error::Invalid(_))) => {
                vote(c, h, Mask::NONE).await?;
                return Err(e);
            }
            Err(e) => return Err(e),
        };
        if restart && self.cfg.rx_root != Root::Dedicated && self.io.rx_mux.is_some() {
            self.reset_mux(c, h).await?;
        }
        self.setup(id)?;
        self.chip = Some(id);
        Ok(id)
    }
    /// Acquire hardware votes, check the codec ID and initialize defaults.
    /// Following subsystem loss the provider must already be reset.
    pub async fn start<C: Clocks + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
    ) -> Result<Detected> {
        if !matches!(
            self.state,
            State::Attached | State::Stopped | State::Offline
        ) {
            return Err(STATE);
        }
        if !c.requested().is_empty() {
            return Err(Error::Invalid(Invalid::Slot));
        }
        let restart = self.state == State::Offline;
        enter(h, &mut self.state, State::Starting);
        let res = self.boot(c, h, restart).await;
        self.finish(h, res)
    }
    /// Invalidate all audio state without accessing the failed service.
    pub fn offline<H: Diag + ?Sized>(&mut self, h: &H) {
        self.demand = Demand::IDLE;
        self.capture = capture::Paths::new();
        self.playback = [None; 3];
        self.filters = filter::Routes::new();
        self.chip = None;
        self.reset = 7;
        enter(h, &mut self.state, State::Offline);
    }
    fn idle<C: Clocks + ?Sized>(&self, c: &C) -> Result<()> {
        self.running()?;
        if self.demand != Demand::IDLE {
            return Err(BUSY);
        }
        self.check_slot(c)
    }
    fn release<H: Diag + ?Sized>(&mut self, h: &H, result: Result<()>, next: State) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if result.is_ok() { next } else { State::Failed },
        );
        result
    }

    /// Release LPASS hardware votes while the idle codec retains its setup.
    /// Stop every SoundWire clock first, then release both links. The analog
    /// codec may still use its own supply for accessory detection. Do not
    /// access the register windows again until [`Self::resume`] succeeds.
    ///
    /// linux: bolero_runtime_suspend
    pub async fn suspend<C: Clocks + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
    ) -> Result<()> {
        self.idle(c)?;
        self.begin(h);
        let result = vote(c, h, Mask::NONE).await;
        self.release(h, result, State::Suspended)
    }

    fn retained(&self) -> Result<()> {
        // TX0 SEC7 bits 5:0 read 0x25 after reset. The initial 0x0a
        // programming survives all stream and battery-monitor changes.
        // linux: tx_macro_init and bolero-cdc-regmap.c
        let id = self.identify()?;
        if self.chip != Some(id) || self.io.read(TX0_TX_PATH_SEC7)? & TX_MASK != TX_SETUP {
            return Err(Error::Device(Fault::Retention));
        }
        if self.cfg.bcl.is_some() {
            self.check_decoder()?;
        }
        Ok(())
    }

    /// Reacquire the LPASS votes and verify the revision, TX setup and
    /// optional PMIC decoder.
    /// Restore links before processing wake snapshots and restarting the
    /// managers. If state was lost, invoke [`Self::offline`] and reset the
    /// service and its manager before [`Self::start`] and re-enumeration.
    ///
    /// linux: bolero_runtime_resume
    pub async fn resume<C: Clocks + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Suspended {
            return Err(STATE);
        }
        if !c.requested().is_empty() {
            return Err(Error::Invalid(Invalid::Slot));
        }
        self.begin(h);
        let result = vote(c, h, self.cfg.hardware)
            .await
            .and_then(|()| self.retained());
        self.finish(h, result)
    }
    /// Release LPASS ownership once all paths and links have stopped.
    pub async fn stop<C: Clocks + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        h: &H,
    ) -> Result<()> {
        self.idle(c)?;
        self.begin(h);
        if let Some(b) = self.cfg.bcl
            && let Err(e) = self.io.latch(RX_BCL_VBAT_DECODE_CTL1, 2 >> b.group, 0)
        {
            return self.finish(h, Err(e));
        }
        let result = vote(c, h, Mask::NONE).await;
        self.release(h, result, State::Stopped)
    }
}
