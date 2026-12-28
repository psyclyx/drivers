//! Proxy resource manager: LPASS clocks, hardware votes and sleep votes.
//! linux: audio_prm.c, audio_prm.h and mainline q6prm.c.
use crate::module;
use crate::{Command, Encoded, Error, Reply, Result, wire::Writer, wire::word};
/// Take a resource.
pub const PRM_CMD_REQUEST_HW_RSC: u32 = 0x0100_100f;
/// Give a resource back.
pub const PRM_CMD_RELEASE_HW_RSC: u32 = 0x0100_1010;
/// Answer to a request.
pub const PRM_CMD_RSP_REQUEST_HW_RSC: u32 = 0x0200_1002;
/// Answer to a release.
pub const PRM_CMD_RSP_RELEASE_HW_RSC: u32 = 0x0200_1003;
/// LPASS clock.
pub const PARAM_ID_RSC_AUDIO_HW_CLK: u32 = 0x0800_102c;
/// Hardware core vote.
pub const PARAM_ID_RSC_HW_CORE: u32 = 0x0800_1032;
/// Register writes the DSP does on its own for ear PA duty cycling.
pub const PARAM_ID_RSC_HW_CODEC_REG_INFO: u32 = 0x0800_131b;
/// Low power states of the DSP.
pub const PARAM_ID_RSC_CPU_LPR: u32 = 0x0800_1a6e;
/// Clock identifiers of this phone, from audio_prm.h and the
/// `qcom,codec-lpass-clk-id` properties of its device tree. Mainline
/// numbers the quinary and later I2S clocks differently.
pub mod clock {
    /// Primary I2S bit clock, driven by the DSP.
    pub const PRI_MI2S_IBIT: u32 = 0x100;
    /// Primary I2S bit clock, driven by the codec.
    pub const PRI_MI2S_EBIT: u32 = 0x101;
    /// Secondary I2S, driven by the DSP.
    pub const SEC_MI2S_IBIT: u32 = 0x102;
    /// Tertiary I2S, driven by the DSP.
    pub const TER_MI2S_IBIT: u32 = 0x104;
    /// Quaternary I2S, driven by the DSP.
    pub const QUAD_MI2S_IBIT: u32 = 0x106;
    /// Quinary I2S, driven by the DSP.
    pub const QUI_MI2S_IBIT: u32 = 0x108;
    /// Senary I2S, driven by the DSP.
    pub const SEN_MI2S_IBIT: u32 = 0x10b;
    /// Septenary I2S, driven by the DSP.
    pub const SEP_MI2S_IBIT: u32 = 0x10d;
    /// Primary TDM and PCM, driven by the DSP.
    pub const PRI_TDM_IBIT: u32 = 0x200;
    /// Second codec master clock.
    pub const MCLK_2: u32 = 0x301;
    /// WSA macro.
    pub const WSA_CORE_MCLK: u32 = 0x305;
    /// VA macro.
    pub const VA_CORE_MCLK: u32 = 0x307;
    /// TX macro.
    pub const TX_CORE_MCLK: u32 = 0x30c;
    /// RX macro.
    pub const RX_CORE_MCLK: u32 = 0x30e;
    /// Second WSA macro.
    pub const WSA2_CORE_MCLK: u32 = 0x310;
    /// TX clock of the RX macro.
    pub const RX_CORE_TX_MCLK: u32 = 0x312;
    /// TX clock of the WSA macro.
    pub const WSA_CORE_TX_MCLK: u32 = 0x314;
    /// TX clock of the second WSA macro.
    pub const WSA2_CORE_TX_MCLK: u32 = 0x316;
    /// Double-rate second clock of the RX macro.
    pub const RX_CORE_MCLK2_2X: u32 = 0x318;
    /// Bluetooth SoundWire. From `bt_swr_mclk_clk` in the device tree.
    pub const BT_SWR_MCLK: u32 = 0x31a;
    /// Bluetooth SoundWire, double rate. From `bt_swr_mclk_clk_2x`.
    pub const BT_SWR_MCLK_2X: u32 = 0x31b;
}
/// Relation to a coupled clock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Coupling {
    /// None.
    None = 1,
    /// Dividend of a divided pair.
    Dividend = 2,
    /// Divisor of a divided pair.
    Divisor = 3,
    /// None, with the output inverted.
    Inverted = 4,
}
/// Root source.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Root {
    /// Chosen by the DSP.
    Default = 0,
    /// Crystal.
    Xo = 1,
    /// Ring oscillator, for logging in the low power island.
    Rco = 2,
}
/// Requested clock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Clock {
    /// Identifier from [`clock`].
    pub id: u32,
    /// Rate in Hz.
    pub rate: u32,
    /// Coupling.
    pub coupling: Coupling,
    /// Root source.
    pub root: Root,
}
impl Clock {
    /// Uncoupled clock from the default root.
    pub const fn new(id: u32, rate: u32) -> Self {
        Self {
            id,
            rate,
            coupling: Coupling::None,
            root: Root::Default,
        }
    }
    /// Bit clock of a two-channel I2S link. A sample wider than 16 bits
    /// takes a 32-bit slot. linux: msm_common_snd_hw_params.
    pub const fn i2s(id: u32, rate: u32, bits: u16) -> Result<Self> {
        let slot = if bits == 16 { 32 } else { 64 };
        match rate.checked_mul(slot) {
            Some(hz) if rate != 0 => Ok(Self::new(id, hz)),
            _ => Err(Error::Range),
        }
    }
}
/// Hardware core that needs a vote.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Core {
    /// LPASS core.
    Lpass = 1,
    /// Digital codec.
    Codec = 2,
}
/// Register writes for ear PA duty cycling.
/// linux: audio_prm_set_cdc_earpa_duty_cycling_req.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EarPa {
    /// Physical address of the RX path control register.
    pub mute: u32,
    /// Physical address of the SoundWire command FIFO.
    pub fifo: u32,
    /// FIFO words that enable and disable the PA.
    pub commands: (u32, u32),
}
/// Something the resource manager grants.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resource {
    /// LPASS clock.
    Clock(Clock),
    /// Hardware core.
    Core(Core),
    /// Keep the DSP out of its low power states.
    Awake,
    /// Ear PA duty cycling.
    EarPa(EarPa),
}
impl Resource {
    /// Parameter GUID, echoed in the response.
    pub const fn key(&self) -> u32 {
        match self {
            Self::Clock(_) => PARAM_ID_RSC_AUDIO_HW_CLK,
            Self::Core(_) => PARAM_ID_RSC_HW_CORE,
            Self::Awake => PARAM_ID_RSC_CPU_LPR,
            Self::EarPa(_) => PARAM_ID_RSC_HW_CODEC_REG_INFO,
        }
    }
}
/// Request or release one resource.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vote {
    /// Resource.
    pub resource: Resource,
    /// Take it or give it back.
    pub enable: bool,
}
impl Command for Vote {
    fn encode(&self, out: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(out);
        let cmd = w.command()?;
        let p = w.begin(module::PRM, self.resource.key())?;
        match self.resource {
            Resource::Clock(c) => {
                if c.id == 0 || (self.enable && c.rate == 0) {
                    return Err(Error::Range);
                }
                w.words(&[1, c.id])?;
                if self.enable {
                    w.words(&[c.rate, c.coupling as u32, c.root as u32])?;
                }
            }
            Resource::Core(c) => w.word(c as u32)?,
            Resource::Awake => w.word(1)?,
            Resource::EarPa(e) => {
                w.word(2)?;
                w.words(&[1, 0, e.mute, 2, 1, 0x34, 2, 0x24])?;
                w.words(&[2, 0, e.fifo, 2, 3, e.commands.0, 4, e.commands.1])?;
            }
        }
        w.end(p, 4)?;
        w.finish(cmd)?;
        let (opcode, reply) = if self.enable {
            (PRM_CMD_REQUEST_HW_RSC, PRM_CMD_RSP_REQUEST_HW_RSC)
        } else {
            (PRM_CMD_RELEASE_HW_RSC, PRM_CMD_RSP_RELEASE_HW_RSC)
        };
        Ok(Encoded {
            destination: module::PRM,
            opcode,
            len: w.len(),
            reply: Reply::Specific(reply),
        })
    }
}
/// Response to a vote.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Outcome {
    /// Parameter GUID of the resource.
    pub key: u32,
    /// Zero on success.
    pub status: u32,
}
impl Outcome {
    /// Decode the first two words of a response.
    pub fn parse(b: &[u8]) -> Result<Self> {
        Ok(Self {
            key: word(b, 0)?,
            status: word(b, 4)?,
        })
    }
}
