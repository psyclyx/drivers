//! Audio front end ports, device parameters and clock requests.
//! linux: q6afe.c __afe_port_start, afe_send_cmd_port_start,
//! afe_pseudo_port_start_nowait and afe_get_port_type.
use crate::{
    Command, Direction, Encoded, Error, Id, Layout, Reply, Result, Service, Target, wire::Writer,
};
mod pcm;
pub use pcm::Aux;
mod clock;
mod config;
mod dma;
mod dtmf;
pub use dtmf::{AFE_PORTS_CMD_DTMF_CTL, Dtmf, Pulse};
mod events;
mod extra;
pub mod offload;
pub mod spdif;
pub use events::{
    AFE_PORT_CMD_MOD_EVENT_CFG, AFE_PORT_MOD_EVENT, EventKind, ModuleEvent, Report, Subscription,
};
mod display;
pub use display::Display;
mod timing;
pub use timing::{Adjust, CLOCK_ADJUST, DEVICE_TIMING, Timing};
mod proxy;
mod side;
pub use side::{Iir, LOOPBACK_CONFIG, LOOPBACK_GAIN, SIDETONE_FILTER};
pub mod slimbus;
pub use clock::{
    AFE_CMD_REMOTE_LPASS_CORE_HW_DEVOTE_REQUEST, AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE_REQUEST,
    AFE_CMD_RSP_REMOTE_LPASS_CORE_HW_VOTE_REQUEST, AFE_MODULE_CLOCK_SET, AFE_PARAM_ID_CLOCK_SET,
    AFE_PARAM_ID_CLOCK_SET_V2, Attribute, Block, Clock, ClockSet, Divider, Hardware, Mux, Vote,
};
pub use config::{Config, Data, Interface, MODE_BYTES, Media, Pcm, Tdm, Usb, i2s_lines, i2s_mode};
pub use dma::CodecDma;
pub use extra::{
    AFE_MODULE_GROUP_DEVICE, AFE_PARAM_ID_TDM_LANE_CONFIG, Extra, Group, GroupConfig, Options,
    SlotMap,
};
pub use proxy::{
    AFE_EVENT_RT_PROXY_PORT_STATUS, AFE_PARAM_ID_RT_PROXY_CONFIG,
    AFE_PORT_DATA_CMD_RT_PROXY_PORT_READ_V2, AFE_PORT_DATA_CMD_RT_PROXY_PORT_WRITE_V2,
    AFE_SERVICE_CMD_REGISTER_RT_PORT_DRIVER, AFE_SERVICE_CMD_UNREGISTER_RT_PORT_DRIVER, Proxy,
    ProxyDai, ProxyEvent, ProxyMedia, ProxyOp, ProxyStatus,
};
/// TDM channel map parameter for either mapping version.
pub const TDM_SLOTS: Id = Id::new(0x0001_028a, 0x0001_0297);
/// Start configured physical interface.
pub const AFE_PORT_CMD_DEVICE_START: u32 = 0x0001_00e5;
/// Stop interface.
pub const AFE_PORT_CMD_DEVICE_STOP: u32 = 0x0001_00e6;
/// Start timer-backed pseudo-port.
pub const AFE_PSEUDOPORT_CMD_START: u32 = 0x0001_00cf;
/// Stop pseudo-port.
pub const AFE_PSEUDOPORT_CMD_STOP: u32 = 0x0001_00d0;
/// Port device module.
pub const AFE_MODULE_AUDIO_DEV_INTERFACE: u32 = 0x0001_020c;
/// Codec DMA port configuration.
pub const AFE_PARAM_ID_CODEC_DMA_CONFIG: u32 = 0x0001_02b8;
/// Codec DMA data alignment.
pub const AFE_PARAM_ID_CODEC_DMA_DATA_ALIGN: u32 = 0x0001_02ea;
/// USB audio port configuration.
pub const AFE_PARAM_ID_USB_AUDIO_CONFIG: u32 = 0x0001_02a4;
/// Physical audio interface family.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Multichannel I²S.
    I2s,
    /// Group of I²S ports.
    MetaI2s,
    /// Digital microphone.
    Dmic,
    /// Auxiliary PCM.
    Aux,
    /// HDMI or DisplayPort.
    Display,
    /// Real-time host proxy.
    Proxy,
    /// Internal Bluetooth or FM.
    Internal,
    /// SlimBus.
    Slimbus,
    /// S/PDIF.
    Spdif,
    /// USB audio.
    Usb,
    /// Voice or timer pseudo-port.
    Pseudo,
    /// Time-division multiplexed serial port.
    Tdm,
    /// Integrated codec DMA.
    CodecDma,
}

/// AFE endpoint. Only wire IDs are accepted. Host-side virtual IDs
/// must be resolved by the caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Port {
    id: u16,
    kind: Kind,
}
impl Port {
    /// Validate an AFE endpoint number and identify its interface.
    pub const fn new(id: u16) -> Result<Self> {
        let kind = match id {
            0x1000..=0x1007 | 0x1010 | 0x1016..=0x1019 | 0x102e..=0x103b => Kind::I2s,
            0x1009 => Kind::Dmic,
            0x100a..=0x100d | 0x1012..=0x1015 | 0x103c..=0x103f => Kind::Aux,
            0x100e | 0x6002 | 0x6020 => Kind::Display,
            0x1300 | 0x1302 => Kind::MetaI2s,
            0x2000..=0x2003 => Kind::Proxy,
            0x3000..=0x3002 | 0x3004 | 0x3005 => Kind::Internal,
            0x4000..=0x4013 => Kind::Slimbus,
            0x5000..=0x5003 => Kind::Spdif,
            0x7000 | 0x7001 => Kind::Usb,
            0x8001..=0x8005 => Kind::Pseudo,
            0x9000..=0x909f => Kind::Tdm,
            0xb000..=0xb003 | 0xb005 | 0xb021 | 0xb023 | 0xb025 | 0xb030..=0xb03c | 0xb03e => {
                Kind::CodecDma
            }
            _ => return Err(Error::Port),
        };
        Ok(Self { id, kind })
    }
    /// Numeric AFE endpoint.
    pub const fn id(self) -> u16 {
        self.id
    }
    /// AFE hardware interface.
    pub const fn kind(self) -> Kind {
        self.kind
    }
    /// RX from DSP to codec means host playback. TX from codec to
    /// DSP means host capture. Voice pseudo-ports override the low bit.
    pub const fn direction(self) -> Direction {
        match self.id {
            0x8003 | 0x8004 => Direction::Capture,
            0x8002 | 0x8005 => Direction::Playback,
            n if n & 1 != 0 => Direction::Capture,
            _ => Direction::Playback,
        }
    }
    /// Parameter bank associated with this endpoint.
    pub const fn target(self) -> Target {
        Target::Port(self.id)
    }
    fn one(
        self,
        layout: Layout,
        dst: &mut [u8],
        parameter: u32,
        write: impl FnOnce(&mut Writer<'_>) -> Result<()>,
    ) -> Result<Encoded> {
        self.target().one(
            layout,
            dst,
            Id::new(AFE_MODULE_AUDIO_DEV_INTERFACE, parameter),
            write,
        )
    }
}
/// AFE stream transition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// Start a configured endpoint.
    Start,
    /// Stop a configured endpoint.
    Stop,
    /// Start a standalone pseudo-port, optionally using a timer.
    Timer(bool),
    /// Stop a standalone pseudo-port.
    StopTimer,
}

/// Start or stop one AFE endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Control {
    /// Physical or pseudo endpoint.
    pub port: Port,
    /// Requested operation.
    pub action: Action,
}

impl Command for Control {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let (op, value) = match self.action {
            Action::Start => (AFE_PORT_CMD_DEVICE_START, 0),
            Action::Stop => (AFE_PORT_CMD_DEVICE_STOP, 0),
            Action::Timer(t) if self.port.kind == Kind::Pseudo => {
                (AFE_PSEUDOPORT_CMD_START, u16::from(t))
            }
            Action::StopTimer if self.port.kind == Kind::Pseudo => (AFE_PSEUDOPORT_CMD_STOP, 0),
            _ => return Err(Error::Port),
        };
        let mut w = Writer::new(dst);
        w.u16(self.port.id)?;
        w.u16(value)?;
        Ok(Encoded::new(Service::Afe, op, Reply::Basic, w.len()))
    }
}
