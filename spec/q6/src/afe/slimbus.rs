//! SlimBus shared channels, hardware activity detection and codec setup.
//!
//! linux: apr_audio-v2.h, msm-dai-q6-v2.c and q6afe.c,
//! afe_send_codec_reg_config, afe_send_slimbus_slave_cfg,
//! afe_send_slimbus_slave_port_cfg, afe_turn_onoff_hw_mad.
use super::{Data, Port, config::words};
use crate::{
    Command, Direction, Encoded, Error, Id, Layout, Result, Target,
    wire::{Writer, length16},
};
/// Multichannel shared-channel parameter.
pub const AFE_PARAM_ID_SLIMBUS_CONFIG: u32 = 0x0001_0212;
/// Hardware microphone activity detection module.
pub const AFE_MODULE_HW_MAD: u32 = 0x0001_0230;
/// Hardware detection control parameter.
pub const MAD_CTRL: Id = Id::new(AFE_MODULE_HW_MAD, 0x0001_0232);
/// Slave PGD port mapping for hardware detection.
pub const SLAVE_PORT: Id = Id::new(AFE_MODULE_HW_MAD, 0x0001_0233);
/// Global codec device configuration module.
pub const AFE_MODULE_CDC_DEV_CFG: u32 = 0x0001_0234;
/// Global codec enumeration address.
pub const SLAVE: Id = Id::new(AFE_MODULE_CDC_DEV_CFG, 0x0001_0235);
/// One global codec register field.
pub const REGISTER: Id = Id::new(AFE_MODULE_CDC_DEV_CFG, 0x0001_0236);
/// Initialize the configured codec fields.
pub const INITIALIZE: Id = Id::new(AFE_MODULE_CDC_DEV_CFG, 0x0001_0237);
/// Page assignment control.
pub const PAGE: Id = Id::new(AFE_MODULE_CDC_DEV_CFG, 0x0001_0296);
/// AFE multi-channel port number, indexed 0 through 9 in each direction.
pub const fn port(index: u8, direction: Direction) -> Result<Port> {
    if index > 9 {
        return Err(Error::Port);
    }
    let tx = match direction {
        Direction::Playback => 0,
        Direction::Capture => 1,
    };
    Port::new(0x4000 + index as u16 * 2 + tx)
}
pub(super) fn channels(device: u16, count: u16, map: &[u8]) -> Result<()> {
    if device > 1 {
        return Err(Error::Field);
    }
    if map.is_empty() || map.len() > 8 || map.len() != usize::from(count) {
        return Err(Error::Channel);
    }
    for (i, &channel) in map.iter().enumerate() {
        if channel < 128 || map[..i].contains(&channel) {
            return Err(Error::Channel);
        }
    }
    Ok(())
}
/// Hardware microphone activity source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Detection {
    /// Audio.
    Audio = 1,
    /// Beacon.
    Beacon = 2,
    /// Ultrasound.
    Ultrasound = 4,
}

/// Logical addresses and ordered device port numbers for hardware detection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlavePort<'a> {
    /// SlimBus hardware block, zero or one.
    pub device: u16,
    /// Logical address assigned to the ported generic device.
    pub pgd: u8,
    /// Logical address assigned to the interface device.
    pub interface: u8,
    /// Sample bits.
    pub bits: u16,
    /// Audio framing.
    pub data: Data,
    /// One to eight distinct port numbers in channel order.
    pub ports: &'a [u16],
}
impl SlavePort<'_> {
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        if self.device > 1 || !matches!(self.bits, 16 | 24 | 32) {
            return Err(Error::Field);
        }
        if self.ports.is_empty() || self.ports.len() > 8 {
            return Err(Error::Channel);
        }
        for (i, &num) in self.ports.iter().enumerate() {
            if num > 31 || self.ports[..i].contains(&num) {
                return Err(Error::Channel);
            }
        }
        w.u32(1)?;
        words(
            w,
            &[
                self.device,
                u16::from(self.pgd),
                u16::from(self.interface),
                self.bits,
                self.data as u16,
                length16(self.ports.len())?,
            ],
        )?;
        words(w, self.ports)?;
        w.zero((8 - self.ports.len()) * 2)
    }
}
/// Codec register page ownership.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Page {
    /// Enable page assignment.
    pub enable: bool,
    /// Assignment processor identifier, zero through three.
    pub processor: u8,
}

/// Codec device identification and port offsets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Slave {
    /// Six SlimBus enumeration bytes in original wire order.
    pub enumeration: [u8; 6],
    /// Transmit port offset.
    pub tx: u16,
    /// Receive port offset.
    pub rx: u16,
}
/// One field in the codec register map.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Field {
    /// Logical codec register address.
    pub address: u32,
    /// Function identifier from the codec interface.
    pub kind: u32,
    /// Nonzero mask within the register.
    pub mask: u32,
    /// Register width in bits.
    pub bits: u16,
    /// Offset scale used for indexed registers.
    pub scale: u16,
}

impl Field {
    fn write(&self, w: &mut Writer<'_>) -> Result<()> {
        if !matches!(self.bits, 8 | 16 | 24 | 32)
            || self.mask == 0
            || self.mask.checked_shr(u32::from(self.bits)).unwrap_or(0) != 0
        {
            return Err(Error::Field);
        }
        w.u32(1)?;
        w.u32(self.address)?;
        w.u32(self.kind)?;
        w.u32(self.mask)?;
        words(w, &[self.bits, self.scale])
    }
}
/// A single AFE service command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Setup<'a> {
    /// Select codec page ownership.
    Page(Page),
    /// Append a batch of register descriptions.
    Registers(&'a [Field]),
    /// Identify the codec.
    Slave(Slave),
    /// Commit the register configuration.
    Initialize,
}

/// Global AFE codec configuration command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Codec<'a> {
    /// Negotiated parameter version.
    pub layout: Layout,
    /// Configuration step.
    pub setup: Setup<'a>,
}
impl Command for Codec<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        match self.setup {
            Setup::Page(page) => Target::Afe.one(self.layout, dst, PAGE, |w| {
                if page.processor > 3 {
                    return Err(Error::Field);
                }
                w.u32(1)?;
                w.u32(u32::from(page.enable))?;
                w.u32(u32::from(page.processor))
            }),
            Setup::Registers(values) => {
                Target::Afe.many(self.layout, dst, REGISTER, values, Field::write)
            }
            Setup::Slave(slave) => Target::Afe.one(self.layout, dst, SLAVE, |w| {
                if slave.tx > 31 || slave.rx > 31 {
                    return Err(Error::Field);
                }
                w.u32(1)?;
                w.bytes(&slave.enumeration)?;
                words(w, &[0, slave.tx, slave.rx])
            }),
            Setup::Initialize => Target::Afe.one(self.layout, dst, INITIALIZE, |_| Ok(())),
        }
    }
}
/// Global codec configuration before using hardware detection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile<'a> {
    /// Optional page assignment.
    pub page: Option<Page>,
    /// Fields in firmware configuration order.
    pub fields: &'a [Field],
    /// Codec enumeration and offsets.
    pub slave: Slave,
}
impl<'a> Profile<'a> {
    /// Sequence page, register batches, enumeration and initialization.
    /// `capacity` excludes the APR header. Each batch reserves room for
    /// the largest parameter header as in afe_send_codec_reg_config.
    pub fn commands(
        self,
        layout: Layout,
        capacity: usize,
    ) -> Result<impl Iterator<Item = Codec<'a>> + Clone> {
        let available = capacity.checked_sub(16).ok_or(Error::Short)?;
        let record = 20 + layout.bytes();
        if available < layout.bytes() + 16 || !self.fields.is_empty() && available <= 36 {
            return Err(Error::Short);
        }
        let count = 1 + available.saturating_sub(37) / record;
        Ok(self
            .page
            .into_iter()
            .map(Setup::Page)
            .chain(self.fields.chunks(count).map(Setup::Registers))
            .chain([Setup::Slave(self.slave), Setup::Initialize])
            .map(move |setup| Codec { layout, setup }))
    }
}
