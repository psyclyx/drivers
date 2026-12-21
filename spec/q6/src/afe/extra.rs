//! Port adjuncts and grouped interfaces. linux: afe_send_slot_mapping_cfg,
//! afe_port_send_usb_dev_param, afe_loopback and afe_port_group_enable.
use super::{
    AFE_MODULE_AUDIO_DEV_INTERFACE, Kind, Media, Port, Tdm,
    config::words,
    side::{self, Iir, LOOPBACK_CONFIG, LOOPBACK_GAIN},
};
use crate::{
    Command, Direction, Encoded, Error, Id, Layout, Parameter, Result, Set, Target, Values,
    wire::{Writer, length16},
};
/// TDM active lanes. The port and group commands share the same four-byte body.
pub const AFE_PARAM_ID_TDM_LANE_CONFIG: u32 = 0x0001_02c1;
/// AFE service module for grouped interfaces.
pub const AFE_MODULE_GROUP_DEVICE: u32 = 0x0001_0254;

impl Port {
    /// Downstream TDM group ID for a regular port. All eight streams
    /// of one interface and direction share the same group, while
    /// the opposite direction has its own ID.
    ///
    /// linux: apr_audio-v2.h AFE_GROUP_DEVICE_ID_*_TDM_RX/TX.
    pub const fn tdm_group(self) -> Option<u16> {
        match self.kind() {
            Kind::Tdm => Some((self.id() & !0x0e) + 0x100),
            _ => None,
        }
    }
}
fn lanes(w: &mut Writer<'_>, id: u16, mask: u16) -> Result<()> {
    if mask == 0 {
        return Err(Error::Field);
    }
    words(w, &[id, mask])
}
/// TDM sample placement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlotMap<'a> {
    /// Select the 32-channel v2 mapping.
    pub extended: bool,
    /// Sample bits.
    pub bits: u16,
    /// Align samples to the least significant bit.
    pub lsb: bool,
    /// Byte offset of each active channel within a frame.
    pub offsets: &'a [u16],
}

impl SlotMap<'_> {
    fn write(self, w: &mut Writer<'_>) -> Result<()> {
        let max = if self.extended { 32 } else { 8 };
        if self.offsets.is_empty() || self.offsets.len() > max || !matches!(self.bits, 16 | 24 | 32)
        {
            return Err(Error::Format);
        }
        w.u32(if self.extended { 2 } else { 1 })?;
        w.u16(length16(self.offsets.len())?)?;
        w.u16(self.bits)?;
        w.u32(u32::from(self.lsb))?;
        let mut values = [u16::MAX; 32];
        for (i, &offset) in self.offsets.iter().enumerate() {
            if values.contains(&offset) {
                return Err(Error::Channel);
            }
            values[i] = offset;
        }
        words(w, &values[..max])
    }
}
/// Optional AFE port controls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Extra<'a> {
    /// USB device token.
    UsbDevice(u32),
    /// USB device byte order.
    UsbEndian(bool),
    /// USB service interval in microseconds.
    UsbInterval(u32),
    /// Codec DMA data alignment.
    Alignment(u32),
    /// Hardware path delay in microseconds.
    Delay(u32),
    /// Select a port processing topology.
    Topology(u32),
    /// Remove the active topology.
    Deregister,
    /// Use low-power island processing.
    Island(bool),
    /// Enable low-power mode.
    Power(bool),
    /// Display stream and transmitter controller indices.
    Display(u32, u32),
    /// Playback destination, routing mode (1 through 4) and enable.
    /// Mode 2 requires a capture source.
    Loopback(Port, u16, bool),
    /// Sidetone path gain in Q13 and enable, applied in a single batch.
    Sidetone(Port, u16, bool),
    /// Configure the sidetone IIR module on a capture endpoint.
    Iir(Iir<'a>),
    /// Loopback destination and gain in Q13.
    Gain(Port, u16),
    /// SlimBus slave port mapping for hardware activity detection.
    SlimSlave(super::slimbus::SlavePort<'a>),
    /// Hardware microphone activity detection.
    Detection(super::slimbus::Detection, bool),
    /// Active data lane bitmap for a regular TDM port.
    TdmLanes(u16),
    /// TDM channel positions.
    Slots(SlotMap<'a>),
    /// TDM start offset, width, type, frame repeat count and header words.
    Header(u16, u16, u16, u16, &'a [u16]),
    /// S/PDIF frequency and source.
    SpdifClock(u32, u32),
    /// S/PDIF status type, bits and mask.
    Status(u32, &'a [u8; 24], &'a [u8; 24]),
    /// LPASS shared clock.
    SharedClock(bool),
    /// Legacy digital codec frequency and root.
    DigitalClock(u32, u16),
    /// Legacy serial interface clocks, source, root and update mode.
    SerialClock(u32, u32, u16, u16, u16),
}

/// Set one AFE port control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Options<'a> {
    /// Target endpoint.
    pub port: Port,
    /// Negotiated parameter header.
    pub layout: Layout,
    /// Payload.
    pub value: Extra<'a>,
}

fn versioned(w: &mut Writer<'_>, v: u32) -> Result<()> {
    w.u32(1)?;
    w.u32(v)
}
impl Options<'_> {
    fn display(&self, dst: &mut [u8], stream: u32, ctl: u32) -> Result<Encoded> {
        if stream > 1 || ctl > 2 {
            return Err(Error::Field);
        }
        let mut a = [0; 8];
        let mut b = [0; 8];
        versioned(&mut Writer::new(&mut a), stream)?;
        versioned(&mut Writer::new(&mut b), ctl)?;
        Set {
            target: self.port.target(),
            layout: self.layout,
            values: Values::Inline(&[
                Parameter {
                    id: Id::new(AFE_MODULE_AUDIO_DEV_INTERFACE, 0x0001_02b5),
                    data: &a,
                },
                Parameter {
                    id: Id::new(AFE_MODULE_AUDIO_DEV_INTERFACE, 0x0001_02b6),
                    data: &b,
                },
            ]),
        }
        .encode(dst)
    }
}
impl Command for Options<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let device = self.port.kind();
        let id = match self.value {
            Extra::UsbDevice(_) if device == Kind::Usb => 0x0001_02a5,
            Extra::UsbEndian(_) if device == Kind::Usb => 0x0001_02aa,
            Extra::UsbInterval(_) if device == Kind::Usb => 0x0001_02b7,
            Extra::Alignment(_) if device == Kind::CodecDma => {
                super::AFE_PARAM_ID_CODEC_DMA_DATA_ALIGN
            }
            Extra::Delay(_) => 0x0001_0243,
            Extra::Topology(_) => 0x0001_025a,
            Extra::Deregister => 0x0001_02e8,
            Extra::Island(_) => 0x0001_02b4,
            Extra::Power(_) => 0x0002_002c,
            Extra::Display(stream, ctl) if device == Kind::Display => {
                return self.display(dst, stream, ctl);
            }
            Extra::Loopback(rx, mode, on)
                if self.port != rx
                    && rx.direction() == Direction::Playback
                    && (mode != 2 || self.port.direction() == Direction::Capture) =>
            {
                if !(1..=4).contains(&mode) {
                    return Err(Error::Field);
                }
                return self
                    .port
                    .target()
                    .one(self.layout, dst, LOOPBACK_CONFIG, |w| {
                        side::path(w, rx, mode, on)
                    });
            }
            Extra::Gain(rx, gain)
                if self.port.direction() == Direction::Capture
                    && rx.direction() == Direction::Playback =>
            {
                return self
                    .port
                    .target()
                    .one(self.layout, dst, LOOPBACK_GAIN, |w| {
                        words(w, &[rx.id(), gain])
                    });
            }
            Extra::Iir(filter) if self.port.direction() == Direction::Capture => {
                return filter.encode(self.port, self.layout, dst);
            }
            Extra::Sidetone(rx, gain, on)
                if self.port.direction() == Direction::Capture
                    && rx.direction() == Direction::Playback =>
            {
                return side::sidetone(self.port, self.layout, dst, rx, gain, on);
            }
            Extra::SlimSlave(map) if device == Kind::Slimbus => {
                return self
                    .port
                    .target()
                    .one(self.layout, dst, super::slimbus::SLAVE_PORT, |w| {
                        map.write(w)
                    });
            }
            Extra::Detection(kind, enable)
                if device == Kind::Slimbus && self.port.direction() == Direction::Capture =>
            {
                return self
                    .port
                    .target()
                    .one(self.layout, dst, super::slimbus::MAD_CTRL, |w| {
                        w.u32(1)?;
                        words(w, &[kind as u16, u16::from(enable)])
                    });
            }
            Extra::TdmLanes(mask) if device == Kind::Tdm => {
                return self
                    .port
                    .one(self.layout, dst, AFE_PARAM_ID_TDM_LANE_CONFIG, |w| {
                        lanes(w, self.port.id(), mask)
                    });
            }
            Extra::Slots(map) if device == Kind::Tdm => {
                return self
                    .port
                    .target()
                    .one(self.layout, dst, super::TDM_SLOTS, |w| map.write(w));
            }
            Extra::Header(start, width, kind, count, data) if device == Kind::Tdm => {
                return self.port.target().one(
                    self.layout,
                    dst,
                    Id::new(0x0001_028a, 0x0001_0298),
                    |w| {
                        if data.len() > 8 {
                            return Err(Error::Length);
                        }
                        w.u32(1)?;
                        words(w, &[start, width, kind, count])?;
                        words(w, data)?;
                        w.zero(16 - 2 * data.len())
                    },
                );
            }
            Extra::SpdifClock(hz, root) if device == Kind::Spdif => {
                if !matches!(root, 3 | 4)
                    || (hz != 0 && (!hz.is_multiple_of(128) || !super::spdif::rate(hz / 128)))
                {
                    return Err(Error::Field);
                }
                super::spdif::CLOCK
            }
            Extra::Status(kind, ..)
                if device == Kind::Spdif && self.port.direction() == Direction::Playback =>
            {
                if !matches!(kind, 1 | 2) {
                    return Err(Error::Field);
                }
                super::spdif::CHANNEL_STATUS
            }
            Extra::SharedClock(_) => 0x0001_028c,
            Extra::DigitalClock(..) => 0x0001_0239,
            Extra::SerialClock(..) => 0x0001_0238,
            _ => return Err(Error::Port),
        };
        self.port.one(self.layout, dst, id, |w| match self.value {
            Extra::UsbDevice(n) | Extra::UsbInterval(n) | Extra::Delay(n) | Extra::Topology(n) => {
                versioned(w, n)
            }
            Extra::UsbEndian(on)
            | Extra::Island(on)
            | Extra::Power(on)
            | Extra::SharedClock(on) => versioned(w, u32::from(on)),
            Extra::Alignment(n) => w.u32(n),
            Extra::Deregister => Ok(()),
            Extra::SpdifClock(hz, root) => {
                versioned(w, hz)?;
                w.u32(root)
            }
            Extra::Status(kind, bits, mask) => {
                versioned(w, kind)?;
                w.bytes(bits)?;
                w.bytes(mask)
            }
            Extra::DigitalClock(hz, root) => {
                versioned(w, hz)?;
                words(w, &[root, 0])
            }
            Extra::SerialClock(a, b, source, root, mode) => {
                versioned(w, a)?;
                w.u32(b)?;
                words(w, &[source, root, mode, 0])
            }
            _ => Err(Error::Field),
        })
    }
}
/// Grouped interface command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GroupConfig<'a> {
    /// Active channels and I²S ports.
    I2s(u16, &'a [Port]),
    /// Group timing and TDM ports.
    Tdm(Media, Tdm, &'a [Port]),
    /// TDM lane mask.
    Lanes(u16),
    /// Enable or disable a configured group.
    Enable(bool),
}

/// Configure several ports as one interface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Group<'a> {
    /// Group ID, or a port ID for single-interface lane selection.
    pub id: u16,
    /// Negotiated parameter header.
    pub layout: Layout,
    /// Operation.
    pub config: GroupConfig<'a>,
}

impl Command for Group<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let param = match self.config {
            GroupConfig::I2s(..) => 0x0001_0255,
            GroupConfig::Tdm(..) => 0x0001_029e,
            GroupConfig::Lanes(mask) => {
                // Regular TDM interfaces use the port header and device
                // module. A group ID selects the service command.
                if let Ok(port) = Port::new(self.id) {
                    return Options {
                        port,
                        layout: self.layout,
                        value: Extra::TdmLanes(mask),
                    }
                    .encode(dst);
                }
                AFE_PARAM_ID_TDM_LANE_CONFIG
            }
            GroupConfig::Enable(_) => 0x0001_0256,
        };
        Target::Afe.one(
            self.layout,
            dst,
            Id::new(AFE_MODULE_GROUP_DEVICE, param),
            |w| {
                if matches!(self.id, 0 | u16::MAX) {
                    return Err(Error::Port);
                }
                let (ports, channels, kind) = match self.config {
                    GroupConfig::I2s(n, p) if (1..=16).contains(&n) => (p, n, Kind::I2s),
                    GroupConfig::Tdm(_, _, p) => (p, 0, Kind::Tdm),
                    GroupConfig::Lanes(mask) => return lanes(w, self.id, mask),
                    GroupConfig::Enable(enable) => return words(w, &[self.id, u16::from(enable)]),
                    GroupConfig::I2s(..) => return Err(Error::Field),
                };
                if ports.is_empty() || ports.len() > 8 {
                    return Err(Error::Length);
                }
                let mut ids = [u16::MAX; 8];
                for (i, &p) in ports.iter().enumerate() {
                    if p.kind() != kind
                        || ids.contains(&p.id())
                        || p.direction() != ports[0].direction()
                    {
                        return Err(Error::Port);
                    }
                    ids[i] = p.id();
                }
                w.u32(1)?;
                words(w, &[self.id, channels])?;
                words(w, &ids)?;
                if let GroupConfig::Tdm(m, t, _) = self.config {
                    m.check()?;
                    t.check()?;
                    w.u32(u32::from(m.channels))?;
                    w.u32(m.rate)?;
                    w.u32(u32::from(m.bits))?;
                    words(w, &[t.slots, t.width])?;
                    w.u32(t.mask)
                } else {
                    w.zero(20)
                }
            },
        )
    }
}

#[cfg(kani)]
#[kani::proof]
fn tdm_channel_groups() {
    let id: u16 = kani::any();
    if let Ok(p) = Port::new(id) {
        if let Some(group) = p.tdm_group() {
            assert_eq!(p.kind(), Kind::Tdm);
            assert!((0x9100..=0x9191).contains(&group));
            assert_eq!(group & 0xf, id & 1);
            assert_eq!(group >> 4, (id >> 4) + 0x10);
            assert!(Port::new(group).is_err());
        } else {
            assert_ne!(p.kind(), Kind::Tdm);
        }
    }
}
