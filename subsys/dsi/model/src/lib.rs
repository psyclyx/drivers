//! Shared DSI link for panel and register-level host models.
#![forbid(unsafe_code)]
use core::any::Any;
use dsi::{Channel, Client, Dsi, Flags, Format, Link, Message, Mode, Traffic, dcs, ty};
use hw::{Diag, Sleep, error::Kind};
use std::collections::BTreeMap;
/// Addressable panel or bridge. The bus has already checked the header.
pub trait Target: Any + Send {
    /// Apply a message and copy any reply.
    fn transfer(&mut self, request: Message<'_>, rx: &mut [u8]) -> Result<usize, Kind>;
}
/// Recorded wire transaction.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Record {
    /// Destination channel.
    pub channel: Channel,
    /// Packet type.
    pub kind: u8,
    /// Signaling and batch flags.
    pub flags: Flags,
    /// Request bytes.
    pub data: Vec<u8>,
    /// Returned bytes.
    pub reply: Vec<u8>,
}
/// Ideal adapter, also usable behind an MMIO model.
#[derive(Default)]
pub struct TargetBus {
    targets: [Option<Box<dyn Target>>; 4],
    /// Completed packets.
    pub log: Vec<Record>,
    fault: Option<(usize, Kind)>,
}
impl TargetBus {
    /// Attach one device.
    pub fn with(mut self, vc: Channel, target: impl Target) -> Self {
        self.targets[usize::from(vc.index())] = Some(Box::new(target));
        self
    }
    /// Access a model to change simulated conditions.
    pub fn target<T: Target>(&mut self, vc: Channel) -> Option<&mut T> {
        let device: &mut dyn Any = self.targets[usize::from(vc.index())].as_deref_mut()?;
        device.downcast_mut()
    }
    /// Fail one transfer after the specified number of further requests.
    pub fn inject(&mut self, after: usize, error: Kind) {
        self.fault = Some((after, error));
    }
    /// Dispatch one checked packet immediately.
    pub fn exchange(&mut self, message: Message<'_>, rx: &mut [u8]) -> Result<usize, Kind> {
        message.header(rx.len()).map_err(|_| Kind::Invalid)?;
        if let Some((n, error)) = self.fault {
            if n == 0 {
                self.fault = None;
                return Err(error);
            }
            self.fault = Some((n - 1, error));
        }
        let target = self.targets[usize::from(message.channel.index())]
            .as_mut()
            .ok_or(Kind::Device)?;
        let n = target.transfer(message, rx)?;
        let reply = rx.get(..n).ok_or(Kind::Device)?;
        self.log.push(Record {
            channel: message.channel,
            kind: message.kind,
            flags: message.flags,
            data: message.bytes.to_vec(),
            reply: reply.to_vec(),
        });
        Ok(n)
    }
}
impl Dsi for TargetBus {
    type Error = Kind;
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        message: Message<'_>,
        rx: &mut [u8],
    ) -> impl core::future::Future<Output = Result<usize, Kind>> {
        core::future::ready(self.exchange(message, rx))
    }
}
/// DSI host model bridge. Decodes the hardware's packet header and
/// returns complete wire replies including ECC and CRC.
pub struct Wire {
    /// Attached devices and accepted transfers.
    pub bus: TargetBus,
    sizes: [u16; 4],
}
impl Wire {
    /// A target starts with the default short return size.
    pub fn new(bus: TargetBus) -> Self {
        Self { bus, sizes: [2; 4] }
    }
    /// Decode an ID, two short data / count bytes and optional long payload.
    /// The caller models hardware-specific header arrangements and FIFO limits.
    pub fn packet(
        &mut self,
        id: u8,
        data: [u8; 2],
        payload: &[u8],
        flags: Flags,
    ) -> Result<Vec<u8>, Kind> {
        let channel = Channel::new(id >> 6).ok_or(Kind::Invalid)?;
        let idx = usize::from(channel.index());
        let kind = id & 63;
        let short = match kind {
            ty::SHORT_0
            | ty::READ_0
            | ty::VS_START
            | ty::VS_END
            | ty::HS_START
            | ty::HS_END
            | ty::COLOR_OFF
            | ty::COLOR_ON
            | ty::SHUTDOWN
            | ty::TURN_ON
            | ty::END => Some(0),
            ty::SHORT_1 | ty::READ_1 | ty::DCS_READ | ty::DCS_SHORT => Some(1),
            ty::SHORT_2 | ty::READ_2 | ty::COMPRESS | ty::DCS_PARAM | ty::MAX_RETURN => Some(2),
            _ => None,
        };
        let count = u16::from_le_bytes(data);
        let bytes = match short {
            Some(n) if payload.is_empty() => &data[..n],
            None if usize::from(count) == payload.len() => payload,
            _ => return Err(Kind::Invalid),
        };
        let msg = Message {
            channel,
            kind,
            flags,
            bytes,
        };
        let mut reply = if msg.read() {
            vec![0; usize::from(self.sizes[idx])]
        } else {
            vec![]
        };
        let n = self.bus.exchange(msg, &mut reply)?;
        if kind == ty::MAX_RETURN {
            self.sizes[idx] = count;
        }
        if !msg.read() {
            return Ok(Vec::new());
        }
        reply.truncate(n);
        let dcs = kind == ty::DCS_READ;
        let (ty, params) = match reply.as_slice() {
            [] => return Err(Kind::Device),
            [a] => (if dcs { 0x21 } else { 0x11 }, [*a, 0]),
            [a, b] => (if dcs { 0x22 } else { 0x12 }, [*a, *b]),
            _ => (if dcs { 0x1c } else { 0x1a }, (n as u16).to_le_bytes()),
        };
        let header = dsi::Header {
            id: (channel.index() << 6) | ty,
            data: params,
            long: n > 2,
        };
        let mut wire = header.wire().to_vec();
        if header.long {
            wire.extend_from_slice(&reply);
            wire.extend_from_slice(&dsi::packet::crc(&reply).to_le_bytes());
        }
        Ok(wire)
    }
}
/// Generic DCS target with additional configurable read replies.
pub struct Panel {
    /// Display enabled.
    pub display: bool,
    /// Sleep state.
    pub sleeping: bool,
    /// DCS brightness value.
    pub brightness: u16,
    /// Control display byte.
    pub control: u8,
    /// TE enabled.
    pub tearing: bool,
    /// DSC enabled.
    pub compression: bool,
    /// Inclusive DCS horizontal address range.
    pub columns: Option<[u16; 2]>,
    /// Inclusive DCS vertical address range.
    pub pages: Option<[u16; 2]>,
    /// Last DSC payload.
    pub pps: Option<[u8; 128]>,
    /// Maximum response length, defaults to two bytes.
    pub max_return: u16,
    /// Extra register values keyed by DCS or generic command.
    pub replies: BTreeMap<u8, Vec<u8>>,
}
impl Default for Panel {
    fn default() -> Self {
        Self {
            display: false,
            sleeping: true,
            brightness: 0,
            control: 0,
            tearing: false,
            compression: false,
            pps: None,
            columns: None,
            pages: None,
            max_return: 2,
            replies: BTreeMap::new(),
        }
    }
}
impl Panel {
    /// Power mode when using internal display state.
    pub const fn power(&self) -> u8 {
        0x80 | if self.sleeping { 0 } else { 0x18 } | if self.display { 4 } else { 0 }
    }
    /// Process the command bytes without parsing the packet type.
    pub fn command(&mut self, data: &[u8]) {
        match data {
            [dcs::RESET] => {
                self.sleeping = true;
                self.display = false;
                self.max_return = 2;
                self.tearing = false;
                self.brightness = 0;
                self.control = 0;
                self.compression = false;
                self.pps = None;
                self.columns = None;
                self.pages = None;
            }
            [opcode @ (dcs::COLUMN | dcs::PAGE), a, b, c, d] => {
                let range = Some([u16::from_be_bytes([*a, *b]), u16::from_be_bytes([*c, *d])]);
                if *opcode == dcs::COLUMN {
                    self.columns = range;
                } else {
                    self.pages = range;
                }
            }
            [dcs::SLEEP_IN] | [dcs::SLEEP_IN, 0] => self.sleeping = true,
            [dcs::SLEEP_OUT] | [dcs::SLEEP_OUT, 0] => self.sleeping = false,
            [dcs::DISPLAY_OFF] | [dcs::DISPLAY_OFF, 0] => self.display = false,
            [dcs::DISPLAY_ON] | [dcs::DISPLAY_ON, 0] => self.display = true,
            [dcs::BRIGHTNESS, hi, lo] => self.brightness = u16::from_be_bytes([*hi, *lo]),
            [dcs::BRIGHTNESS, v] => self.brightness = u16::from(*v),
            [dcs::TE_ON, ..] => self.tearing = true,
            [dcs::TE_OFF, ..] => self.tearing = false,
            [dcs::CONTROL, v] => self.control = *v,
            [dcs::COMPRESSION, v] => self.compression = v & 1 != 0,
            _ => {}
        }
    }
    fn read(&self, cmd: u8, rx: &mut [u8]) -> Result<usize, Kind> {
        let power = [self.power()];
        let brightness = self.brightness.to_be_bytes();
        let data = if let Some(v) = self.replies.get(&cmd) {
            v.as_slice()
        } else {
            match cmd {
                dcs::GET_POWER => &power[..],
                dcs::READ_BRIGHTNESS => &brightness[..],
                _ => return Err(Kind::Device),
            }
        };
        let len = data.len().min(usize::from(self.max_return));
        rx.get_mut(..len)
            .ok_or(Kind::Device)?
            .copy_from_slice(&data[..len]);
        Ok(len)
    }
}
impl Target for Panel {
    fn transfer(&mut self, m: Message<'_>, rx: &mut [u8]) -> Result<usize, Kind> {
        if m.read() {
            return self.read(m.bytes.first().copied().unwrap_or(0), rx);
        }
        match m.kind {
            ty::MAX_RETURN => {
                self.max_return =
                    u16::from_le_bytes(m.bytes.try_into().map_err(|_| Kind::Invalid)?);
            }
            ty::DCS_SHORT | ty::DCS_PARAM | ty::DCS_LONG => self.command(m.bytes),
            ty::COMPRESS => self.compression = m.bytes.first().is_some_and(|v| v & 1 != 0),
            ty::PPS => self.pps = Some(m.bytes.try_into().map_err(|_| Kind::Invalid)?),
            _ => {}
        }
        Ok(0)
    }
}
/// Sample virtual channel.
pub const CHANNEL: Channel = Channel::new(0).unwrap();
/// Single low-power packet.
pub const CLIENT: Client = Client {
    channel: CHANNEL,
    flags: Flags::LP,
};
/// Small progressive RGB timing for host tests.
pub const LINK: Link = Link {
    mode: Mode {
        clock_khz: 33264,
        hdisplay: 800,
        hsync_start: 840,
        hsync_end: 888,
        htotal: 1056,
        vdisplay: 480,
        vsync_start: 493,
        vsync_end: 496,
        vtotal: 525,
        interlace: false,
        phsync: true,
        pvsync: true,
        width_mm: 0,
        height_mm: 0,
    },
    channel: CHANNEL,
    lanes: 4,
    format: Format::Rgb888,
    traffic: Traffic::SyncEvent,
    continuous: true,
    eot: true,
    compression: None,
};
/// One panel on channel zero.
pub fn bus() -> TargetBus {
    TargetBus::default().with(CHANNEL, Panel::default())
}
