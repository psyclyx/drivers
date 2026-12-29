//! Virtual USB devices: what sits on a port. Each answers chapter 9
//! standard requests from its own descriptor bytes (written here from the
//! USB 2.0 / HID 1.11 / MSC BOT specifications, not with the driver's
//! encoders) and implements its class: a hub (chapter 11), a HID boot
//! keyboard or mouse, a Bulk-Only mass-storage device with a RAM disk
//! speaking the SCSI commands a host uses at bring-up.

use std::collections::VecDeque;

use scsi_model::{ModelConfig as ScsiConfig, ScsiModel};
use usb::wire::bot::Cbw;
use usb::wire::ch9::{SetupPacket, Speed};

/// Outcome of a control request.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Ctrl {
    /// Accepted; the IN data (truncated to wLength by the host).
    Ok(Vec<u8>),
    /// STALL.
    Stall,
}

/// Outcome of a bulk/interrupt packet exchange.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Pkt {
    /// IN data (may be short) or OUT accepted (empty).
    Data(Vec<u8>),
    /// NAK: nothing yet.
    Nak,
    /// STALL (endpoint halted until CLEAR_FEATURE(ENDPOINT_HALT)).
    Stall,
    /// More data than asked for (babble).
    Babble,
    /// Three bus errors.
    TransactionError,
}

/// One-shot fault switches on a device.
#[derive(Debug, Clone, Default)]
pub struct DeviceFaults {
    /// STALL the next control request.
    pub stall_next_control: bool,
    /// Bus errors on the next bulk/interrupt packet.
    pub transaction_error_next: bool,
    /// Storage: STALL the data-IN stage of the next command (BOT 6.7.2 case).
    pub storage_stall_data_in: bool,
    /// Storage: STALL the next CSW read once (the host retries it).
    pub storage_stall_csw: bool,
    /// Storage: send a zero-length packet before the next CSW.
    pub storage_zlp_before_csw: bool,
    /// Storage: the next CSW carries the wrong tag.
    pub storage_bad_tag: bool,
    /// Storage: the next CSW reports a phase error.
    pub storage_phase_error: bool,
    /// Storage: the next CSW carries this residue even on success.
    pub storage_bogus_residue: Option<u32>,
    /// Storage: GET_MAX_LUN stalls (Linux falls back to one LUN).
    pub storage_stall_max_lun: bool,
}

/// What a device's function is.
#[derive(Debug, Clone)]
pub enum Function {
    /// A hub with ports (chapter 11).
    Hub(HubFunction),
    /// A HID boot keyboard (protocol 1) or mouse (protocol 2).
    Hid(HidFunction),
    /// A Bulk-Only mass-storage device.
    Storage(StorageFunction),
    /// A class function implemented outside this module (UAS, CDC-NCM,
    /// audio): see [`ClassFunction`].
    Class(Box<dyn ClassFunction>),
}

/// A device function written against this model from outside the
/// built-in set: it supplies its descriptors and answers class requests
/// and endpoint traffic; [`VirtualDevice`] keeps chapter 9 (addresses,
/// configuration, halts, strings 0..=3) for it.
pub trait ClassFunction: std::fmt::Debug + std::any::Any {
    /// `bDeviceClass`, `bDeviceSubClass`, `bDeviceProtocol` (default: per
    /// interface, or `0xef/2/1` when the function uses an IAD).
    fn device_class(&self) -> (u8, u8, u8) {
        (0, 0, 0)
    }
    /// Everything after the 9-byte configuration header (interfaces, IADs,
    /// class-specific descriptors, endpoints, SuperSpeed companions) at
    /// `speed`, and `bNumInterfaces`.
    fn descriptors(&self, speed: Speed) -> (Vec<u8>, u8);
    /// String descriptor text for indices above 3 (0..=3 are the model's).
    fn string(&self, index: u8) -> Option<String> {
        let _ = index;
        None
    }
    /// A class or vendor request with its OUT data.
    fn control(&mut self, setup: SetupPacket, out: &[u8], now_ns: u64) -> Ctrl;
    /// SET_INTERFACE: `true` accepts, `false` stalls.
    fn set_interface(&mut self, interface: u8, alt: u8) -> bool {
        let _ = interface;
        alt == 0
    }
    /// CLEAR_FEATURE(ENDPOINT_HALT) on `ep` arrived.
    fn clear_halt(&mut self, ep: u8) {
        let _ = ep;
    }
    /// One exchange on `ep`: OUT `data`, or IN up to `max` bytes. `stream`
    /// is the stream ID (0 when the endpoint has no streams). For an
    /// isochronous endpoint [`Pkt::Nak`] means "nothing this interval"
    /// (a zero-length packet), never a retry.
    fn transfer(&mut self, ep: u8, stream: u16, data: &[u8], max: usize, now_ns: u64) -> Pkt;
    /// Bus reset: back to the Default state.
    fn bus_reset(&mut self) {}
    /// A boxed copy (for `Clone` on [`VirtualDevice`]).
    fn clone_box(&self) -> Box<dyn ClassFunction>;
    /// For [`VirtualDevice::class_mut`].
    fn as_any_mut(&mut self) -> &mut dyn std::any::Any;
}

impl Clone for Box<dyn ClassFunction> {
    fn clone(&self) -> Self {
        self.clone_box()
    }
}

/// A downstream port of a hub (also used for root ports).
#[derive(Debug, Clone, Default)]
pub struct PortState {
    /// What is plugged in.
    pub device: Option<Box<VirtualDevice>>,
    /// Port power on.
    pub powered: bool,
    /// Enabled (after a reset).
    pub enabled: bool,
    /// A reset in progress finishes at this virtual time (ns).
    pub reset_until: Option<u64>,
    /// A SuperSpeed warm (BH) port reset reports its own change bit.
    pub warm: bool,
    /// Over-current condition.
    pub overcurrent: bool,
    /// Suspended.
    pub suspended: bool,
    /// wPortChange bits pending.
    pub change: u16,
}

/// A hub's state.
#[derive(Debug, Clone)]
pub struct HubFunction {
    /// Downstream ports.
    pub ports: Vec<PortState>,
    /// Hub status change bits (local power, over-current).
    pub hub_change: u16,
    /// SuperSpeed hub (SS hub descriptor and bit layout).
    pub superspeed: bool,
    /// Advertise the high-speed hub alternate setting with a TT per port.
    pub multi_tt: bool,
    /// Whether the host has selected that alternate setting.
    pub multi_active: bool,
    /// TT think time in units of eight FS bit times minus one (0..=3).
    pub think_time: u8,
    /// SET_HUB_DEPTH value seen.
    pub depth: Option<u16>,
    /// Reset duration (ns).
    pub reset_ns: u64,
}

/// HID boot device state.
#[derive(Debug, Clone)]
pub struct HidFunction {
    /// 1 keyboard, 2 mouse.
    pub protocol: u8,
    /// Reports waiting to be read on the interrupt IN endpoint.
    pub reports: VecDeque<Vec<u8>>,
    /// Current protocol (0 boot, 1 report); report after reset.
    pub boot_protocol: bool,
    /// SET_IDLE rate seen.
    pub idle: Option<u8>,
    /// LED byte last set.
    pub leds: Option<u8>,
}

/// BOT state machine phase.
#[derive(Debug, Clone, PartialEq, Eq)]
enum BotPhase {
    /// Waiting for a CBW.
    Command,
    /// Data IN pending: bytes to send.
    DataIn(Vec<u8>),
    /// Data OUT expected for `cdb` on `lun`: bytes still to accept.
    DataOut {
        lun: u8,
        cdb: Vec<u8>,
        remaining: usize,
        received: Vec<u8>,
    },
    /// CSW ready.
    Status,
}

/// Mass-storage device state: the Bulk-Only transport (BOT 1.0) around a
/// `halos-scsi-model` target, which answers every CDB.
#[derive(Debug, Clone)]
pub struct StorageFunction {
    /// The SCSI target behind the transport.
    pub scsi: ScsiModel,
    /// GET_MAX_LUN answer.
    pub max_lun: u8,
    /// CDBs received, in order.
    pub commands: Vec<Vec<u8>>,
    /// Bulk-Only resets received.
    pub resets: u32,
    phase: BotPhase,
    tag: u32,
    expected: u32,
    residue: u32,
    status: u8,
}

/// A virtual device.
#[derive(Debug, Clone)]
pub struct VirtualDevice {
    /// Speed it connects at.
    pub speed: Speed,
    /// idVendor.
    pub vendor_id: u16,
    /// idProduct.
    pub product_id: u16,
    /// Address (0 until addressed).
    pub address: u8,
    /// bConfigurationValue selected (0 = unconfigured).
    pub configuration: u8,
    /// Device-side halted endpoints.
    pub halted: Vec<u8>,
    /// Fault switches.
    pub faults: DeviceFaults,
    /// Every SETUP seen.
    pub requests: Vec<SetupPacket>,
    /// The function.
    pub function: Function,
    /// Max power in 2 mA units (bMaxPower).
    pub max_power: u8,
    /// Self powered.
    pub self_powered: bool,
}

const fn bcd_usb(speed: Speed) -> u16 {
    match speed {
        Speed::Super | Speed::SuperPlus => 0x0300,
        Speed::High => 0x0200,
        Speed::Full | Speed::Low => 0x0110,
    }
}

fn ep0_size(speed: Speed) -> u8 {
    match speed {
        Speed::Low | Speed::Full => 8,
        Speed::High => 64,
        Speed::Super | Speed::SuperPlus => 9, // 2^9 = 512
    }
}

fn bulk_size(speed: Speed) -> u16 {
    match speed {
        Speed::Low | Speed::Full => 64,
        Speed::High => 512,
        Speed::Super | Speed::SuperPlus => 1024,
    }
}

fn le16(v: u16) -> [u8; 2] {
    v.to_le_bytes()
}

impl VirtualDevice {
    fn new(speed: Speed, vendor_id: u16, product_id: u16, function: Function) -> Self {
        Self {
            speed,
            vendor_id,
            product_id,
            address: 0,
            configuration: 0,
            halted: Vec::new(),
            faults: DeviceFaults::default(),
            requests: Vec::new(),
            function,
            max_power: 50,
            self_powered: false,
        }
    }

    /// A self-powered high-speed hub (single TT) with `ports` ports; at
    /// SuperSpeed a USB 3 hub.
    #[must_use]
    pub fn hub(speed: Speed, ports: u8) -> Self {
        let mut d = Self::new(
            speed,
            0x0bda,
            0x5411,
            Function::Hub(HubFunction {
                ports: (0..ports).map(|_| PortState::default()).collect(),
                hub_change: 0,
                superspeed: speed >= Speed::Super,
                multi_tt: false,
                multi_active: false,
                think_time: 0,
                depth: None,
                reset_ns: 10_000_000,
            }),
        );
        d.self_powered = true;
        d.max_power = 0;
        d
    }

    /// A boot keyboard (QEMU's `usb-kbd` ids).
    #[must_use]
    pub fn keyboard(speed: Speed) -> Self {
        Self::new(
            speed,
            0x0627,
            0x0001,
            Function::Hid(HidFunction {
                protocol: 1,
                reports: VecDeque::new(),
                boot_protocol: false,
                idle: None,
                leds: None,
            }),
        )
    }

    /// A boot mouse.
    #[must_use]
    pub fn mouse(speed: Speed) -> Self {
        let mut d = Self::keyboard(speed);
        d.product_id = 0x0002;
        if let Function::Hid(h) = &mut d.function {
            h.protocol = 2;
        }
        d
    }

    /// A Bulk-Only disk of `blocks` 512-byte blocks (QEMU's
    /// `usb-storage` ids), LBA `n` filled with byte `n`.
    #[must_use]
    pub fn storage(speed: Speed, blocks: usize) -> Self {
        let mut scsi = ScsiModel::new(ScsiConfig {
            blocks: blocks as u64,
            block_len: 512,
            removable: true,
            // The transport tests do not exercise the power-on unit
            // attention (`halos-scsi-model` and the UAS model do).
            power_on_unit_attention: false,
            vendor: *b"PUREUSB ",
            product: *b"model disk      ",
            revision: *b"1.0 ",
            ..ScsiConfig::default()
        });
        for (i, b) in scsi.store_mut(0).chunks_mut(512).enumerate() {
            b.fill(i as u8);
        }
        Self::new(
            speed,
            0x46f4,
            0x0001,
            Function::Storage(StorageFunction {
                scsi,
                max_lun: 0,
                commands: Vec::new(),
                resets: 0,
                phase: BotPhase::Command,
                tag: 0,
                expected: 0,
                residue: 0,
                status: 0,
            }),
        )
    }

    /// A device whose function is `class` (UAS, CDC-NCM, audio, ...).
    #[must_use]
    pub fn with_class(
        speed: Speed,
        vendor_id: u16,
        product_id: u16,
        class: Box<dyn ClassFunction>,
    ) -> Self {
        Self::new(speed, vendor_id, product_id, Function::Class(class))
    }

    /// The class function, if it is a `T`.
    pub fn class_mut<T: ClassFunction>(&mut self) -> Option<&mut T> {
        match &mut self.function {
            Function::Class(c) => c.as_any_mut().downcast_mut::<T>(),
            _ => None,
        }
    }

    /// The hub function, if this is a hub.
    pub fn as_hub_mut(&mut self) -> Option<&mut HubFunction> {
        match &mut self.function {
            Function::Hub(h) => Some(h),
            _ => None,
        }
    }

    /// The HID function, if this is a keyboard or mouse.
    pub fn as_hid_mut(&mut self) -> Option<&mut HidFunction> {
        match &mut self.function {
            Function::Hid(h) => Some(h),
            _ => None,
        }
    }

    /// The storage function, if this is a disk.
    pub fn as_storage_mut(&mut self) -> Option<&mut StorageFunction> {
        match &mut self.function {
            Function::Storage(s) => Some(s),
            _ => None,
        }
    }

    /// Bus reset: back to the Default state.
    pub fn bus_reset(&mut self) {
        self.address = 0;
        self.configuration = 0;
        self.halted.clear();
        match &mut self.function {
            Function::Hid(h) => {
                h.boot_protocol = false;
                h.idle = None;
            }
            Function::Storage(s) => s.phase = BotPhase::Command,
            Function::Class(c) => c.bus_reset(),
            Function::Hub(h) => {
                h.multi_active = false;
                h.depth = None;
                h.hub_change = 0;
                for p in &mut h.ports {
                    *p = PortState {
                        device: p.device.take(),
                        ..PortState::default()
                    };
                }
            }
        }
    }

    /// USB 2.0 9.6.1 device descriptor.
    #[must_use]
    pub fn device_descriptor(&self) -> [u8; 18] {
        let (class, sub, proto) = match &self.function {
            Function::Hub(h) => (
                9,
                0,
                match self.speed {
                    Speed::Super | Speed::SuperPlus => 3,
                    Speed::High if h.multi_tt => 2,
                    Speed::High => 1,
                    Speed::Low | Speed::Full => 0,
                },
            ),
            Function::Class(c) => c.device_class(),
            _ => (0, 0, 0),
        };
        let v = le16(bcd_usb(self.speed));
        let vid = le16(self.vendor_id);
        let pid = le16(self.product_id);
        [
            18,
            1,
            v[0],
            v[1],
            class,
            sub,
            proto,
            ep0_size(self.speed),
            vid[0],
            vid[1],
            pid[0],
            pid[1],
            0,
            1,
            1,
            2,
            3,
            1,
        ]
    }

    /// The configuration blob (USB 2.0 9.6.3 onwards).
    #[must_use]
    pub fn config_descriptor(&self) -> Vec<u8> {
        let ss = self.speed >= Speed::Super;
        let attrs = 0x80 | if self.self_powered { 0x40 } else { 0 };
        let mut v = vec![9, 2, 0, 0, 1, 1, 0, attrs, self.max_power];
        let ep = |v: &mut Vec<u8>, addr: u8, attr: u8, mps: u16, interval: u8| {
            let m = le16(mps);
            v.extend_from_slice(&[7, 5, addr, attr, m[0], m[1], interval]);
            if ss {
                let [lo, hi] = if attr == 3 { m } else { [0, 0] };
                v.extend_from_slice(&[6, 0x30, 0, 0, lo, hi]);
            }
        };
        match &self.function {
            Function::Hub(h) => {
                v.extend_from_slice(&[9, 4, 0, 0, 1, 9, 0, 0, 0]);
                let bytes = (h.ports.len() / 8 + 1) as u16;
                ep(&mut v, 0x81, 3, bytes, if ss { 8 } else { 12 });
                if self.speed == Speed::High && h.multi_tt {
                    v.extend_from_slice(&[9, 4, 0, 1, 1, 9, 0, 2, 0]);
                    ep(&mut v, 0x81, 3, bytes, 12);
                }
            }
            Function::Hid(h) => {
                v.extend_from_slice(&[9, 4, 0, 0, 1, 3, 1, h.protocol, 0]);
                let rlen = le16(self.report_descriptor().len() as u16);
                v.extend_from_slice(&[9, 0x21, 0x11, 0x01, 0, 1, 0x22, rlen[0], rlen[1]]);
                ep(
                    &mut v,
                    0x81,
                    3,
                    8,
                    if self.speed >= Speed::High { 7 } else { 10 },
                );
            }
            Function::Storage(_) => {
                v.extend_from_slice(&[9, 4, 0, 0, 2, 8, 6, 0x50, 0]);
                let mps = bulk_size(self.speed);
                ep(&mut v, 0x81, 2, mps, 0);
                ep(&mut v, 0x02, 2, mps, 0);
            }
            Function::Class(c) => {
                let (d, n) = c.descriptors(self.speed);
                v[4] = n;
                v.extend_from_slice(&d);
            }
        }
        let total = le16(v.len() as u16);
        v[2] = total[0];
        v[3] = total[1];
        v
    }

    /// The HID report descriptor (HID 1.11 appendix B.1 / B.2 layouts).
    #[must_use]
    pub fn report_descriptor(&self) -> Vec<u8> {
        match &self.function {
            Function::Hid(h) if h.protocol == 2 => vec![
                0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x09, 0x01, 0xa1, 0x00, 0x05, 0x09, 0x19, 0x01,
                0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x95, 0x03, 0x75, 0x01, 0x81, 0x02, 0x95, 0x01,
                0x75, 0x05, 0x81, 0x01, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7f,
                0x75, 0x08, 0x95, 0x02, 0x81, 0x06, 0xc0, 0xc0,
            ],
            Function::Hid(_) => vec![
                0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x75, 0x01, 0x95, 0x08, 0x05, 0x07, 0x19, 0xe0,
                0x29, 0xe7, 0x15, 0x00, 0x25, 0x01, 0x81, 0x02, 0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
                0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02, 0x95, 0x01,
                0x75, 0x03, 0x91, 0x01, 0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0xff, 0x05, 0x07,
                0x19, 0x00, 0x29, 0xff, 0x81, 0x00, 0xc0,
            ],
            _ => Vec::new(),
        }
    }

    fn string(&self, index: u8, lang: u16) -> Option<Vec<u8>> {
        let class;
        let s = match index {
            0 => return Some(vec![4, 3, 0x09, 0x04]),
            1 => "halos-usb-model",
            2 => "virtual device",
            3 => "1",
            _ => match &self.function {
                Function::Class(c) => {
                    class = c.string(index)?;
                    class.as_str()
                }
                _ => return None,
            },
        };
        let _ = lang;
        let mut v = vec![0, 3];
        for u in s.encode_utf16() {
            v.extend_from_slice(&u.to_le_bytes());
        }
        v[0] = v.len() as u8;
        Some(v)
    }

    /// A control request with its OUT data. `now_ns` is the virtual time
    /// (hub port resets complete later).
    pub fn control(&mut self, setup: SetupPacket, out: &[u8], now_ns: u64) -> Ctrl {
        self.requests.push(setup);
        if std::mem::take(&mut self.faults.stall_next_control) {
            return Ctrl::Stall;
        }
        let ty = setup.request_type & 0x60;
        let recip = setup.request_type & 0x1f;
        if ty == 0x00 {
            return self.standard(setup);
        }
        if let Function::Class(c) = &mut self.function
            && (ty == 0x20 || ty == 0x40)
        {
            return c.control(setup, out, now_ns);
        }
        if ty == 0x20 {
            return match &mut self.function {
                Function::Class(_) => Ctrl::Stall,
                Function::Hub(h) => h.class_request(setup, now_ns),
                Function::Hid(h) => h.class_request(setup, out),
                Function::Storage(s) if recip == 1 => {
                    let stall_lun = std::mem::take(&mut self.faults.storage_stall_max_lun);
                    s.class_request(setup, stall_lun)
                }
                Function::Storage(_) => Ctrl::Stall,
            };
        }
        Ctrl::Stall
    }

    fn standard(&mut self, s: SetupPacket) -> Ctrl {
        match (s.request_type, s.request) {
            // GET_STATUS(device / interface / endpoint).
            (0x80, 0x00) => Ctrl::Ok(vec![u8::from(self.self_powered), 0]),
            (0x81, 0x00) => Ctrl::Ok(vec![0, 0]),
            (0x82, 0x00) => Ctrl::Ok(vec![u8::from(self.halted.contains(&(s.index as u8))), 0]),
            // CLEAR_FEATURE(ENDPOINT_HALT).
            (0x02, 0x01) if s.value == 0 => {
                let ep = s.index as u8;
                self.halted.retain(|&e| e != ep);
                if let Function::Class(c) = &mut self.function {
                    c.clear_halt(ep);
                }
                if let Function::Storage(st) = &mut self.function {
                    // A cleared halt after a stalled data stage moves on to status.
                    if matches!(st.phase, BotPhase::DataIn(_) | BotPhase::DataOut { .. }) {
                        st.phase = BotPhase::Status;
                    }
                }
                Ctrl::Ok(Vec::new())
            }
            (0x00 | 0x02, 0x01 | 0x03) => Ctrl::Ok(Vec::new()),
            // SET_ADDRESS.
            (0x00, 0x05) => {
                self.address = s.value as u8;
                Ctrl::Ok(Vec::new())
            }
            // GET_DESCRIPTOR.
            (0x80, 0x06) => match (s.value >> 8) as u8 {
                1 => Ctrl::Ok(self.device_descriptor().to_vec()),
                2 if s.value as u8 == 0 => Ctrl::Ok(self.config_descriptor()),
                3 => self
                    .string(s.value as u8, s.index)
                    .map_or(Ctrl::Stall, Ctrl::Ok),
                // BOS: a minimal set for USB 3 devices (USB 2.0 ext + SS cap).
                0x0f if self.speed >= Speed::Super => Ctrl::Ok(vec![
                    5, 0x0f, 22, 0, 2, 7, 0x10, 2, 0x02, 0, 0, 0, 10, 0x10, 3, 0, 0x0e, 0, 1, 0x0a,
                    0xff, 0x07,
                ]),
                _ => Ctrl::Stall,
            },
            // GET_DESCRIPTOR to an interface (HID report descriptor).
            (0x81, 0x06) if (s.value >> 8) == 0x22 => Ctrl::Ok(self.report_descriptor()),
            // GET_CONFIGURATION.
            (0x80, 0x08) => Ctrl::Ok(vec![self.configuration]),
            // SET_CONFIGURATION.
            (0x00, 0x09) if s.value <= 1 => {
                self.configuration = s.value as u8;
                if let Function::Hub(h) = &mut self.function {
                    h.multi_active = false;
                }
                Ctrl::Ok(Vec::new())
            }
            // SET_INTERFACE: alt 0 for the built-in functions, the class decides.
            (0x01, 0x0b) => match &mut self.function {
                Function::Class(c) => {
                    if c.set_interface(s.index as u8, s.value as u8) {
                        Ctrl::Ok(Vec::new())
                    } else {
                        Ctrl::Stall
                    }
                }
                Function::Hub(h)
                    if s.index == 0
                        && (s.value == 0
                            || (s.value == 1 && self.speed == Speed::High && h.multi_tt)) =>
                {
                    h.multi_active = s.value == 1;
                    Ctrl::Ok(Vec::new())
                }
                _ if s.value == 0 => Ctrl::Ok(Vec::new()),
                _ => Ctrl::Stall,
            },
            // SET_SEL, SET_ISOCH_DELAY.
            (0x00, 0x30 | 0x31) if self.speed >= Speed::Super => Ctrl::Ok(Vec::new()),
            _ => Ctrl::Stall,
        }
    }

    /// One bulk/interrupt packet exchange on `ep` (IN: up to `max` bytes;
    /// OUT: `data`).
    pub fn transfer(&mut self, ep: u8, data: &[u8], max: usize, now_ns: u64) -> Pkt {
        self.transfer_stream(ep, 0, data, max, now_ns)
    }

    /// [`transfer`](Self::transfer) on stream `stream` (0: no streams).
    pub fn transfer_stream(
        &mut self,
        ep: u8,
        stream: u16,
        data: &[u8],
        max: usize,
        now_ns: u64,
    ) -> Pkt {
        if std::mem::take(&mut self.faults.transaction_error_next) {
            return Pkt::TransactionError;
        }
        if self.halted.contains(&ep) {
            return Pkt::Stall;
        }
        let r = match &mut self.function {
            Function::Hub(h) if ep == 0x81 => {
                h.settle(now_ns);
                h.status_change()
            }
            Function::Hid(h) if ep == 0x81 => match h.reports.pop_front() {
                Some(r) if r.len() > max => Pkt::Babble,
                Some(r) => Pkt::Data(r),
                None => Pkt::Nak,
            },
            Function::Storage(s) if ep == 0x02 => s.bulk_out(data, &mut self.faults),
            Function::Storage(s) if ep == 0x81 => s.bulk_in(max, &mut self.faults),
            Function::Class(c) => c.transfer(ep, stream, data, max, now_ns),
            _ => Pkt::Stall,
        };
        if r == Pkt::Stall {
            self.halted.push(ep);
        }
        r
    }
}

impl HubFunction {
    /// Attach a device to a vacant, one-based port and signal
    /// C_PORT_CONNECTION. The host must reset it before routing traffic.
    pub fn attach(&mut self, port: u8, device: VirtualDevice) -> bool {
        let Some(p) = self.ports.get_mut(usize::from(port.wrapping_sub(1))) else {
            return false;
        };
        if p.device.is_some() || self.superspeed != (device.speed >= Speed::Super) {
            return false;
        }
        p.device = Some(Box::new(device));
        p.change |= 1;
        p.enabled = false;
        p.suspended = false;
        p.reset_until = None;
        true
    }

    /// Disconnect one port and notify the interrupt endpoint.
    pub fn detach(&mut self, port: u8) -> Option<VirtualDevice> {
        let p = self.ports.get_mut(usize::from(port).checked_sub(1)?)?;
        let device = p.device.take()?;
        p.change |= 1;
        p.enabled = false;
        p.suspended = false;
        p.reset_until = None;
        Some(*device)
    }

    /// Advance resets that have finished by `now_ns`.
    pub fn settle(&mut self, now_ns: u64) {
        for p in &mut self.ports {
            settle_port(p, now_ns);
        }
    }

    fn port_status(&self, i: usize) -> [u8; 4] {
        let p = &self.ports[i];
        let mut s: u16 = 0;
        if p.device.is_some() {
            s |= 0x0001;
        }
        if p.enabled {
            s |= 0x0002;
        }
        if p.suspended {
            s |= if self.superspeed { 0x0060 } else { 0x0004 };
        }
        if p.overcurrent {
            s |= 0x0008;
        }
        if p.reset_until.is_some() {
            s |= 0x0010;
        }
        if self.superspeed {
            if p.powered {
                s |= 0x0200;
            }
        } else {
            if p.powered {
                s |= 0x0100;
            }
            match p.device.as_ref().map(|d| d.speed) {
                Some(Speed::Low) => s |= 0x0200,
                Some(Speed::High) => s |= 0x0400,
                _ => {}
            }
        }
        let a = le16(s);
        let c = le16(p.change);
        [a[0], a[1], c[0], c[1]]
    }

    fn class_request(&mut self, s: SetupPacket, now_ns: u64) -> Ctrl {
        self.settle(now_ns);
        let port = usize::from(s.index & 0xff);
        let pi = port.wrapping_sub(1);
        let valid = port >= 1 && port <= self.ports.len();
        match (s.request_type, s.request) {
            // GET_DESCRIPTOR(HUB / SS_HUB).
            (0xa0, 0x06) => {
                let n = self.ports.len() as u8;
                if self.superspeed {
                    Ctrl::Ok(vec![12, 0x2a, n, 0x09, 0, 10, 0, 4, 0, 0, 0, 0])
                } else {
                    let mut v = vec![0, 0x29, n, 0x09 | ((self.think_time & 3) << 5), 0, 50, 100];
                    v.extend(std::iter::repeat_n(0u8, usize::from(n) / 8 + 1));
                    v.extend(std::iter::repeat_n(0xffu8, usize::from(n) / 8 + 1));
                    v[0] = v.len() as u8;
                    Ctrl::Ok(v)
                }
            }
            // GET_STATUS(hub).
            (0xa0, 0x00) => {
                let c = le16(self.hub_change);
                Ctrl::Ok(vec![0, 0, c[0], c[1]])
            }
            // CLEAR_FEATURE(hub).
            (0x20, 0x01) if s.value < 2 => {
                self.hub_change &= !(1 << s.value);
                Ctrl::Ok(Vec::new())
            }
            // SET_HUB_DEPTH.
            (0x20, 0x0c) if self.superspeed => {
                self.depth = Some(s.value);
                Ctrl::Ok(Vec::new())
            }
            // CLEAR_TT_BUFFER selects TT 1 for single-TT mode.
            (0x23, 0x08) if !self.superspeed && valid && (self.multi_active || s.index == 1) => {
                Ctrl::Ok(Vec::new())
            }
            // GET_STATUS(port).
            (0xa3, 0x00) if valid => Ctrl::Ok(self.port_status(pi).to_vec()),
            // SET_FEATURE(port).
            (0x23, 0x03) if valid => {
                let p = &mut self.ports[pi];
                match s.value {
                    8 => p.powered = true,
                    4 | 28 if s.value == 4 || self.superspeed => {
                        if p.device.is_some() && p.powered {
                            p.warm = s.value == 28;
                            p.suspended = false;
                            p.reset_until = Some(now_ns.saturating_add(self.reset_ns));
                            p.enabled = false;
                        }
                    }
                    5 if self.superspeed => {
                        p.suspended = (s.index >> 8) & 0xf == 3;
                        p.change |= 0x40;
                    }
                    2 => p.suspended = true,
                    _ => {}
                }
                Ctrl::Ok(Vec::new())
            }
            // CLEAR_FEATURE(port).
            (0x23, 0x01) if valid => {
                let p = &mut self.ports[pi];
                match s.value {
                    1 => p.enabled = false,
                    2 => p.suspended = false,
                    8 => {
                        p.powered = false;
                        p.enabled = false;
                        p.reset_until = None;
                        p.suspended = false;
                    }
                    16..=20 => p.change &= !(1 << (s.value - 16)),
                    25 if self.superspeed => p.change &= !0x40,
                    26 if self.superspeed => p.change &= !0x80,
                    29 if self.superspeed => p.change &= !0x20,
                    _ => {}
                }
                Ctrl::Ok(Vec::new())
            }
            _ => Ctrl::Stall,
        }
    }

    fn status_change(&mut self) -> Pkt {
        if self.hub_change == 0 && self.ports.iter().all(|p| p.change == 0) {
            return Pkt::Nak;
        }
        let mut bits = vec![0; self.ports.len() / 8 + 1];
        bits[0] = u8::from(self.hub_change != 0);
        for (i, p) in self.ports.iter().enumerate() {
            if p.change != 0 {
                let port = i + 1;
                bits[port / 8] |= 1 << (port % 8);
            }
        }
        Pkt::Data(bits)
    }
}

/// Finish a port reset whose time has come (USB 2.0 11.24.2.7.1.5).
pub fn settle_port(p: &mut PortState, now_ns: u64) {
    if let Some(t) = p.reset_until
        && now_ns >= t
    {
        p.reset_until = None;
        if let Some(d) = p.device.as_mut() {
            d.bus_reset();
            p.enabled = true;
        }
        p.change |= if p.warm { 0x0020 } else { 0x0010 };
        p.warm = false;
    }
}

impl HidFunction {
    fn class_request(&mut self, s: SetupPacket, out: &[u8]) -> Ctrl {
        match (s.request_type, s.request) {
            (0x21, 0x0b) => {
                self.boot_protocol = s.value == 0;
                Ctrl::Ok(Vec::new())
            }
            (0x21, 0x0a) => {
                self.idle = Some((s.value >> 8) as u8);
                Ctrl::Ok(Vec::new())
            }
            (0x21, 0x09) if s.value >> 8 == 2 && self.protocol == 1 => {
                self.leds = out.first().copied();
                Ctrl::Ok(Vec::new())
            }
            (0xa1, 0x03) => Ctrl::Ok(vec![u8::from(!self.boot_protocol)]),
            _ => Ctrl::Stall,
        }
    }
}

impl StorageFunction {
    fn class_request(&mut self, s: SetupPacket, stall_lun: bool) -> Ctrl {
        match (s.request_type, s.request) {
            (0xa1, 0xfe) if !stall_lun => Ctrl::Ok(vec![self.max_lun]),
            (0x21, 0xff) => {
                self.resets += 1;
                self.phase = BotPhase::Command;
                Ctrl::Ok(Vec::new())
            }
            _ => Ctrl::Stall,
        }
    }

    /// Command Failed (CHECK CONDITION or BUSY; the target latched the
    /// sense for REQUEST SENSE). With a data-IN stage expected the device
    /// stalls bulk IN rather than send the CSW early (BOT 6.7.2, case
    /// Hi > Di).
    fn fail(&mut self, data_in: bool) {
        self.status = 1;
        self.residue = self.expected;
        self.phase = if data_in && self.expected > 0 {
            BotPhase::DataIn(Vec::new())
        } else {
            BotPhase::Status
        };
    }

    fn bulk_out(&mut self, data: &[u8], faults: &mut DeviceFaults) -> Pkt {
        match std::mem::replace(&mut self.phase, BotPhase::Command) {
            BotPhase::Command => {
                let Some(cbw) = Cbw::parse(data) else {
                    // Not a meaningful CBW: BOT 6.6.1 says stall both pipes.
                    return Pkt::Stall;
                };
                self.commands.push(cbw.cdb().to_vec());
                self.tag = cbw.tag;
                self.expected = cbw.data_length;
                self.status = 0;
                self.residue = 0;
                self.execute(&cbw, faults);
                Pkt::Data(Vec::new())
            }
            BotPhase::DataOut {
                lun,
                cdb,
                remaining,
                mut received,
            } => {
                let take = data.len().min(remaining);
                received.extend_from_slice(&data[..take]);
                if remaining - take == 0 {
                    match self.scsi.execute(u64::from(lun), &cdb, &received) {
                        Some(r) if r.is_good() => {
                            self.residue = self.expected - received.len() as u32;
                            self.phase = BotPhase::Status;
                        }
                        _ => self.fail(false),
                    }
                } else {
                    self.phase = BotPhase::DataOut {
                        lun,
                        cdb,
                        remaining: remaining - take,
                        received,
                    };
                }
                Pkt::Data(Vec::new())
            }
            other => {
                self.phase = other;
                Pkt::Stall
            }
        }
    }

    fn execute(&mut self, cbw: &Cbw, faults: &mut DeviceFaults) {
        let c = cbw.cdb();
        let mut data_in = |me: &mut Self, mut v: Vec<u8>| {
            let want = me.expected as usize;
            v.truncate(want);
            me.residue = (want - v.len()) as u32;
            me.phase = if std::mem::take(&mut faults.storage_stall_data_in) {
                BotPhase::DataIn(Vec::new())
            } else if v.is_empty() {
                BotPhase::Status
            } else {
                BotPhase::DataIn(v)
            };
        };
        // A data-OUT command collects its data first (BOT 6.7.3), then runs.
        let out = self.scsi.data_out_len(c).min(self.expected as usize);
        if !cbw.data_in && out > 0 {
            self.phase = BotPhase::DataOut {
                lun: cbw.lun,
                cdb: c.to_vec(),
                remaining: out,
                received: Vec::new(),
            };
            return;
        }
        match self.scsi.execute(u64::from(cbw.lun), c, &[]) {
            Some(r) if r.is_good() => data_in(self, r.data),
            _ => self.fail(cbw.data_in),
        }
    }

    fn bulk_in(&mut self, max: usize, faults: &mut DeviceFaults) -> Pkt {
        match std::mem::replace(&mut self.phase, BotPhase::Command) {
            BotPhase::DataIn(v) if v.is_empty() => {
                // The injected data-stage stall: halt, then status.
                self.residue = self.expected;
                self.phase = BotPhase::Status;
                Pkt::Stall
            }
            BotPhase::DataIn(mut v) => {
                if v.len() > max {
                    let rest = v.split_off(max);
                    self.phase = BotPhase::DataIn(rest);
                    return Pkt::Data(v);
                }
                self.phase = BotPhase::Status;
                Pkt::Data(v)
            }
            BotPhase::Status => {
                if std::mem::take(&mut faults.storage_stall_csw) {
                    self.phase = BotPhase::Status;
                    return Pkt::Stall;
                }
                if std::mem::take(&mut faults.storage_zlp_before_csw) {
                    self.phase = BotPhase::Status;
                    return Pkt::Data(Vec::new());
                }
                let mut tag = self.tag;
                if std::mem::take(&mut faults.storage_bad_tag) {
                    tag = tag.wrapping_add(1);
                }
                let mut status = self.status;
                if std::mem::take(&mut faults.storage_phase_error) {
                    status = 2;
                }
                let residue = faults.storage_bogus_residue.take().unwrap_or(self.residue);
                let mut v = 0x5342_5355u32.to_le_bytes().to_vec();
                v.extend_from_slice(&tag.to_le_bytes());
                v.extend_from_slice(&residue.to_le_bytes());
                v.push(status);
                Pkt::Data(v)
            }
            other => {
                self.phase = other;
                Pkt::Stall
            }
        }
    }
}
