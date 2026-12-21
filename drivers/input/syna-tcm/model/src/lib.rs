//! Stateful SPI and I²C targets for marker-based and sequenced TouchComm.
//! Supplies application info and a packed, programmable touch format.
#![forbid(unsafe_code)]
pub mod flash;
pub mod host;
pub mod legacy;
use spi_model::Target;
use std::collections::VecDeque;
use syna_tcm::{Protocol, wire};

/// Coordinate and size program with a four-bit ID and four-bit tool.
pub const FORMAT: &[u8] = &[
    5, 16, 0x18, 8, 1, 6, 4, 7, 4, 8, 12, 9, 12, 10, 8, 0xd1, 8, 0xd2, 8, 0xd3, 8, 3, 0,
];

/// Build a one-contact packed packet for the default layout.
pub fn touch(slot: u8, x: u16, y: u16) -> [u8; 11] {
    [
        0x34,
        0x12,
        1,
        0x10 | slot,
        x as u8,
        (x >> 8) as u8 | ((y as u8) << 4),
        (y >> 4) as u8,
        51,
        0xfb,
        4,
        3,
    ]
}

/// Synthetic controller identity and advertised packet geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Startup packet protocol.
    pub protocol: Protocol,
    /// Firmware part identifier, zero padded.
    pub part: [u8; 16],
    /// Advertised transfer write limit. Zero means unbounded.
    pub max_write: u16,
    /// Application coordinates and slots.
    pub bounds: [u16; 3],
    /// Image rows and columns.
    pub matrix: [u16; 2],
    /// Touch layout capacity.
    pub format_size: u16,
}
impl ModelConfig {
    /// S3908TG geometry for testing both protocols.
    pub const fn new(protocol: Protocol) -> Self {
        Self {
            protocol,
            part: *b"S3908TG\0\0\0\0\0\0\0\0\0",
            max_write: 1024,
            bounds: [1279, 2855, 10],
            matrix: [16, 36],
            format_size: 512,
        }
    }
}
/// Device error injection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Corrupt one continuation.
    Corrupt,
    /// Return idle in response to commands.
    Stall,
    /// Deliver a spontaneous identify report.
    Reset,
    /// Reject the next matching command with an error status.
    Reject(u8),
}
/// Touch controller. A packet queued with [`Panel::queue`] asserts attention.
pub struct Panel {
    cfg: ModelConfig,
    gone: bool,
    tx: Vec<u8>,
    rx: VecDeque<Vec<u8>>,
    events: VecDeque<(u8, Vec<u8>)>,
    pending: VecDeque<Vec<u8>>,
    sequence: bool,
    retry: Option<Vec<u8>>,
    reject: Option<u8>,
    /// Optional bootloader and storage model.
    pub flash: Option<flash::Flash>,
    /// Optional volatile configuration status.
    pub host: Option<host::Download>,
    /// Current dynamic fields, indexed by protocol ID.
    pub parameters: [u16; 256],
    /// Enabled asynchronous reports.
    pub reporting: [bool; 256],
    /// Deep sleep command state.
    pub sleeping: bool,
    /// Application status word.
    pub status: u16,
    /// Firmware-supplied layout.
    pub format: Vec<u8>,
    /// Firmware maximum v2 read size.
    pub max_read: u16,
    /// Fail the next payload's CRC. Retry returns the intact packet.
    pub corrupt: bool,
    /// Return only idle packets on command requests.
    pub stall: bool,
    /// Include v1 CRC and extra return code.
    pub extra: bool,
    /// All commands after startup, including ACK and GET_REPORT.
    pub commands: Vec<(u8, Vec<u8>)>,
}
impl Panel {
    /// S3908TG, 1280 × 2856 pixels, 16 × 36 sensor.
    pub fn new(protocol: Protocol) -> Self {
        Self::with_config(ModelConfig::new(protocol))
    }
    /// Choose the controller profile.
    pub fn with_config(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            gone: false,
            tx: vec![],
            rx: VecDeque::new(),
            pending: VecDeque::new(),
            events: VecDeque::new(),
            sequence: false,
            retry: None,
            reject: None,
            flash: None,
            host: None,
            parameters: [0; 256],
            reporting: [false; 256],
            sleeping: false,
            status: 0,
            format: FORMAT.to_vec(),
            max_read: 2048,
            corrupt: false,
            stall: false,
            extra: false,
            commands: vec![],
        }
    }
    /// Identity and geometry.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Force a device-level fault.
    pub fn inject(&mut self, fault: Injection) {
        match fault {
            Injection::Corrupt => self.corrupt = true,
            Injection::Stall => self.stall = true,
            Injection::Reset => self.reset(),
            Injection::Reject(cmd) => self.reject = Some(cmd),
        }
    }
    /// External reset. Drop partial messages and leave one startup
    /// report for the next transaction.
    pub fn reset(&mut self) {
        self.events.clear();
        self.rx.clear();
        self.pending.clear();
        self.retry = None;
        self.sleeping = false;
        self.parameters.fill(0);
        self.reporting.fill(false);
        self.events.push_front((0x10, self.identify()));
    }
    /// Disconnect the panel.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
    /// Enqueue an asynchronous report.
    pub fn queue(&mut self, code: u8, data: &[u8]) {
        self.events.push_back((code, data.to_vec()));
    }
    fn identify(&self) -> Vec<u8> {
        let mut b = vec![
            0;
            if self.cfg.protocol == Protocol::V1 {
                24
            } else {
                28
            }
        ];
        b[0] = if self.cfg.protocol == Protocol::V1 {
            1
        } else {
            2
        };
        b[1] = self
            .flash
            .as_ref()
            .filter(|f| f.loading)
            .map_or(1, |f| f.config().loader);
        b[2..18].copy_from_slice(&self.cfg.part);
        b[18..22].copy_from_slice(
            &self
                .flash
                .as_ref()
                .map_or(0x1234_abcd, |f| f.build)
                .to_le_bytes(),
        );
        if let Some(download) = &self.host {
            download.identify(&mut b);
        }
        b[22..24].copy_from_slice(&self.cfg.max_write.to_le_bytes());
        if b.len() > 24 {
            b[24..26].copy_from_slice(&self.max_read.to_le_bytes());
            b[26..28].copy_from_slice(&2048u16.to_le_bytes());
        }
        b
    }
    fn app(&self) -> Vec<u8> {
        let mut b = vec![0; 48];
        if let Some(flash) = &self.flash {
            let (block, len) = flash.config().config;
            b[8..10].copy_from_slice(&block.to_le_bytes());
            b[10..12].copy_from_slice(&len.to_le_bytes());
            b[16..32].copy_from_slice(&flash.customer);
        } else {
            b[16..20].copy_from_slice(b"cm40");
        }
        if let Some(id) = self.host.as_ref().and_then(|d| d.app.get(18..34)) {
            b[16..32].copy_from_slice(id);
        }
        for (i, v) in [
            (2, self.status),
            (12, self.cfg.format_size),
            (14, 2048),
            (32, self.cfg.bounds[0]),
            (34, self.cfg.bounds[1]),
            (36, self.cfg.bounds[2]),
            (40, self.cfg.matrix[0]),
            (42, self.cfg.matrix[1]),
        ] {
            b[i..i + 2].copy_from_slice(&v.to_le_bytes());
        }
        b
    }
    fn continuation(&mut self) {
        if let Some(payload) = self.pending.pop_front() {
            let mut data = wire::header(3, payload.len() as u16, self.sequence).to_vec();
            data.extend(payload);
            data.extend(wire::crc16(0xffff, &data).to_be_bytes());
            if self.corrupt {
                self.corrupt = false;
                self.retry = Some(data.clone());
                data[4] ^= 1;
            }
            self.rx.push_back(data);
        }
    }
    fn respond(&mut self, code: u8, data: &[u8]) {
        let len = data.len() as u16;
        if self.cfg.protocol == Protocol::V1 {
            let [lo, hi] = len.to_le_bytes();
            self.rx.push_back(vec![0xa5, code, lo, hi]);
            if len != 0 {
                let mut payload = data.to_vec();
                payload.push(0x5a);
                if self.extra {
                    payload.extend_from_slice(&[0xab, 0xcd, 0, 0x5a]);
                }
                for chunk in payload.chunks(2046) {
                    self.rx.push_back([&[0xa5, 3], chunk].concat());
                }
            }
        } else {
            self.rx
                .push_back(wire::header(code, len, self.sequence).to_vec());
            let block = usize::from(self.max_read).clamp(7, 2048) - 6;
            self.pending = data.chunks(block).map(<[u8]>::to_vec).collect();
            self.continuation();
        }
    }
    fn restart(&mut self) {
        self.reset();
        let (code, data) = self.events.pop_front().unwrap();
        self.respond(code, &data);
    }
    fn request(&mut self, cmd: u8, data: &[u8]) {
        self.commands.push((cmd, data.to_vec()));
        if self.stall {
            self.respond(0, &[]);
            return;
        }
        if self.reject == Some(cmd) {
            self.reject = None;
            self.respond(9, &[]);
            return;
        }
        if let Some(reply) = self.flash.as_mut().and_then(|f| f.request(cmd, data)) {
            match reply {
                flash::Reply::Data(bytes) => self.respond(1, &bytes),
                flash::Reply::Failed => self.respond(9, &[]),
                flash::Reply::Reset => self.restart(),
            }
            return;
        }
        if cmd == 0x30
            && let Some(download) = &mut self.host
        {
            let ok = download.request(data);
            let status = download.status.to_le_bytes();
            self.respond(if ok { 1 } else { 0x0f }, &status);
            return;
        }
        match cmd {
            2 => self.respond(1, &self.identify()),
            0x20 => self.respond(1, &self.app()),
            0x25 => self.respond(1, &self.format.clone()),
            0x26 if data.len() == usize::from(self.cfg.format_size) => {
                self.format = data.to_vec();
                self.respond(1, &[]);
            }
            7 => {
                if let Some(saved) = self.retry.take() {
                    self.rx.push_back(saved);
                } else {
                    self.continuation();
                }
            }
            10 => {
                let (code, b) = self.events.pop_front().unwrap_or((4, vec![]));
                self.respond(code, &b);
            }
            4 => self.restart(),
            5 | 6 if data.len() == 1 => {
                self.reporting[usize::from(data[0])] = cmd == 5;
                self.respond(1, &[]);
            }
            0x23 if data.len() == 1 => {
                let value = self.parameters[usize::from(data[0])];
                self.respond(1, &value.to_le_bytes());
            }
            0x24 if data.len() == 3 => {
                self.parameters[usize::from(data[0])] = u16::from_le_bytes([data[1], data[2]]);
                self.respond(1, &[]);
            }
            0x2c | 0x2d => {
                self.sleeping = cmd == 0x2c;
                self.respond(1, &[]);
            }
            9 | 0x27 => self.respond(1, &[]),
            _ => self.respond(0xe, &[]),
        }
    }
}
impl Target for Panel {
    fn select(&mut self) {
        self.tx.clear();
    }
    fn exchange(&mut self, v: u8) -> u8 {
        if self.gone {
            return 0xff;
        }
        if self.tx.is_empty() && v == 255 && self.rx.is_empty() && self.cfg.protocol == Protocol::V1
        {
            let (code, data) = self.events.pop_front().unwrap_or((0, vec![]));
            self.respond(code, &data);
        }
        let i = self.tx.len();
        self.tx.push(v);
        self.rx
            .front()
            .and_then(|b| b.get(i))
            .copied()
            .unwrap_or(0x5a)
    }
    fn deselect(&mut self) {
        if self.gone {
            return;
        }
        if self.tx == [2] {
            self.rx.clear();
            self.sequence = false;
            self.retry = None;
            // SPI protocol detection consumes an outstanding startup. It
            // must not leave a second identify ahead of the next report.
            if self.events.front().is_some_and(|e| e.0 == 0x10) {
                self.events.pop_front();
            }
            if self.cfg.protocol == Protocol::V1 {
                self.respond(0x10, &self.identify());
            } else {
                self.events.push_front((0x10, self.identify()));
                self.respond(0, &[]);
            }
            return;
        }
        if self.tx.first() == Some(&255) {
            self.rx.pop_front();
            return;
        }
        let tx = self.tx.clone();
        let (cmd, data) = if self.cfg.protocol == Protocol::V2 {
            let Some((&header, payload)) = tx.split_first_chunk::<4>() else {
                return;
            };
            let n = wire::length(header);
            if !wire::valid(header)
                || payload.len() != n + if n == 0 { 0 } else { 2 }
                || (n > 0 && wire::crc16(0xffff, &tx) != 0)
            {
                return;
            }
            self.sequence = header[3] & 64 != 0;
            (header[0], &payload[..n])
        } else {
            let Some((&[cmd, lo, hi], payload)) = tx.split_first_chunk::<3>() else {
                return;
            };
            let n = usize::from(u16::from_le_bytes([lo, hi]));
            if payload.len() != n + 2 * usize::from(self.extra) {
                return;
            }
            if self.extra && wire::crc16(0xffff, &tx[..n + 3]).to_le_bytes() != payload[n..] {
                return;
            }
            (cmd, &payload[..n])
        };
        self.request(cmd, data);
    }
    fn irq_asserted(&self) -> bool {
        !self.gone && !self.events.is_empty()
    }
}

/// SPI wiring for the example and tests.
pub const CLIENT: spi::Client = spi::Client {
    cs: 0,
    max_hz: 10_000_000,
    mode: spi::Mode::Mode0,
};
