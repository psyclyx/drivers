//! Byte-level NT36672C target. Models the dummy cycle, address latch,
//! trim, bootloader CRC engine, SRAM, reset and event mailbox.
#![forbid(unsafe_code)]
use spi_model::Target;

/// Reported firmware identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Running firmware version.
    pub version: u8,
    /// Firmware sub-version.
    pub subversion: u8,
    /// Project ID.
    pub project: u16,
}
/// Hardware behavior at the next boot or mailbox transaction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Suppress the ready state at startup.
    BootStall(bool),
    /// Leave the command port busy.
    Stuck(bool),
    /// Corrupt an SRAM byte immediately before the next CRC calculation.
    Corrupt(usize),
    /// Corrupt the ILM result on every download.
    BadInstruction(bool),
    /// Reject this many applications of a runtime command.
    Nack(u8),
    /// Fail this many F2C request checks.
    DisplayRetry(u16),
    /// Leave the F2C enable bit set.
    DisplayBusy(bool),
}
const EVENT: usize = 0x22d00;

/// Emulated NT36672C, initially running the given firmware.
pub struct Panel {
    config: ModelConfig,
    presence: sim::Presence,
    data: Vec<u8>,
    tx: Vec<u8>,
    page: usize,
    event: Option<[u8; 78]>,
    corrupt: Option<usize>,
    bad_ilm: bool,
    nack: u8,
    display_retry: u16,
    display_busy: bool,
    display_off: bool,
    downloads: u32,
    packets: Vec<Vec<u8>>,
    /// Ignore boot-ready to exercise reset timeouts.
    crc_failure: bool,
    /// Do not acknowledge a host command.
    stuck: bool,
    /// Commands in issue order.
    pub commands: Vec<u8>,
}
impl Panel {
    /// Project 0x1234, sub-version 2.
    pub fn new(version: u8) -> Self {
        Self::with_config(ModelConfig {
            version,
            subversion: 2,
            project: 0x1234,
        })
    }
    /// Create a controller with the chosen project and firmware IDs.
    pub fn with_config(config: ModelConfig) -> Self {
        let version = config.version;
        let mut data = vec![0; 0x4_0000];
        data[0x1f64e..0x1f654].copy_from_slice(&[12, 0x13, 0x2c, 0x72, 0x66, 3]);
        data[EVENT + 0x60] = 0xa3;
        data[EVENT + 0x78] = version;
        data[EVENT + 0x79] = !version;
        data[EVENT + 0x85] = config.subversion;
        data[EVENT + 0x9a..EVENT + 0x9c].copy_from_slice(&config.project.to_le_bytes());
        data[0x3f30e] = 5;
        Self {
            config,
            presence: sim::Presence::new(data.len()),
            data,
            tx: vec![],
            page: 0,
            event: None,
            corrupt: None,
            bad_ilm: false,
            nack: 0,
            display_retry: 0,
            display_busy: false,
            display_off: false,
            downloads: 0,
            packets: vec![],
            crc_failure: false,
            stuck: false,
            commands: vec![],
        }
    }
    /// Initial firmware identity.
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Simulate loss of power. Further transfers return idle high.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inject an interrupt.
    pub fn queue(&mut self, data: [u8; 78]) {
        self.event = Some(data);
    }
    /// XDATA, including SRAM, for inspection and fault injection.
    pub fn data(&mut self) -> &mut [u8] {
        &mut self.data
    }

    /// Inject a boot or command fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::BootStall(v) => self.crc_failure = v,
            Fault::Stuck(v) => self.stuck = v,
            Fault::Corrupt(off) => self.corrupt = Some(off),
            Fault::BadInstruction(v) => self.bad_ilm = v,
            Fault::Nack(n) => self.nack = n,
            Fault::DisplayRetry(n) => self.display_retry = n,
            Fault::DisplayBusy(b) => self.display_busy = b,
        }
    }
    /// Number of requests submitted to the hardware CRC engine.
    pub const fn downloads(&self) -> u32 {
        self.downloads
    }
    /// Successful panel display-off request sent over F2C.
    pub const fn display_off(&self) -> bool {
        self.display_off
    }
    /// Host command payloads since the last bootloader reset.
    pub fn packets(&self) -> &[Vec<u8>] {
        &self.packets
    }
    fn field(&self, off: usize) -> usize {
        usize::from(self.data[off])
            | usize::from(self.data[off + 1]) << 8
            | usize::from(self.data[off + 2]) << 16
    }
    fn boot(&mut self) {
        self.downloads += 1;
        if let Some(offset) = self.corrupt.take()
            && let Some(b) = self.data[..0x3_0000].get_mut(offset)
        {
            *b ^= 1;
        }
        let mut flags = 4;
        for (index, (address, last)) in [(0x3f128, 0x3f118), (0x3f12c, 0x3f130)]
            .into_iter()
            .enumerate()
        {
            let off = self.field(address);
            let len = (self.field(last) & 0x1_ffff) + 1;
            let Some(bytes) = self.data[..0x3_0000].get(off..off + len) else {
                flags |= 1 << index;
                continue;
            };
            let mut value = hw::crc32::be(u32::MAX, bytes);
            if self.bad_ilm && index == 0 {
                value ^= 1;
            }
            let expected = 0x3f100 + 4 * index;
            if self.data[expected..expected + 4] != value.to_le_bytes() {
                flags |= 1 << index;
            }
            let actual = 0x3f120 + 4 * index;
            self.data[actual..actual + 4].copy_from_slice(&value.to_le_bytes());
        }
        self.data[0x3f133] = flags;
        if flags == 4 && !self.crc_failure {
            self.data[EVENT + 0x60] = 0xa3;
        }
    }
    fn display(&mut self) {
        if self.display_busy {
            return;
        }
        self.data[0x3f280] &= !1;
        self.data[0x3f281] = 0;
        if self.display_retry != 0 {
            self.display_retry -= 1;
            return;
        }
        if self.data[0x3f280] & 0x26 == 0x26
            && self.data[0x3f284..0x3f286] == [0, 0x28]
            && self.data[0x3f286..0x3f289] == [0x98, 0x51, 0]
            && self.data[0x3f283] == 1
            && self.data[0x3f291] == 1
            && self.data[0x25198] == 0
        {
            self.data[0x3f281] = 4;
            self.display_off = true;
        }
    }
    fn commit(&mut self, offset: usize) {
        match offset {
            0x3f0fe if self.data[offset] == 0x69 => {
                self.data[EVENT + 0x60] = 0;
                self.data[0x3f100..0x3f134].fill(0);
                self.data[0x3f30e] = 5;
                self.commands.clear();
                self.packets.clear();
                self.event = None;
            }
            0x3f10d
                if self.data[offset] == 1
                    && self.data[0x3f30e] == 0x85
                    && self.commands.last() == Some(&0xae) =>
            {
                self.boot();
            }
            0x3f280 if self.data[offset] & 1 != 0 => self.display(),
            0x3f0fe if self.data[offset] == 0xaa => self.data[EVENT + 0x60] = 0,
            0x22d50 => {
                self.commands.push(self.data[offset]);
                self.packets.push(self.tx[1..].to_vec());
                if self.nack > 0 && self.data[offset] != 0xae {
                    self.nack -= 1;
                } else if !self.stuck {
                    self.data[offset] = 0;
                }
            }
            _ => (),
        }
    }
}
impl Target for Panel {
    fn select(&mut self) {
        self.tx.clear();
    }
    fn exchange(&mut self, b: u8) -> u8 {
        if !self.presence.is_present() {
            return 255;
        }
        let i = self.tx.len();
        self.tx.push(b);
        let cmd = self.tx[0];
        if i < 2 || cmd & 128 != 0 {
            return 0xff;
        }
        let offset = self.page + usize::from(cmd) + i - 2;
        if cmd == 0
            && self.page == EVENT
            && let Some(data) = self.event.as_ref()
        {
            return data.get(i - 2).copied().unwrap_or(255);
        }
        self.data.get(offset).copied().unwrap_or(255)
    }
    fn deselect(&mut self) {
        if !self.presence.is_present() {
            return;
        }
        let Some((&cmd, payload)) = self.tx.split_first() else {
            return;
        };
        if cmd == 255 && payload.len() == 2 {
            self.page = usize::from(u16::from_be_bytes([payload[0], payload[1]])) << 7;
        } else if cmd == 0 && self.page == EVENT && payload.len() == 79 {
            self.event = None;
        } else if cmd & 128 != 0 && !payload.is_empty() {
            let a = self.page + usize::from(cmd & 127);
            if let Some(dst) = self.data.get_mut(a..a + payload.len()) {
                dst.copy_from_slice(payload);
                self.commit(a);
            }
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.event.is_some()
    }
}

/// Two ILM packets, one DLM packet, one header block, one overlay.
pub fn image() -> Vec<u8> {
    let mut b = vec![0u8; 8196];
    for (offset, value) in [
        (0, 0x40u32),
        (4, 0),
        (8, 516),
        (12, 0x400),
        (16, 0x27040),
        (20, 29),
        (0x30, 0x2b000),
        (0x34, 63),
        (0x38, 0),
        (0x400, 0x28f70),
        (0x404, 7),
        (0x408, 0x800),
    ] {
        b[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
    }
    b[0x28] = 0x11;
    for (i, x) in b[64..581].iter_mut().enumerate() {
        *x = i as u8;
    }
    b[0x800..0x808].copy_from_slice(b"OVERLAYS");
    b[4096..4098].copy_from_slice(&[9, !9]);
    b[8189..8192].copy_from_slice(b"NVT");
    let ilm = hw::crc32::be(u32::MAX, &b[64..581]);
    let dlm = hw::crc32::be(u32::MAX, &b[0x400..0x400 + 30]);
    b[24..28].copy_from_slice(&ilm.to_le_bytes());
    b[28..32].copy_from_slice(&dlm.to_le_bytes());
    footer(&mut b);
    b
}
/// Recompute the binary checksum of a test image with space for the footer.
pub fn footer(b: &mut [u8]) {
    let n = b.len() - 4;
    let checksum = b[..n]
        .iter()
        .fold((n - 1) as u32, |s, &v| s.wrapping_add(u32::from(v)))
        .wrapping_neg();
    b[n..].copy_from_slice(&checksum.to_le_bytes());
}

/// Build a checksummed point packet from the supplied prefix.
pub fn packet(prefix: &[u8]) -> [u8; 78] {
    let mut out = [0u8; 78];
    out[..prefix.len()].copy_from_slice(prefix);
    out[64] = out[..64].iter().copied().fold(0u8, u8::wrapping_sub);
    out
}

/// SPI wiring for the example and tests.
pub const CLIENT: spi::Client = spi::Client {
    cs: 0,
    max_hz: 12_000_000,
    mode: spi::Mode::Mode0,
};
