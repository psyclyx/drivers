//! ILI7807S target with an IRAM-backed DMA1 CRC engine and separate
//! SPI slave and ICE framing.
#![forbid(unsafe_code)]
use spi_model::Target;

/// Read-only chip identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Product identification word at 0x4009c.
    pub pid: u32,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self { pid: 0x7807_1701 }
    }
}

/// Faults that leave SPI electrical framing intact.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Change the response to reads and health checks.
    Ack(u8),
    /// Leave DMA pending.
    Stall(bool),
    /// Invert a digest bit on the next n DMA completions.
    Corrupt(u8),
    /// Return this response to CDC busy-state polls.
    Status(u8),
}

/// Model initially running in application mode.
pub struct Panel {
    config: ModelConfig,
    presence: sim::Presence,
    tx: Vec<u8>,
    mem: Vec<u8>,
    address: usize,
    ice: bool,
    busy: bool,
    report: Vec<u8>,
    ack: u8,
    stall: bool,
    corrupt: u8,
    status: u8,
    downloads: u32,
    /// Slave commands without framing.
    pub commands: Vec<Vec<u8>>,
    /// Number of application code resets.
    pub resets: u32,
}
impl Default for Panel {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Panel {
    /// Create a target with the specified PID.
    pub fn new(config: ModelConfig) -> Self {
        let mut mem = vec![0; 0x7_2200];
        mem[0x4009c..0x400a0].copy_from_slice(&config.pid.to_le_bytes());
        Self {
            config,
            presence: sim::Presence::new(mem.len()),
            mem,
            tx: vec![],
            address: 0,
            ice: false,
            busy: false,
            report: vec![],
            ack: 0xa3,
            stall: false,
            corrupt: 0,
            status: 0x41,
            downloads: 0,
            commands: vec![],
            resets: 0,
        }
    }
    /// Initial silicon identity.
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Simulate loss of power. Further transfers return idle high.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Fault applied to subsequent transfers.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Ack(v) => self.ack = v,
            Fault::Stall(v) => self.stall = v,
            Fault::Corrupt(n) => self.corrupt = n,
            Fault::Status(v) => self.status = v,
        }
    }
    /// Number of ICE opens, including failed downloads.
    pub const fn downloads(&self) -> u32 {
        self.downloads
    }
    /// ICE access latch.
    pub const fn programming(&self) -> bool {
        self.ice
    }
    /// Read or modify device memory.
    pub fn data(&mut self) -> &mut [u8] {
        &mut self.mem
    }
    /// Assert IRQ with an application or gesture packet.
    pub fn queue(&mut self, b: &[u8]) {
        self.report = b.to_vec();
    }

    fn word(&self, a: usize) -> u32 {
        u32::from_le_bytes(self.mem[a..a + 4].try_into().unwrap())
    }
    fn dma(&mut self) {
        if self.stall
            || self.mem[0x41016] != 1
            || self.mem[0x41017] != 3
            || self.word(0x72114) != 0x2725c
            || self.word(0x72108) != 0x8000_0001
            || self.word(0x72118) != 0x8000_0000
        {
            return;
        }
        let address = self.word(0x72104) as usize;
        let n = self.word(0x7211c) as usize;
        let Some(bytes) = self.mem.get(address..).and_then(|m| m.get(..n)) else {
            return;
        };
        let crc = ili7807s::firmware::crc32(bytes) ^ u32::from(self.corrupt > 0);
        self.corrupt = self.corrupt.saturating_sub(1);
        self.mem[0x4101c..0x41020].copy_from_slice(&crc.to_le_bytes());
        self.mem[0x48006] |= 2;
    }
}
impl Target for Panel {
    fn select(&mut self) {
        self.tx.clear();
    }
    fn exchange(&mut self, v: u8) -> u8 {
        if !self.presence.is_present() {
            return 255;
        }
        let i = self.tx.len();
        self.tx.push(v);
        if self.tx[0] == 0x82 && i == 1 && !self.ice {
            return self.ack;
        }
        if self.tx[0] != 0x83 || i == 0 {
            return 0;
        }
        if self.ice {
            return self.mem.get(self.address + i - 1).copied().unwrap_or(255);
        }
        match i {
            1 => self.ack,
            2 => 0,
            3 if self.busy => self.status,
            _ => self.report.get(i - 3).copied().unwrap_or(0),
        }
    }
    fn deselect(&mut self) {
        if !self.presence.is_present() {
            return;
        }
        match self.tx.as_slice() {
            [0x82, 0x25, 0x62, 0x10, 0x18] => {
                self.ice = true;
                self.downloads += 1;
            }
            [0x82, 0x1b, 0x62, 0x10, 0x18] => self.ice = false,
            [0x82, 0x25, x, y, z, rest @ ..] if self.ice => {
                let a = u32::from_le_bytes([*x, *y, *z, 0]) as usize;
                self.address = a;
                if rest.is_empty() {
                    return;
                }
                if let Some(dst) = self.mem.get_mut(a..a + rest.len()) {
                    dst.copy_from_slice(rest);
                    match a {
                        0x40040 if rest == [0xae] => self.resets += 1,
                        0x48006 => self.mem[a] = 0,
                        0x72100 if rest == [0, 0, 0, 1] => self.dma(),
                        _ => (),
                    }
                }
            }
            [0x82, 0, n, rest @ ..] if !self.ice && usize::from(*n) == rest.len() => {
                self.busy =
                    rest == [0xf3] && self.commands.last().is_some_and(|v| v == &[0xf6, 0xf3]);
                self.commands.push(rest.to_vec());
            }
            [0x83, ..] if !self.ice => {
                if !self.busy {
                    self.report.clear();
                }
                self.busy = false;
            }
            _ => (),
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && !self.report.is_empty()
    }
}

/// Small valid AF / B0 image, two AP chunks and a partial tuning word.
pub fn image() -> Vec<u8> {
    let mut b = vec![0; 256 + 2175];
    b[4..12].copy_from_slice(&[2, 8, 0x70, 2, 2, 6, 0x70, 3]);
    b[130..132].copy_from_slice(&[7, 3]);
    for (i, (lo, hi)) in [(0u32, 2095u32), (2096, 2159), (2160, 2174)]
        .into_iter()
        .enumerate()
    {
        let h = 132 + 6 * i;
        b[h..h + 3].copy_from_slice(&lo.to_be_bytes()[1..]);
        b[h + 3..h + 6].copy_from_slice(&hi.to_be_bytes()[1..]);
        let payload = &mut b[256 + lo as usize..=256 + hi as usize];
        let n = payload.len() - 4;
        payload[..n].fill(0xa1 + i as u8);
        if i == 0 {
            payload[n - 8..n - 4].copy_from_slice(&[1, 4, 6, 5]);
        }
        let crc = ili7807s::firmware::crc32(&payload[..n]);
        payload[n..].copy_from_slice(&crc.to_be_bytes());
    }
    b
}
/// One live slot and nine absent contacts.
pub fn packet(x: u16, y: u16) -> [u8; 43] {
    let mut b = [255; 43];
    b[..5].copy_from_slice(&[
        0x5a,
        ((x >> 4) as u8 & 0xf0) | ((y >> 8) as u8 & 15),
        x as u8,
        y as u8,
        15,
    ]);
    b[42] = b[..42].iter().copied().fold(0u8, u8::wrapping_sub);
    b
}

/// SPI wiring for the example and tests.
pub const CLIENT: spi::Client = spi::Client {
    cs: 1,
    max_hz: 12_000_000,
    mode: spi::Mode::Mode0,
};
