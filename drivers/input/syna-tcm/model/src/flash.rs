//! Bootloader fixture with independent word, block and page addressing.
//! A synthetic application advertises the build and customer fields
//! written to its configuration area.
use core::ops::Range;

/// Encoded little-endian bootloader fields and application metadata.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// 0x0b generic, 0x0c TDDI.
    pub loader: u8,
    /// ASIC identifier.
    pub asic: u16,
    /// Write block in 16-bit words.
    pub block: u8,
    /// Erase page in 16-bit words.
    pub page: u16,
    /// Maximum bytes programmed per command.
    pub payload: u16,
    /// Application configuration block and size in bytes.
    pub config: (u16, u16),
    /// Boot configuration block and block count.
    pub boot: (u16, u16),
    /// Display configuration start and block count.
    pub display: (u32, u16),
    /// OTP block and block count.
    pub otp: (u16, u16),
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            loader: 0x0b,
            asic: 0x6655,
            block: 4,
            page: 32,
            payload: 34,
            config: (56, 64),
            boot: (0, 8),
            display: (64, 8),
            otp: (72, 8),
        }
    }
}
/// One injected firmware fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Flip a bit on the next flash read.
    Verify,
    /// Boot with an unexpected build.
    Build,
    /// Boot with an unexpected configuration.
    Customer,
    /// Keep bootloader status busy.
    Busy,
}
/// Actual flash transactions after address conversion.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Operation {
    /// Erase full pages.
    Erase(Range<usize>),
    /// Program previously erased bytes.
    Write(Range<usize>),
    /// Read a region back.
    Read(Range<usize>),
}
/// Byte-addressed model.
pub struct Flash {
    cfg: ModelConfig,
    fault: Option<Fault>,
    /// Bootloader is the current mode.
    pub loading: bool,
    /// Application build identifier.
    pub build: u32,
    /// Customer configuration ID.
    pub customer: [u8; 16],
    /// Nonvolatile storage. Starts programmed to distinguish erase.
    pub bytes: Vec<u8>,
    /// Successful operations.
    pub operations: Vec<Operation>,
}
pub(crate) enum Reply {
    Data(Vec<u8>),
    Reset,
    Failed,
}

impl Flash {
    /// Attach storage to the advertised bootloader.
    pub fn new(cfg: ModelConfig, len: usize) -> Self {
        Self {
            cfg,
            loading: false,
            build: 0x1234_abcd,
            customer: *b"synthetic target",
            fault: None,
            bytes: vec![0; len],
            operations: vec![],
        }
    }
    /// Initial descriptor.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject a device-specific fault.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    fn descriptor(&self) -> Vec<u8> {
        let mut bytes = vec![0; 32];
        bytes[0] = 1;
        bytes[1] = u8::from(self.fault == Some(Fault::Busy));
        bytes[4] = self.cfg.block;
        bytes[9] = 0x42;
        bytes[16..20].copy_from_slice(&self.cfg.display.0.to_le_bytes());
        for (i, word) in [
            (2, self.cfg.asic),
            (5, self.cfg.page),
            (7, self.cfg.payload),
            (12, self.cfg.boot.0),
            (14, self.cfg.boot.1),
            (20, self.cfg.display.1),
            (28, self.cfg.otp.0),
            (30, self.cfg.otp.1),
        ] {
            bytes[i..i + 2].copy_from_slice(&word.to_le_bytes());
        }
        bytes
    }
    fn erase(&mut self, data: &[u8]) -> Option<Reply> {
        let (start, count) = match *data {
            [a, b] => (u16::from(a), u16::from(b)),
            [a, b, c, d] => (u16::from_le_bytes([a, b]), u16::from_le_bytes([c, d])),
            _ => return None,
        };
        let page = usize::from(self.cfg.page) * 2;
        let offset = usize::from(start).checked_mul(page)?;
        let span = offset..offset.checked_add(usize::from(count).checked_mul(page)?)?;
        if span.is_empty() {
            return None;
        }
        self.bytes.get_mut(span.clone())?.fill(0xff);
        self.operations.push(Operation::Erase(span));
        Some(Reply::Data(vec![]))
    }
    fn program(&mut self, data: &[u8]) -> Option<Reply> {
        let (&word, body) = data.split_first_chunk::<2>()?;
        if body.is_empty() || body.len() > usize::from(self.cfg.payload) {
            return None;
        }
        let offset = usize::from(u16::from_le_bytes(word)) * usize::from(self.cfg.block) * 2;
        let span = offset..offset.checked_add(body.len())?;
        let dest = self.bytes.get_mut(span.clone())?;
        if dest.iter().any(|b| *b != 0xff) {
            return None;
        }
        dest.copy_from_slice(body);
        self.operations.push(Operation::Write(span));
        Some(Reply::Data(vec![]))
    }
    fn read(&mut self, data: &[u8]) -> Option<Reply> {
        let (&address, rest) = data.split_first_chunk::<4>()?;
        let offset = (u32::from_le_bytes(address) as usize).checked_mul(2)?;
        let n = usize::from(u16::from_le_bytes(rest.try_into().ok()?)) * 2;
        let span = offset..offset.checked_add(n)?;
        let mut bytes = self.bytes.get(span.clone())?.to_vec();
        if self.fault == Some(Fault::Verify) {
            *bytes.first_mut()? ^= 1;
            self.fault = None;
        }
        self.operations.push(Operation::Read(span));
        Some(Reply::Data(bytes))
    }
    fn boot(&mut self) -> Option<Reply> {
        if !self.operations.is_empty() {
            let offset = usize::from(self.cfg.config.0) * usize::from(self.cfg.block) * 2;
            let header = self.bytes.get(offset..offset + 34)?;
            self.build = u32::from_le_bytes(header[14..18].try_into().ok()?);
            self.customer.copy_from_slice(&header[18..34]);
            match self.fault.take() {
                Some(Fault::Build) => self.build ^= 1,
                Some(Fault::Customer) => self.customer[0] ^= 1,
                _ => (),
            }
        }
        self.loading = false;
        Some(Reply::Reset)
    }
    pub(crate) fn request(&mut self, cmd: u8, data: &[u8]) -> Option<Reply> {
        if cmd == 0x1f && !self.loading {
            self.loading = true;
            return Some(Reply::Reset);
        }
        if !self.loading {
            return None;
        }
        let reply = match cmd {
            2 | 7 | 9 | 10 => return None,
            4 | 0x14 => self.boot(),
            0x10 => Some(Reply::Data(self.descriptor())),
            0x11 => self.erase(data),
            0x12 => self.program(data),
            0x13 => self.read(data),
            _ => None,
        };
        Some(reply.unwrap_or(Reply::Failed))
    }
}
