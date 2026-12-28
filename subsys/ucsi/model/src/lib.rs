//! Platform policy manager with programmable connectors. The same
//! memory serves direct mailbox tests and transports that copy it.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use core::future::{Future, ready};
use hw::{Diag, Kind, Sleep};
use sim::Presence;
use ucsi::{
    Command, ErrorStatus, Mailbox, Version,
    wire::{self, Cci},
};

/// One simulated connector.
#[derive(Clone, Debug, Default)]
pub struct Connector {
    /// GET_CONNECTOR_CAPABILITY response.
    pub capability: [u8; 4],
    /// GET_CONNECTOR_STATUS response.
    pub status: [u8; 19],
    /// Source objects of the partner.
    pub pdos: Vec<u32>,
    /// Partner alternate modes.
    pub modes: Vec<(u16, u32)>,
}
/// Interface revision and connector list.
#[derive(Clone, Debug)]
pub struct ModelConfig {
    /// Interface version.
    pub version: Version,
    /// Capability feature bits.
    pub features: u16,
    /// Connectors, numbered from one.
    pub connectors: Vec<Connector>,
    /// Reset indication already set at power-on.
    pub was_reset: bool,
    /// Alternate modes returned for each request.
    pub batch: usize,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: Version::V2_0,
            features: 0x1f4,
            connectors: vec![Connector {
                capability: [0xe4, 3, 0, 0],
                ..Connector::default()
            }],
            was_reset: false,
            batch: 1,
        }
    }
}
/// One-shot failure of the next command that is not an acknowledgement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Complete with an error and this status.
    Error(ErrorStatus),
    /// Report the command as unsupported.
    Unsupported,
    /// Never complete.
    Hang,
    /// Stay busy until cancelled.
    Busy,
    /// Complete without a notification.
    Silent,
    /// Claim this response length.
    Length(u8),
    /// Return a connector number that does not exist.
    Bogus(u8),
}
/// Shared memory and the firmware behind it.
#[derive(Clone, Debug)]
pub struct Model {
    cfg: ModelConfig,
    mem: Vec<u8>,
    fault: Option<Fault>,
    error: ErrorStatus,
    notified: bool,
    changed: u8,
    enabled: u64,
    presence: Presence,
    remove: Option<u64>,
    accesses: u64,
    /// Every command written.
    pub commands: Vec<Command>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Powered-on firmware.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut mem = vec![0; cfg.version.mailbox()];
        mem[..2].copy_from_slice(&cfg.version.0.to_le_bytes());
        let mut m = Self {
            cfg,
            mem,
            fault: None,
            error: ErrorStatus::default(),
            notified: false,
            changed: 0,
            enabled: 0,
            presence: Presence::new(0),
            remove: None,
            accesses: 0,
            commands: Vec::new(),
        };
        if m.cfg.was_reset {
            m.indicate(Cci::RESET);
        }
        m
    }
    /// Construction parameters.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Enabled notification mask.
    #[must_use]
    pub const fn enabled(&self) -> u64 {
        self.enabled
    }
    /// Unacknowledged connector change, or zero.
    #[must_use]
    pub const fn changed(&self) -> u8 {
        self.changed
    }
    /// Complete mailbox contents.
    #[must_use]
    pub fn memory(&self) -> &[u8] {
        &self.mem
    }
    /// Fail the next command.
    pub fn inject(&mut self, f: Fault) {
        self.fault = Some(f);
    }
    /// Remove now.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Remove at a one-based access.
    pub fn vanish_at(&mut self, n: u64) {
        self.remove = Some(n);
    }
    /// Mailbox accesses so far.
    #[must_use]
    pub const fn accesses(&self) -> u64 {
        self.accesses
    }
    fn access(&mut self) -> Result<(), Kind> {
        self.accesses += 1;
        if self.remove == Some(self.accesses) {
            self.vanish();
        }
        if self.presence.is_present() {
            Ok(())
        } else {
            Err(Kind::Gone)
        }
    }
    fn indicate(&mut self, flags: u32) {
        let v = flags | u32::from(self.changed) << 1;
        self.mem[wire::CCI..wire::CCI + 4].copy_from_slice(&v.to_le_bytes());
    }
    /// Replace a connector's status and notify the host.
    pub fn event(&mut self, n: u8, status: [u8; 19]) {
        self.cfg.connectors[usize::from(n) - 1].status = status;
        if self.enabled & wire::notify::CONNECTOR != 0 {
            self.changed = n;
            self.indicate(0);
            self.notified = true;
        }
    }
    /// Take the notification flag, for a transport model.
    pub fn take(&mut self) -> bool {
        core::mem::take(&mut self.notified)
    }
    fn answer(&mut self, data: &[u8]) {
        let n = data.len().min(self.cfg.version.data());
        self.mem[wire::MESSAGE_IN..wire::MESSAGE_IN + n].copy_from_slice(&data[..n]);
        self.indicate(Cci::COMPLETE | (n as u32) << 8);
    }
    /// Execute one command register write.
    pub fn execute(&mut self, raw: u64) {
        let op = raw as u8;
        self.notified = op != 1;
        if op == 1 {
            self.changed = 0;
            self.enabled = 0;
            return self.indicate(Cci::RESET);
        }
        if op == 4 {
            if raw & 1 << 16 != 0 {
                self.changed = 0;
            }
            return self.indicate(Cci::ACK);
        }
        let fault = self.fault.take();
        match fault {
            Some(Fault::Error(e)) => {
                self.error = e;
                return self.indicate(Cci::COMPLETE | Cci::ERROR);
            }
            Some(Fault::Unsupported) => {
                return self.indicate(Cci::COMPLETE | Cci::NOT_SUPPORTED);
            }
            Some(Fault::Hang) => {
                self.notified = false;
                return self.indicate(0);
            }
            Some(Fault::Busy) => return self.indicate(Cci::BUSY),
            Some(Fault::Silent) => self.notified = false,
            Some(Fault::Bogus(n)) => {
                self.answer(&[]);
                let cci = Cci::COMPLETE | u32::from(n) << 1;
                self.mem[wire::CCI..wire::CCI + 4].copy_from_slice(&cci.to_le_bytes());
                return;
            }
            _ => (),
        }
        let n = usize::from((raw >> 16) as u8 & 0x7f);
        let con = self.cfg.connectors.get(n.wrapping_sub(1)).cloned();
        match (op, con) {
            (5, _) => {
                self.enabled = raw & wire::notify::MASK;
                self.answer(&[]);
            }
            (6, _) => {
                let mut b = [0; 16];
                b[4] = self.cfg.connectors.len() as u8 | 0x80;
                b[5..7].copy_from_slice(&self.cfg.features.to_le_bytes());
                b[8] = 2;
                b[12..14].copy_from_slice(&0x300u16.to_le_bytes());
                self.answer(&b);
            }
            (2, _) | (3 | 9 | 0xb, Some(_)) => self.answer(&[]),
            (7, Some(c)) => self.answer(&c.capability),
            (0xc, _) => {
                let n = usize::from((raw >> 24) as u8 & 0x7f);
                let offset = usize::from((raw >> 32) as u8);
                let data: Vec<u8> = self
                    .cfg
                    .connectors
                    .get(n.wrapping_sub(1))
                    .into_iter()
                    .flat_map(|c| c.modes.iter().skip(offset).take(self.cfg.batch))
                    .flat_map(|(svid, vdo)| {
                        [svid.to_le_bytes().to_vec(), vdo.to_le_bytes().to_vec()]
                    })
                    .flatten()
                    .collect();
                self.answer(&data);
            }
            (0x10, Some(c)) => {
                let offset = usize::from((raw >> 24) as u8);
                let count = (raw >> 32 & 3) as usize + 1;
                let data: Vec<u8> = c
                    .pdos
                    .iter()
                    .skip(offset)
                    .take(count)
                    .flat_map(|v| v.to_le_bytes())
                    .collect();
                self.answer(&data);
            }
            (0x12, Some(c)) => self.answer(&c.status),
            (0x13, _) => self.answer(&self.error.0.to_le_bytes()),
            _ => {
                self.error = ErrorStatus(ErrorStatus::CONNECTOR);
                self.indicate(Cci::COMPLETE | Cci::ERROR);
            }
        }
        if let Some(Fault::Length(n)) = fault {
            self.indicate(Cci::COMPLETE | u32::from(n) << 8);
        }
    }
}
impl Model {
    fn load(&mut self, offset: usize, out: &mut [u8]) -> Result<(), Kind> {
        self.access()?;
        let src = self
            .mem
            .get(offset..offset + out.len())
            .ok_or(Kind::Invalid)?;
        out.copy_from_slice(src);
        Ok(())
    }
    fn store(&mut self, command: Command) -> Result<(), Kind> {
        self.access()?;
        self.commands.push(command);
        self.execute(command.raw());
        Ok(())
    }
}
impl Mailbox for Model {
    type Error = Kind;
    fn read<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        offset: usize,
        out: &mut [u8],
    ) -> impl Future<Output = Result<(), Kind>> {
        ready(self.load(offset, out))
    }
    fn command<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        command: Command,
    ) -> impl Future<Output = Result<(), Kind>> {
        ready(self.store(command))
    }
    fn notified<H: Diag + ?Sized>(&mut self, _: &H) -> Result<bool, Kind> {
        self.access()?;
        Ok(self.take())
    }
}
/// Status of an attached sink port drawing a PD contract.
#[must_use]
pub fn attached(request: u32) -> [u8; 19] {
    let mut s = [0; 19];
    s[..2].copy_from_slice(&(wire::change::CONNECT | wire::change::POWER_MODE).to_le_bytes());
    // PD mode, connected, sink, USB partner, partner is a DFP.
    s[2] = 3 | 1 << 3 | 1 << 5;
    s[3] = 1 << 5;
    s[4..8].copy_from_slice(&request.to_le_bytes());
    s[8] = 1;
    s
}
