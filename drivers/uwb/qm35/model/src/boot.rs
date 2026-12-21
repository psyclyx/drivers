//! Stateful ROM and updater protocol peer. The fixture describes only
//! transfer lengths and expected sequencing. Trust and cryptographic
//! verification belong to the chip.
use qm35::rom::Revision;

/// Synthetic device identity and expected component sizes.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Wire command width and ROM behavior.
    pub revision: Revision,
    /// Device ID.
    pub device: u16,
    /// Raw lifecycle.
    pub lifecycle: u32,
    /// Expected lengths of the three certificates and image.
    pub lengths: [usize; 4],
    /// The ROM stage loads an updater.
    pub updater: bool,
    /// B0 lacks READY signaling in the ROM.
    pub legacy: bool,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            revision: Revision::C2,
            device: 0x3570,
            lifecycle: 5,
            lengths: [840, 840, 868, 4096],
            updater: false,
            legacy: true,
        }
    }
}
/// Device-side fault schedule.
#[derive(Clone, Copy, Debug)]
pub enum Fault {
    /// Return no reply to a command.
    Silent(u8),
    /// Deny the first certificate with a status code.
    Reject(u8),
    /// Negative acknowledgement of ROM chunks.
    Resend(u8),
    /// Request updater chunk retransmissions through SS_IRQ.
    Chunk(u8),
    /// Return a malformed updater status magic.
    Magic(u8),
    /// Report updater failure.
    Status(u32),
    /// Suppress the application startup indication.
    Startup,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Application,
    Rom,
    Updater,
}

/// Boot loader fixture. Configure before entering ROM.
pub struct Boot {
    /// Hardware and package geometry.
    pub config: Config,
    /// Command IDs actually observed.
    pub commands: Vec<u8>,
    /// Accepted ROM component byte counts.
    pub received: [usize; 4],
    /// Updater transfers accepted in wire order.
    pub chunks: Vec<usize>,
    /// Per-session protocol violations.
    pub errors: usize,
    mode: Mode,
    active: bool,
    pending: Vec<u8>,
    rejection: bool,
    phase: Option<usize>,
    indirect: bool,
    size: usize,
    remaining: usize,
    status_complete: bool,
    startup: bool,
    silent: Option<u8>,
    denied: Option<u8>,
    resends: u8,
    repeats: u8,
    bad_magic: u8,
    status: u32,
    no_startup: bool,
}
impl Default for Boot {
    fn default() -> Self {
        Self::new(Config::default())
    }
}
impl Boot {
    /// Application mode before reset.
    pub fn new(config: Config) -> Self {
        Self {
            config,
            commands: Vec::new(),
            received: [0; 4],
            chunks: Vec::new(),
            errors: 0,
            mode: Mode::Application,
            active: false,
            pending: Vec::new(),
            rejection: false,
            phase: None,
            indirect: false,
            size: 0,
            remaining: 0,
            status_complete: false,
            startup: false,
            silent: None,
            denied: None,
            resends: 0,
            repeats: 0,
            bad_magic: 0,
            status: 0,
            no_startup: false,
        }
    }
    /// Arm a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Silent(cmd) => self.silent = Some(cmd),
            Fault::Reject(code) => self.denied = Some(code),
            Fault::Resend(n) => self.resends = n,
            Fault::Chunk(n) => self.repeats = n,
            Fault::Magic(n) => self.bad_magic = n,
            Fault::Status(status) => self.status = status,
            Fault::Startup => self.no_startup = true,
        }
    }
    pub(crate) fn reset(&mut self, held: bool) {
        self.startup = false;
        if held {
            self.mode = Mode::Rom;
            self.phase = None;
            self.commands.clear();
            self.received = [0; 4];
            self.chunks.clear();
            self.errors = 0;
            self.indirect = false;
            self.status_complete = false;
            self.size = 0;
            self.remaining = 0;
        } else {
            if self.mode == Mode::Updater && self.status_complete {
                self.startup = true;
            }
            self.mode = Mode::Application;
        }
        self.pending.clear();
        self.active = false;
        self.rejection = false;
    }
    pub(crate) fn active(&self) -> bool {
        self.mode != Mode::Application
    }
    pub(crate) fn startup(&mut self) -> bool {
        core::mem::take(&mut self.startup) && !self.no_startup
    }
    pub(crate) fn ready(&self) -> bool {
        !(self.mode == Mode::Rom && self.config.legacy && self.config.revision == Revision::B0)
    }
    pub(crate) fn irq(&self) -> bool {
        match self.mode {
            Mode::Rom => !self.pending.is_empty(),
            Mode::Updater => self.rejection,
            Mode::Application => false,
        }
    }
    fn done(&self) -> bool {
        self.size != 0 && self.remaining == 0
    }
    pub(crate) fn header(&self, rx: &mut Vec<u8>) {
        match self.mode {
            Mode::Application => {}
            Mode::Rom => {
                let mut s = if self.rejection {
                    0x30
                } else if self.active {
                    0x60
                } else if self.pending.is_empty() {
                    0x20
                } else {
                    0xa0
                };
                if self.config.revision != Revision::B0 {
                    s |= s >> 4;
                }
                rx.extend([s, 1, self.pending.len() as u8, 0]);
                if self.active {
                    rx.extend(&self.pending);
                }
            }
            Mode::Updater => {
                if self.active {
                    rx.extend([0x60, 0, 28, 0]);
                    let magic = if self.bad_magic == 0 {
                        0xcafe_cafe_u32
                    } else {
                        0
                    };
                    for value in [magic, self.status, 0, 1, 0, 0, 0] {
                        rx.extend(value.to_le_bytes());
                    }
                } else if self.done() {
                    rx.extend([0xa0, 0, 28, 0]);
                } else {
                    rx.extend([0x20, 0, 0, 0]);
                }
            }
        }
    }
    pub(crate) fn write(&mut self, raw: &[u8]) {
        let Some((&[flags, id, a, b], data)) = raw.split_first_chunk() else {
            return;
        };
        let len = u16::from_le_bytes([a, b]) as usize;
        let ok = match self.mode {
            Mode::Application => false,
            Mode::Rom => match (flags, id) {
                (0, 0) if data.is_empty() => {
                    self.rejection = false;
                    true
                }
                (0x40, 1) if !self.pending.is_empty() && data.is_empty() => {
                    self.active = true;
                    true
                }
                (0x20, 1) if self.active && len == self.pending.len() && data.len() == len => {
                    self.pending.clear();
                    self.active = false;
                    true
                }
                (0x80, 1) if self.pending.is_empty() && len == data.len() => self.command(data),
                _ => false,
            },
            Mode::Updater => match (flags, id) {
                (0x80, 0) if len == data.len() && len > 4 => self.update(data),
                (0, 0) if len == 0 && data.len() == 4 => true,
                (0x40, 0) if self.done() && data.len() == 4 => {
                    self.active = true;
                    true
                }
                (0x20, 0) if self.active && len == 28 && data.len() == 32 => {
                    self.active = false;
                    if self.bad_magic == 0 {
                        self.status_complete = true;
                    } else {
                        self.bad_magic -= 1;
                    }
                    true
                }
                _ => false,
            },
        };
        if !ok {
            self.errors += 1;
        }
    }
    fn command(&mut self, data: &[u8]) -> bool {
        let b0 = self.config.revision == Revision::B0;
        let width = if b0 { 1 } else { 4 };
        let Some((id, bytes)) = data.split_at_checked(width) else {
            return false;
        };
        if id[1..].iter().any(|v| *v != 0) {
            return false;
        }
        let cmd = id[0];
        self.commands.push(cmd);
        if self.silent == Some(cmd) {
            return true;
        }
        match cmd {
            2 if bytes.is_empty() => {
                self.pending.resize(width, 0);
                self.pending.extend([self.config.revision as u8, 0]);
                self.pending.extend(self.config.device.to_be_bytes());
                true
            }
            3 if bytes.is_empty() => {
                self.pending.resize(width, 0);
                self.pending.extend(0u8..32);
                self.pending
                    .extend(&self.config.lifecycle.to_le_bytes()[..width]);
                self.pending.extend(32u8..48);
                true
            }
            6 if self.config.revision == Revision::C0 && bytes.is_empty() => {
                self.indirect = true;
                self.pending.push(0);
                true
            }
            0 | 1 if bytes.is_empty() => {
                if self.config.revision == Revision::C0 && !self.indirect {
                    return false;
                }
                if (cmd == 1) != matches!(self.config.lifecycle, 5 | 7) {
                    return false;
                }
                self.phase = Some(0);
                self.pending.push(0x11);
                true
            }
            _ => self.component(b0, cmd, bytes),
        }
    }
    fn component(&mut self, b0: bool, cmd: u8, bytes: &[u8]) -> bool {
        let Some(i) = self.phase else { return false };
        let (limit, tag) = if b0 { (1008, 0x10) } else { (2040, 0x13) };
        let left = self.config.lengths[i] - self.received[i];
        if cmd != tag - u8::from(i == 3) || bytes.len() != left.min(limit) {
            return false;
        }
        if i == 0
            && let Some(e) = self.denied
        {
            self.pending.push(e);
            return true;
        }
        if self.resends != 0 {
            self.resends -= 1;
            self.rejection = true;
            return true;
        }
        self.received[i] += bytes.len();
        let next = i + usize::from(bytes.len() == left);
        if next == 4 {
            self.phase = None;
            if self.config.updater {
                self.mode = Mode::Updater;
            } else {
                self.mode = Mode::Application;
                self.startup = true;
            }
        } else {
            self.phase = Some(next);
            self.pending.push([0x11, 0x12, 0x13, 6][next]);
        }
        true
    }
    fn update(&mut self, data: &[u8]) -> bool {
        self.rejection = false;
        let Some((raw, bytes)) = data.split_first_chunk() else {
            return false;
        };
        let sum = bytes.iter().enumerate().fold(0u32, |s, (i, b)| {
            s.wrapping_add(u32::from(*b) << ((i % 4) * 8))
        });
        if u32::from_le_bytes(*raw) != sum {
            return false;
        }
        if self.repeats != 0 {
            self.repeats -= 1;
            self.rejection = true;
            return true;
        }
        let expected = match self.chunks.len() {
            0 => 144,
            1 => 80,
            2 => 2548,
            _ => self.remaining.min(3072),
        };
        if bytes.len() != expected {
            return false;
        }
        if self.chunks.is_empty() {
            if bytes[..4] != *b"PWFC" {
                return false;
            }
            let n = u32::from_le_bytes(bytes[124..128].try_into().unwrap()) as usize;
            let Some(total) = n.checked_add(144) else {
                return false;
            };
            self.size = total;
            self.remaining = total;
        }
        let Some(remaining) = self.remaining.checked_sub(bytes.len()) else {
            return false;
        };
        self.remaining = remaining;
        self.chunks.push(bytes.len());
        true
    }
}
