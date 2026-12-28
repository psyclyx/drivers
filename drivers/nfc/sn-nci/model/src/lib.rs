//! NXP SN package: NCI, download mode and secure element commands behind
//! an I²C target and three lines.
#![forbid(unsafe_code)]
use gpio::Gpio;
use i2c_model::Target;
use nci::{Tag, op};
use std::{
    collections::VecDeque,
    sync::{Arc, Mutex, MutexGuard, PoisonError},
};

/// Firmware in flash.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Image {
    /// Boots to NCI.
    Good,
    /// Stays in download mode without an open session.
    Loader,
    /// Stays in download mode with an open session.
    Torn,
}
/// Package identity.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Hardware type, ROM, major and minor.
    pub version: [u8; 4],
    /// NCI version.
    pub nci: u8,
    /// Firmware.
    pub image: Image,
    /// Mode follows the download line, as on SN1xx.
    pub line: bool,
}
impl ModelConfig {
    /// SN220 with working firmware.
    pub const SN220: Self = Self {
        version: [0xa3, 1, 1, 0x21],
        nci: 0x20,
        image: Image::Good,
        line: false,
    };
    /// SN110.
    pub const SN110: Self = Self {
        version: [0xa1, 1, 0x10, 0x55],
        line: true,
        ..Self::SN220
    };
    /// SN300.
    pub const SN300: Self = Self {
        version: [0xa5, 2, 0x20, 3],
        ..Self::SN220
    };
}
/// Injected faults.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Do not answer the next command.
    Stall,
    /// Answer the next command with this status only.
    Reject(u8),
    /// Ignore the address this often, as in standby.
    Sleep(usize),
}
/// Lines of the package.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pad {
    /// VEN.
    Enable,
    /// Data ready.
    Irq,
    /// Download request.
    Download,
}

/// Contents of the package.
#[derive(Debug)]
pub struct State {
    cfg: ModelConfig,
    enable: bool,
    request: bool,
    loader: bool,
    gone: bool,
    asleep: usize,
    fault: Option<Fault>,
    rx: VecDeque<u8>,
    tx: Vec<u8>,
    /// Commands received in NCI mode.
    pub commands: Vec<(u16, Vec<u8>)>,
    /// Data packets received.
    pub data: Vec<Vec<u8>>,
    /// Frames received in download mode.
    pub frames: Vec<Vec<u8>>,
    /// Writes without VEN and malformed packets.
    pub invalid: usize,
    /// Falling edges of VEN.
    pub cycles: usize,
    /// Cold resets of the element.
    pub element_resets: usize,
    /// Reset protection inside the chip.
    pub protected: bool,
}
impl State {
    /// VEN level.
    #[must_use]
    pub const fn enabled(&self) -> bool {
        self.enable
    }
    /// Is the chip in download mode?
    #[must_use]
    pub const fn in_download(&self) -> bool {
        self.loader
    }
    /// Queue raw bytes.
    pub fn raw(&mut self, bytes: &[u8]) {
        self.rx.extend(bytes);
    }
    /// Queue a packet.
    pub fn queue(&mut self, tag: Tag, payload: &[u8]) {
        let header = tag.header(false, payload.len()).expect("model packet");
        self.raw(&header);
        self.raw(payload);
    }
    fn set_enable(&mut self, on: bool) {
        if on == self.enable {
            return;
        }
        self.enable = on;
        self.rx.clear();
        self.tx.clear();
        self.cycles += usize::from(!on);
        self.loader = on && (self.cfg.image != Image::Good || (self.cfg.line && self.request));
    }
    fn execute(&mut self, frame: Vec<u8>) {
        if self.loader {
            self.update(frame);
            return;
        }
        let Ok(packet) = nci::Packet::parse(&frame) else {
            self.invalid += 1;
            return;
        };
        match packet.tag {
            Tag::Command(code) => {
                self.commands.push((code, packet.payload.to_vec()));
                self.respond(code, packet.payload);
            }
            Tag::Data(_) => self.data.push(packet.payload.to_vec()),
            _ => self.invalid += 1,
        }
    }
    fn update(&mut self, frame: Vec<u8>) {
        if !matches!(self.fault.take(), Some(Fault::Stall)) {
            let [kind, rom, major, minor] = self.cfg.version;
            match frame.get(2) {
                Some(0xf1) => {
                    let mut r = [0; 20];
                    r[1] = 16;
                    r[3] = kind;
                    r[4] = rom;
                    r[6] = minor;
                    r[7] = major;
                    self.raw(&r);
                }
                Some(0xf2) => {
                    let open = u8::from(self.cfg.image == Image::Torn);
                    self.raw(&[0, 4, 0, open, 0, 0, 0, 0]);
                }
                _ => self.raw(&[0, 4, 0, 0, 0, 0, 0, 0]),
            }
        }
        self.frames.push(frame);
    }
    fn respond(&mut self, code: u16, payload: &[u8]) {
        let reply = Tag::Response(code);
        match self.fault.take() {
            Some(Fault::Reject(status)) => return self.queue(reply, &[status]),
            Some(Fault::Stall) => return,
            _ => {}
        }
        match (code, payload) {
            (op::RESET, [0 | 1]) => {
                self.queue(reply, &[0]);
                let [kind, rom, major, minor] = self.cfg.version;
                let report = [2, 0, self.cfg.nci, 4, 4, kind, rom, major, minor];
                self.queue(Tag::Notification(op::RESET), &report);
            }
            (op::INIT, [0, 0]) => self.queue(
                reply,
                &[0, 1, 0, 0, 0, 4, 0, 4, 255, 255, 1, 0, 0, 2, 1, 0, 2, 0],
            ),
            (0xf1e, []) => {
                self.element_resets += 1;
                self.queue(reply, &[0]);
            }
            (0xf1f, [on @ (0 | 1)]) => {
                self.protected = *on == 1;
                self.queue(reply, &[0]);
            }
            (op::RESET | op::INIT | 0xf1e | 0xf1f, _) => self.queue(reply, &[9]),
            _ => self.queue(reply, &[0]),
        }
    }
}

/// Shared handle, the I²C side of the package.
#[derive(Debug, Clone)]
pub struct Sn(Arc<Mutex<State>>);
impl Sn {
    /// Package with VEN low.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self(Arc::new(Mutex::new(State {
            cfg,
            enable: false,
            request: false,
            loader: false,
            gone: false,
            asleep: 0,
            fault: None,
            rx: VecDeque::new(),
            tx: vec![],
            commands: vec![],
            data: vec![],
            frames: vec![],
            invalid: 0,
            cycles: 0,
            element_resets: 0,
            protected: false,
        })))
    }
    /// Inspect or script the package. Do not hold this across a run.
    pub fn state(&self) -> MutexGuard<'_, State> {
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }
    /// Settings.
    #[must_use]
    pub fn config(&self) -> ModelConfig {
        self.state().cfg
    }
    /// Lines of the same package.
    #[must_use]
    pub fn pads(&self) -> Pads {
        Pads(self.clone())
    }
    /// Arm a fault.
    pub fn inject(&self, fault: Fault) {
        let mut s = self.state();
        match fault {
            Fault::Sleep(n) => s.asleep = n,
            other => s.fault = Some(other),
        }
    }
    /// The package and its lines disappear.
    pub fn vanish(&self) {
        self.state().gone = true;
    }
}
impl Target for Sn {
    fn start(&mut self, _: bool) -> bool {
        let mut s = self.state();
        if s.asleep > 0 {
            s.asleep -= 1;
            return false;
        }
        s.enable && !s.gone
    }
    fn write(&mut self, byte: u8) -> bool {
        self.state().tx.push(byte);
        true
    }
    fn read(&mut self) -> u8 {
        self.state().rx.pop_front().unwrap_or(0xff)
    }
    fn stop(&mut self) {
        let mut s = self.state();
        let frame = core::mem::take(&mut s.tx);
        if !frame.is_empty() {
            s.execute(frame);
        }
    }
    fn irq_asserted(&self) -> bool {
        !self.state().rx.is_empty()
    }
}

/// Pin controller side of the package.
#[derive(Debug, Clone)]
pub struct Pads(Sn);
impl Gpio for Pads {
    type Pin = Pad;
    type Error = hw::Kind;
    fn get(&self, pin: Pad) -> Result<bool, hw::Kind> {
        let s = self.0.state();
        if s.gone {
            return Err(hw::Kind::Gone);
        }
        Ok(match pad_level(&s, pin) {
            Some(level) => level,
            None => !s.rx.is_empty(),
        })
    }
    fn set(&mut self, pin: Pad, high: bool) -> Result<(), hw::Kind> {
        let mut s = self.0.state();
        if s.gone {
            return Err(hw::Kind::Gone);
        }
        match pin {
            Pad::Enable => s.set_enable(high),
            Pad::Download => s.request = high,
            Pad::Irq => return Err(hw::Kind::Invalid),
        }
        Ok(())
    }
}
const fn pad_level(s: &State, pin: Pad) -> Option<bool> {
    match pin {
        Pad::Enable => Some(s.enable),
        Pad::Download => Some(s.request),
        Pad::Irq => None,
    }
}
