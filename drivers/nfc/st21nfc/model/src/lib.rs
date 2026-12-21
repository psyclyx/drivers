//! ST21 I²C stream with idle characters, response packets and IRQ.
#![forbid(unsafe_code)]
mod protocol;
pub use protocol::Script;
pub mod pins;
use i2c_model::Target;
use nci::{Tag, op};
use std::collections::VecDeque;

/// One-shot command fault.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Never reply.
    Stall,
    /// Reject with a specific NCI status.
    Reject(u8),
}
/// Version and initial padding.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Version byte. The default is NCI 2.0.
    pub version: u8,
    /// Number of idle characters preceding each header.
    pub idle: u8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x20,
            idle: 0,
        }
    }
}
/// ST21 endpoint. The receive FIFO survives STOP between header and body.
pub struct St21 {
    cfg: ModelConfig,
    rx: VecDeque<u8>,
    tx: Vec<u8>,
    fault: Option<Fault>,
    hci: Option<[u8; 2]>,
    limit: u8,
    partial: Option<(u16, Vec<u8>)>,
    inputs: protocol::Inputs,
    scripts: VecDeque<Script>,
    /// Complete commands, excluding headers.
    pub commands: Vec<(u16, Vec<u8>)>,
    /// Complete incoming data messages on modeled connections.
    pub data: Vec<(u8, Vec<u8>)>,
    /// Invalid host requests, sizes, scripts and credit overruns.
    pub invalid: usize,
    /// Packets written by the host.
    pub messages: Vec<Vec<u8>>,
}
impl St21 {
    /// Controller in reset state.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            rx: VecDeque::new(),
            tx: Vec::new(),
            fault: None,
            messages: Vec::new(),
            hci: None,
            limit: 255,
            partial: None,
            inputs: protocol::Inputs::default(),
            scripts: VecDeque::new(),
            commands: vec![],
            data: vec![],
            invalid: 0,
        }
    }
    /// Inspect simulation settings.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Affect the next command.
    pub fn inject(&mut self, f: Fault) {
        self.fault = Some(f);
    }
    /// Queue bytes verbatim.
    pub fn raw(&mut self, bytes: &[u8]) {
        self.rx.extend(bytes);
    }
    /// Queue an asynchronous packet.
    pub fn queue(&mut self, tag: Tag, payload: &[u8]) {
        self.fragment(tag, false, payload);
    }
    fn respond(&mut self, code: u16, payload: &[u8]) {
        let reply = Tag::Response(code);
        if let Some(f) = self.fault.take() {
            if let Fault::Reject(status) = f {
                self.queue(reply, &[status]);
            }
            return;
        }
        let ver = self.cfg.version;
        let [hci, credits] = self.hci.unwrap_or([0; 2]);
        let features = 1 | (u8::from(self.hci.is_some()) << 3);
        match (code, payload) {
            (op::RESET, [0 | 1]) if ver >> 4 == 1 => self.queue(reply, &[0, ver, 0]),
            (op::RESET, [0 | 1]) => {
                self.queue(reply, &[0]);
                self.queue(Tag::Notification(op::RESET), &[2, 0, ver, 2, 4, 1, 2, 3, 4]);
            }
            (op::INIT, []) if ver >> 4 == 1 => self.queue(
                reply,
                &[
                    0, 1, 0, 0, 0, 2, 1, 2, 4, 0, 4, self.limit, 0, 0, 2, 1, 2, 3, 4,
                ],
            ),
            (op::INIT, [0, 0]) if ver >> 4 == 2 => self.queue(
                reply,
                &[
                    0, features, 0, 0, 0, 4, 0, 4, self.limit, hci, credits, 0, 0, 2, 1, 0, 2, 0,
                ],
            ),
            (op::RESET | op::INIT, _) => self.queue(reply, &[9]),
            _ => self.queue(reply, &[0]),
        }
    }
}
impl Target for St21 {
    fn start(&mut self, _: bool) -> bool {
        true
    }
    fn write(&mut self, byte: u8) -> bool {
        self.tx.push(byte);
        true
    }
    fn read(&mut self) -> u8 {
        self.rx.pop_front().unwrap_or(126)
    }
    fn stop(&mut self) {
        if !self.tx.is_empty() {
            let packet = core::mem::take(&mut self.tx);
            self.execute(&packet);
            self.messages.push(packet);
        }
    }
    fn irq_asserted(&self) -> bool {
        !self.rx.is_empty()
    }
}
