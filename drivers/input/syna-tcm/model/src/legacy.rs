//! Byte-stream adaptation of v1 to a single-address I²C slave.
use crate::{Injection, ModelConfig, Panel, Protocol};
use i2c_model::Target;
/// Example unshifted client address.
pub const CLIENT: i2c::Client = i2c::Client::new(i2c::Addr::new(0x20));
/// V1 target with read and write continuation at arbitrary I²C STOPs.
pub struct I2cPanel {
    /// Shared firmware interpreter and observables.
    pub panel: Panel,
    reading: bool,
    offset: usize,
    command: Vec<u8>,
    part: Vec<u8>,
    /// Number of write continuations accepted.
    pub continuations: usize,
}
impl I2cPanel {
    /// Power-on reset leaves an identify report pending.
    pub fn new(mut cfg: ModelConfig) -> Self {
        cfg.protocol = Protocol::V1;
        let mut panel = Panel::with_config(cfg);
        panel.respond(0x10, &panel.identify());
        Self {
            panel,
            reading: false,
            offset: 0,
            command: vec![],
            part: vec![],
            continuations: 0,
        }
    }
    /// Controller properties.
    pub const fn config(&self) -> &ModelConfig {
        self.panel.config()
    }
    /// Simulate a firmware error.
    pub fn inject(&mut self, f: Injection) {
        self.panel.inject(f);
    }
    /// NAK all subsequent addresses.
    pub fn vanish(&mut self) {
        self.panel.vanish();
    }
    fn finish_read(&mut self) {
        let Some(mut bytes) = self.panel.rx.pop_front() else {
            return;
        };
        if bytes.len() > self.offset + 1 {
            bytes.drain(..self.offset);
            let mut next = vec![0xa5, 3];
            next.extend_from_slice(&bytes);
            self.panel.rx.push_front(next);
        }
    }
    fn finish_write(&mut self) {
        if self.part.first() == Some(&1) {
            self.continuations += 1;
            self.command.extend_from_slice(&self.part[1..]);
        } else {
            self.command.clear();
            self.command.extend_from_slice(&self.part);
        }
        let Some((&[cmd, lo, hi], data)) = self.command.split_first_chunk::<3>() else {
            return;
        };
        let len = usize::from(u16::from_le_bytes([lo, hi]));
        if data.len() == len {
            self.panel.request(cmd, data);
            self.command.clear();
        }
    }
}
impl Target for I2cPanel {
    fn start(&mut self, read: bool) -> bool {
        if self.panel.gone {
            return false;
        }
        self.reading = read;
        self.offset = 0;
        self.part.clear();
        if read && self.panel.rx.is_empty() {
            let (code, payload) = self.panel.events.pop_front().unwrap_or_default();
            self.panel.respond(code, &payload);
        }
        if read
            && self.panel.corrupt
            && self
                .panel
                .rx
                .front()
                .is_some_and(|v| v.starts_with(&[0xa5, 3]))
        {
            self.panel.corrupt = false;
            if let Some(prefix) = self.panel.rx.front_mut() {
                prefix[1] = 0xff;
            }
        }
        true
    }
    fn write(&mut self, v: u8) -> bool {
        let limit = usize::from(self.config().max_write);
        if self.reading || limit != 0 && self.part.len() >= limit {
            return false;
        }
        self.part.push(v);
        true
    }
    fn read(&mut self) -> u8 {
        let value = self
            .panel
            .rx
            .front()
            .and_then(|v| v.get(self.offset))
            .copied()
            .unwrap_or(0x5a);
        self.offset += 1;
        value
    }
    fn stop(&mut self) {
        if self.reading {
            self.finish_read();
        } else {
            self.finish_write();
        }
    }
    fn irq_asserted(&self) -> bool {
        !self.panel.gone && (!self.panel.rx.is_empty() || !self.panel.events.is_empty())
    }
}
