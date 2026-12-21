//! Byte-level Qorvo QM35 target. Drive it directly through SPI and
//! GPIO or attach [`Model`] to a [`spi_model::TargetBus`].
#![forbid(unsafe_code)]
mod app;
pub mod boot;

use core::time::Duration;
use gpio::{Gpio, Line};
use hw::{Diag, Kind, Sleep, wait};
use qm35::{Link, Pins};
use spi::{Client, Cursor, Select, Spi, Transfer};
use spi_model::Target;
use std::collections::VecDeque;

/// Logical fixture pins. Reset is active low.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pin {
    /// RESET_N output.
    Reset,
    /// SS_READY input.
    Ready,
    /// SS_IRQ input.
    Output,
    /// EXTON input.
    Exton,
    /// Wake request output.
    Wake,
    /// Optional alternate wake output.
    WakeCs,
}
/// Fixture wiring.
pub fn pins() -> Pins<Pin> {
    let line = |pin| Line {
        pin,
        active_low: pin == Pin::Reset,
    };
    Pins {
        reset: Some(line(Pin::Reset)),
        ready: line(Pin::Ready),
        output: line(Pin::Output),
        exton: Some(line(Pin::Exton)),
        wake: Some(line(Pin::Wake)),
        wake_cs: None,
    }
}
/// Simulated application settings.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Automatically process standard commands.
    pub respond: bool,
    /// Issue session handles rather than echoing the host ID.
    pub handles: bool,
    /// Maximum payload in a UCI reply fragment.
    pub fragment: u8,
    /// Advertised maximum UCI DATA payload per packet.
    pub packet: u16,
    /// Delay completion after CS release on the ideal adapter.
    pub latency: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            respond: true,
            handles: true,
            fragment: 255,
            packet: 275,
            latency: Duration::ZERO,
        }
    }
}
/// Host-visible faults.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Hold READY low.
    Stall(bool),
    /// Suppress READY edges while keeping a high level.
    NoEdge(bool),
    /// Enter deep sleep.
    Sleep,
    /// Send all-zero not-ready headers a fixed number of times.
    Asleep(u8),
    /// Override the next STC without executing the host transaction.
    Status([u8; 4]),
    /// Corrupt the reply after accepting the next transaction.
    Corrupt([u8; 4]),
    /// Reject the next complete command with status 10, using a
    /// generic error notification if true or a response if false.
    Retry(bool),
    /// Withhold the next automatic response.
    Silent,
    /// Ideal adapter fails after this many more bytes.
    Fail(usize, Kind),
    /// Persistent input or output pin fault.
    Pin(Option<Pin>),
}
/// Radio state and independent wire observations.
pub struct Model {
    cfg: ModelConfig,
    /// Accepted application writes in wire order, excluding STC.
    pub writes: Vec<(u8, Vec<u8>)>,
    /// All SPI messages, including incomplete messages.
    pub messages: Vec<Vec<u8>>,
    /// Physical output writes observed on the model.
    pub pins: Vec<(Pin, bool)>,
    /// SPI clock limits selected by the ideal adapter.
    pub rates: Vec<u32>,
    /// Host protocol violations.
    pub errors: usize,
    /// Boot ROM and authenticated updater peer.
    pub boot: boot::Boot,
    app: app::Application,
    queue: VecDeque<(u8, Vec<u8>)>,
    prepared: Option<(u8, Vec<u8>)>,
    tx: Vec<u8>,
    rx: Vec<u8>,
    held: bool,
    reset: bool,
    sleep: bool,
    wake: [bool; 2],
    stall: bool,
    no_edge: bool,
    epoch: u64,
    status: Option<[u8; 4]>,
    corrupt: Option<[u8; 4]>,
    asleep: u8,
    ignored: bool,
    silent: bool,
    gone: bool,
    fail: Option<(usize, Kind)>,
    pin_fault: Option<Pin>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Running application with an empty output queue.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            writes: Vec::new(),
            messages: Vec::new(),
            pins: Vec::new(),
            rates: Vec::new(),
            errors: 0,
            boot: boot::Boot::default(),
            app: app::Application::default(),
            queue: VecDeque::new(),
            prepared: None,
            tx: Vec::new(),
            rx: Vec::new(),
            held: false,
            reset: false,
            sleep: false,
            wake: [false; 2],
            stall: false,
            no_edge: false,
            epoch: 0,
            status: None,
            corrupt: None,
            asleep: 0,
            ignored: false,
            silent: false,
            gone: false,
            fail: None,
            pin_fault: None,
        }
    }
    /// Initial model settings.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Schedule a fault.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Stall(v) => self.stall = v,
            Fault::NoEdge(v) => self.no_edge = v,
            Fault::Sleep => self.sleep = true,
            Fault::Asleep(n) => self.asleep = n,
            Fault::Status(bytes) => self.status = Some(bytes),
            Fault::Corrupt(bytes) => self.corrupt = Some(bytes),
            Fault::Retry(generic) => self.app.retry = Some(generic),
            Fault::Silent => self.silent = true,
            Fault::Fail(n, k) => self.fail = Some((n, k)),
            Fault::Pin(p) => self.pin_fault = p,
        }
    }
    /// Remove the device and its ideal adapter.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
    /// Current READY edge generation.
    pub const fn epoch(&self) -> u64 {
        self.epoch
    }
    /// Synthesize the next READY edge.
    pub fn ready(&mut self) {
        self.epoch = self.epoch.wrapping_add(1);
    }
    /// Is CS asserted?
    pub const fn selected(&self) -> bool {
        self.held
    }
    /// Queue one transport block.
    pub fn deliver(&mut self, id: u8, data: &[u8]) {
        assert!(u16::try_from(data.len()).is_ok());
        self.queue.push_back((id, data.to_vec()));
    }
    /// Number of output blocks including a committed read.
    pub fn queued(&self) -> usize {
        self.queue.len() + usize::from(self.prepared.is_some())
    }
    /// Session state in the simulated application.
    pub fn session(&self, token: u32) -> Option<u8> {
        self.app.state(token)
    }
    fn header(&mut self) {
        if self.gone || self.reset {
            self.ignored = true;
            self.rx.extend([255; 4]);
            return;
        }
        if self.asleep != 0 || self.sleep || self.stall {
            self.asleep = self.asleep.saturating_sub(1);
            self.ignored = true;
            self.rx.extend([0; 4]);
            return;
        }
        if let Some(h) = self.status.take() {
            self.ignored = true;
            self.rx.extend(h);
            return;
        }
        if self.boot.active() {
            self.boot.header(&mut self.rx);
            return;
        }
        let active = u8::from(self.prepared.is_some());
        let waiting = u8::from(!self.queue.is_empty());
        let status = 0x20 | (active << 6) | (waiting << 7);
        if let Some((id, bytes)) = self.prepared.as_ref().or_else(|| self.queue.front()) {
            let [a, b] = (bytes.len() as u16).to_le_bytes();
            self.rx.extend([status, *id, a, b]);
            if active != 0 {
                self.rx.extend_from_slice(bytes);
            }
        } else {
            self.rx.extend([status, 0, 0, 0]);
        }
    }
    fn announce(&mut self) {
        if self.boot.startup() {
            self.deliver(2, &[0x60, 1, 0, 1, 1]);
        }
    }
    fn process(&mut self, request: &[u8]) {
        if self.boot.active() {
            self.boot.write(request);
            self.announce();
            return;
        }
        if request == [0; 4] {
            return;
        }
        let Some((&[flags, id, a, b], data)) = request.split_first_chunk() else {
            return;
        };
        let len = usize::from(u16::from_le_bytes([a, b]));
        if flags == 0x20 {
            if let Some((layer, bytes)) = self.prepared.take()
                && id == layer
                && len == bytes.len()
                && (data.is_empty() || data.len() == len)
            {
                if !data.is_empty() && layer == 2 {
                    self.app.delivered(&bytes);
                }
                return;
            }
            self.errors += 1;
            return;
        }
        if self.prepared.is_some()
            || !matches!(flags, 0x40 | 0x80 | 0xc0)
            || len != data.len()
            || flags == 0x40 && (id != 0 || len != 0)
        {
            self.errors += 1;
            return;
        }
        if flags & 0x40 != 0 {
            self.prepared = self.queue.pop_front();
        }
        if flags & 0x80 != 0 {
            self.writes.push((id, data.to_vec()));
            if self.cfg.respond {
                let mut replies = VecDeque::new();
                if !self.app.request(self.cfg, id, data, &mut replies) {
                    self.errors += 1;
                }
                if !replies.is_empty() && !core::mem::take(&mut self.silent) {
                    self.queue.append(&mut replies);
                }
            }
        }
    }
    fn check_pin(&self, p: Pin) -> Result<(), Kind> {
        if self.gone {
            Err(Kind::Gone)
        } else if self.pin_fault == Some(p) {
            Err(Kind::Device)
        } else {
            Ok(())
        }
    }
}
impl Target for Model {
    fn select(&mut self) {
        self.held = true;
        self.tx.clear();
        self.rx.clear();
        self.ignored = false;
        self.header();
        if let Some(raw) = self.corrupt.take() {
            self.rx[..4].copy_from_slice(&raw);
        }
    }
    fn exchange(&mut self, byte: u8) -> u8 {
        if !self.held || self.gone {
            return 255;
        }
        let v = self.rx.get(self.tx.len()).copied().unwrap_or(0);
        self.tx.push(byte);
        v
    }
    fn deselect(&mut self) {
        if !self.held {
            return;
        }
        self.held = false;
        let request = core::mem::take(&mut self.tx);
        if !self.ignored && !request.is_empty() {
            self.process(&request);
        }
        self.messages.push(request);
        if !self.no_edge {
            self.ready();
        }
    }
    fn irq_asserted(&self) -> bool {
        !self.reset && (self.queued() != 0 || self.boot.irq())
    }
}
impl Gpio for Model {
    type Pin = Pin;
    type Error = Kind;
    fn get(&self, p: Pin) -> Result<bool, Kind> {
        self.check_pin(p)?;
        Ok(match p {
            Pin::Reset => !self.reset,
            Pin::Ready => !self.stall && !self.reset && !self.sleep && self.boot.ready(),
            Pin::Exton => !self.sleep && !self.reset,
            Pin::Output => self.irq_asserted(),
            Pin::Wake => self.wake[0],
            Pin::WakeCs => self.wake[1],
        })
    }
    fn set(&mut self, p: Pin, high: bool) -> Result<(), Kind> {
        self.check_pin(p)?;
        match p {
            Pin::Reset => {
                self.reset = !high;
                if self.reset {
                    self.sleep = false;
                    self.app = app::Application::default();
                    self.prepared = None;
                    self.queue.clear();
                } else {
                    self.boot.reset(self.held);
                    self.announce();
                    self.ready();
                }
            }
            Pin::Wake | Pin::WakeCs => {
                self.wake[usize::from(p == Pin::WakeCs)] = high;
                if high && self.sleep {
                    self.sleep = false;
                    if !self.no_edge {
                        self.ready();
                    }
                }
            }
            _ => return Err(Kind::Invalid),
        }
        self.pins.push((p, high));
        Ok(())
    }
}
impl Spi for Model {
    type Error = Kind;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        ops: &mut [Transfer<'_>],
    ) -> Result<(), Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        if self.held || client.max_hz == 0 {
            return Err(Kind::Invalid);
        }
        let mut bytes = Cursor::new(ops).ok_or(Kind::Invalid)?;
        self.rates.push(client.max_hz);
        self.select();
        while let Some(out) = bytes.output() {
            if let Some((n, k)) = self.fail {
                if n == 0 {
                    self.fail = None;
                    self.deselect();
                    return Err(k);
                }
                self.fail = Some((n - 1, k));
            }
            let input = self.exchange(out);
            assert!(bytes.input(input));
        }
        self.deselect();
        wait::delay(h, self.cfg.latency).await;
        Ok(())
    }
}
impl Select for Model {
    fn set_cs(&mut self, _: &(impl Diag + ?Sized), _: Client, on: bool) -> Result<(), Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        if on {
            if self.held {
                return Err(Kind::Invalid);
            }
            self.select();
        } else {
            self.deselect();
        }
        Ok(())
    }
}
impl Link for Model {
    fn ready_epoch(&self) -> Option<u64> {
        Some(self.epoch)
    }
}
