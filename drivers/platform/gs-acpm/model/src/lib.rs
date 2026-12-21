//! Firmware peer for ACPM queues and latest-value buffers.
//! Only the simulation fixes an SRAM location or service layout.
#![forbid(unsafe_code)]
use gs_acpm::{
    Config, Controller, Kind, Result,
    log::{Record, Source},
    regs::{
        ADDRESS, AP_POLL, BUFFERS, BUILD_INFO, ID, IPC_AP_MAX, IPC_CHANNELS, LOG_BUF_FRONT,
        LOG_BUF_REAR, LOG_DATA, LOG_ENTRY_LEN, LOG_ENTRY_SIZE, NAME, NEXT, NUM_IPC_CHANNELS,
        NUM_PLUGINS, PLUGIN_OPS, PLUGINS, PREEMPT_LOG_BUF_FRONT, PREEMPT_LOG_BUF_REAR,
        PREEMPT_LOG_DATA, PREEMPT_LOG_ENTRY_LEN, Q_ELEM_SIZE, Q_LEN, RX_BASE, RX_FRONT, RX_REAR,
        SIZE, TX_BASE, TX_FRONT, TX_REAR, TYPE,
    },
    sram::DESCRIPTOR,
};
use hw::{Mmio, NopHal, Reg, Window, testing::PresetMmio};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Simulated SRAM aperture.
pub const SRAM: usize = 0x1000;
/// Synthetic framework.
pub const CONFIG: Config = Config::new(0x100, 0x10000);
/// First descriptor.
pub const TABLE: usize = 0x300;
/// Split the simulated address space.
pub fn bind<M: Mmio + Clone>(m: M, cfg: Config) -> Result<Controller<M, Window<M>>> {
    Controller::new(m.clone(), Window::new(m, SRAM), cfg)
}
/// A four- or eight-word command channel over an immutable image of the
/// firmware directory. The MMIO objects are `Sync` even when the active
/// model uses a single-threaded simulator.
pub type Queue<'a, const N: usize> =
    gs_acpm::Channel<'a, PresetMmio<'a>, Window<PresetMmio<'a>>, NopHal, N>;

/// Construct an unpolled service future with this queue to check its
/// size and `Send` bound, including a mailbox transaction. Use [`bind`]
/// with a live model for transactions that need to make progress.
pub fn with_queue<const N: usize>(check: impl FnOnce(Queue<'_, N>)) {
    let mut fw = Firmware::new(Echo);
    fw.add(3, Kind::Queue, 8, u16::try_from(N).unwrap(), true);
    let regs = fw.presets();
    let mut ctl = bind(PresetMmio(&regs), CONFIG).unwrap();
    ctl.start(&NopHal).unwrap();
    check(ctl.channel(3, &NopHal).unwrap());
}

/// Implement a remote service. The model returns the command tag.
pub trait Service {
    /// Advance modeled peripherals and return the next deadline.
    fn tick(&mut self, _now: hw::Instant) -> Option<hw::Instant> {
        None
    }
    /// Replace words in place and return whether a reply should be posted.
    fn execute(&mut self, id: u8, words: &mut [u32]) -> bool;
    /// Observe a buffer doorbell. Update the firmware half independently.
    fn publish(&mut self, _id: u8, _local: &[u32], _remote: &mut [u32]) {}
}
/// A firmware loopback handler.
#[derive(Default)]
pub struct Echo;
impl Service for Echo {
    fn execute(&mut self, _: u8, _: &mut [u32]) -> bool {
        true
    }
    fn publish(&mut self, _: u8, local: &[u32], remote: &mut [u32]) {
        remote.copy_from_slice(local);
    }
}
/// Peer scheduling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Consume commands immediately on a doorbell.
    pub automatic: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self { automatic: true }
    }
}
/// External changes concurrent with host access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Increment the indicated SRAM word after each of the first
    /// `remaining` reads, simulating a busy firmware producer.
    Mutate {
        /// Byte offset from SRAM base.
        offset: usize,
        /// Number of changes.
        remaining: u8,
    },
}
/// Mailbox and SRAM model.
pub struct Firmware<F = Echo> {
    presence: Presence,
    port: gs_mailbox_model::Model,
    sram: Vec<u32>,
    heap: usize,
    count: usize,
    fault: Option<Injection>,
    /// Remote handler.
    pub service: F,
    /// Process commands when the host rings the doorbell.
    pub automatic: bool,
}
impl Default for Firmware {
    fn default() -> Self {
        let mut fw = Self::new(Echo);
        fw.add(3, Kind::Queue, 8, 4, true);
        fw.add(7, Kind::Buffer, 1, 4, false);
        fw
    }
}
const INIT: usize = CONFIG.init as usize;
impl<F> Firmware<F> {
    /// Start with no channels.
    pub fn new(service: F) -> Self {
        Self::with_config(service, ModelConfig::default())
    }
    /// Start with a specified service schedule.
    pub fn with_config(service: F, cfg: ModelConfig) -> Self {
        let mut fw = Self {
            fault: None,
            presence: Presence::new(SRAM + CONFIG.bytes as usize),
            port: gs_mailbox_model::Model::new(gs_mailbox::Config::ACPM),
            sram: vec![0; CONFIG.bytes as usize / 4],
            heap: 0x1000,
            count: 0,
            service,
            automatic: cfg.automatic,
        };
        fw.set(INIT, IPC_CHANNELS, TABLE as u32);
        fw
    }
    /// Current service schedule.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        ModelConfig {
            automatic: self.automatic,
        }
    }
    /// Add or clear a producer fault.
    pub fn inject(&mut self, f: Option<Injection>) {
        self.fault = f;
    }
    /// Snapshot nonzero SRAM words at their combined MMIO offsets.
    ///
    /// Pass the result to [`hw::testing::PresetMmio`] and [`bind`] to
    /// type-check a control future with a `Sync` register window. The
    /// snapshot cannot advance a cursor or deliver a response.
    #[must_use]
    pub fn presets(&self) -> Vec<(usize, u32)> {
        self.sram
            .iter()
            .enumerate()
            .filter(|&(_, &value)| value != 0)
            .map(|(word, &value)| (SRAM + word * 4, value))
            .collect()
    }
    /// Read one SRAM field.
    #[must_use]
    pub fn get(&self, base: usize, r: Reg<u32>) -> u32 {
        self.sram[(base + r.offset) / 4]
    }
    /// Write one SRAM field.
    pub fn set(&mut self, base: usize, r: Reg<u32>, v: u32) {
        self.sram[(base + r.offset) / 4] = v;
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn log_regs(source: Source) -> (Reg<u32>, Reg<u32>, Reg<u32>, Reg<u32>) {
        match source {
            Source::Normal => (LOG_BUF_FRONT, LOG_BUF_REAR, LOG_DATA, LOG_ENTRY_LEN),
            Source::Preempt => (
                PREEMPT_LOG_BUF_FRONT,
                PREEMPT_LOG_BUF_REAR,
                PREEMPT_LOG_DATA,
                PREEMPT_LOG_ENTRY_LEN,
            ),
        }
    }
    /// Install a firmware trace ring. Both rings share an entry stride.
    pub fn add_log(&mut self, source: Source, count: u16, stride: u16) {
        assert!(count >= 2 && stride >= 16 && stride.is_multiple_of(4));
        let size = self.get(INIT, LOG_ENTRY_SIZE);
        assert!(size == 0 || size == u32::from(stride));
        let (front, rear, data, len) = Self::log_regs(source);
        assert_eq!(self.get(INIT, len), 0);
        let control = self.alloc(8);
        let payload = self.alloc(usize::from(count) * usize::from(stride));
        self.set(INIT, front, control);
        self.set(INIT, rear, control + 4);
        self.set(INIT, data, payload);
        self.set(INIT, len, u32::from(count));
        self.set(INIT, LOG_ENTRY_SIZE, u32::from(stride));
    }
    /// Publish a record, including the index wrap on the last slot.
    pub fn log(&mut self, source: Source, record: Record) {
        let (front, _, data, len) = Self::log_regs(source);
        let producer = self.get(INIT, front) as usize / 4;
        let index = self.sram[producer];
        let start = self.get(INIT, data) + index * self.get(INIT, LOG_ENTRY_SIZE);
        let at = start as usize / 4;
        self.sram[at..at + 4].copy_from_slice(&record.0);
        self.sram[producer] = (index + 1) % self.get(INIT, len);
    }
    fn alloc(&mut self, n: usize) -> u32 {
        let base = self.heap;
        self.heap += n;
        assert!(self.heap <= CONFIG.bytes as usize);
        base as u32
    }
    /// Add one firmware descriptor, addressed by a hardware ID.
    pub fn add(&mut self, id: u8, kind: Kind, depth: u16, words: u16, polling: bool) {
        assert!(id < 16 && self.count < 16 && words > 0 && depth > 0);
        let desc = TABLE + self.count * DESCRIPTOR as usize;
        self.count += 1;
        self.set(INIT, IPC_AP_MAX, self.count as u32);
        self.set(INIT, NUM_IPC_CHANNELS, self.count as u32);
        self.set(desc, ID, u32::from(id));
        self.set(desc, TYPE, if kind == Kind::Queue { 1 } else { 2 });
        self.set(desc, Q_LEN, u32::from(depth));
        self.set(desc, Q_ELEM_SIZE, u32::from(words) * 4);
        self.set(desc, AP_POLL, u32::from(polling));
        for r in [RX_REAR, RX_FRONT, TX_REAR, TX_FRONT] {
            let p = self.alloc(4);
            self.set(desc, r, p);
        }
        for r in [RX_BASE, TX_BASE] {
            let p = self.alloc(usize::from(depth) * usize::from(words) * 4);
            self.set(desc, r, p);
        }
    }
    fn find(&self, id: u8) -> Option<usize> {
        (0..self.count)
            .map(|i| TABLE + i * DESCRIPTOR as usize)
            .find(|&d| self.get(d, ID) == u32::from(id))
    }
    fn ptr(&self, desc: usize, r: Reg<u32>) -> usize {
        self.get(desc, r) as usize / 4
    }
    /// Receive an outgoing command manually, without replying.
    pub fn pop(&mut self, id: u8) -> Option<Vec<u32>> {
        let d = self.find(id)?;
        let tail = self.ptr(d, RX_REAR);
        let n = self.sram[tail];
        if n == self.sram[self.ptr(d, RX_FRONT)] {
            return None;
        }
        let len = self.get(d, Q_ELEM_SIZE) as usize / 4;
        let off = self.ptr(d, RX_BASE) + n as usize * len;
        self.sram[tail] = (n + 1) % self.get(d, Q_LEN);
        Some(self.sram[off..off + len].to_vec())
    }
    /// Deliver a firmware reply, unsolicited event or buffer update.
    pub fn post(&mut self, id: u8, words: &[u32]) -> bool {
        let Some(d) = self.find(id) else { return false };
        if words.len() != self.get(d, Q_ELEM_SIZE) as usize / 4 {
            return false;
        }
        let mut off = self.ptr(d, TX_BASE);
        if self.get(d, TYPE) == 1 {
            let head = self.ptr(d, TX_FRONT);
            let n = self.sram[head];
            let next = (n + 1) % self.get(d, Q_LEN);
            if next == self.sram[self.ptr(d, TX_REAR)] {
                return false;
            }
            off += n as usize * words.len();
            self.sram[head] = next;
        }
        self.sram[off..off + words.len()].copy_from_slice(words);
        self.port.raise(1 << id);
        true
    }
    /// Export a synthetic named data buffer through a plugin.
    pub fn export(&mut self, name: &[u8], data: &[u32]) {
        assert!(name.len() <= 12);
        self.set(INIT, PLUGINS, 0x800);
        self.set(INIT, NUM_PLUGINS, 1);
        self.set(0x800, PLUGIN_OPS, 0x900);
        self.set(0x900, BUILD_INFO, 1);
        let last = self.get(0x900, BUFFERS);
        let node = self.alloc(24);
        self.set(0x900, BUFFERS, node);
        self.set(node as usize, NEXT, last);
        let bytes = core::mem::size_of_val(data);
        let off = self.alloc(bytes);
        self.set(node as usize, SIZE, bytes as u32);
        self.set(node as usize, ADDRESS, off);
        let mut key = [0; 12];
        key[..name.len()].copy_from_slice(name);
        for (i, &w) in key.as_chunks::<4>().0.iter().enumerate() {
            self.set(node as usize, NAME.at(i, 4), u32::from_le_bytes(w));
        }
        self.sram[off as usize / 4..off as usize / 4 + data.len()].copy_from_slice(data);
    }
}
impl<F: Service> Firmware<F> {
    /// Service pending doorbells.
    pub fn progress(&mut self) {
        let mask = self.port.drain();
        for id in 0..16 {
            if mask & (1 << id) == 0 {
                continue;
            }
            if let Some(d) = self.find(id)
                && self.get(d, TYPE) == 2
            {
                let len = (self.get(d, Q_LEN).max(1) * self.get(d, Q_ELEM_SIZE) / 4) as usize;
                let start = self.ptr(d, RX_BASE);
                if start != 0 {
                    let local = self.sram[start..start + len].to_vec();
                    let start = self.ptr(d, TX_BASE);
                    self.service
                        .publish(id, &local, &mut self.sram[start..start + len]);
                }
                continue;
            }
            while let Some(mut words) = self.pop(id) {
                let tag = words[0] & 0x003f_0000;
                words[0] &= !0x003f_0000;
                if self.service.execute(id, &mut words) {
                    words[0] = (words[0] & !0x003f_0000) | tag;
                    assert!(self.post(id, &words));
                }
            }
        }
    }
}
impl<F: Service> DwordRegs for Firmware<F> {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        if o < SRAM {
            self.port.read_dword(cx, o)
        } else {
            let word = &mut self.sram[(o - SRAM) / 4];
            let v = *word;
            if let Some(Injection::Mutate { offset, remaining }) = &mut self.fault
                && *offset == o - SRAM
                && *remaining != 0
            {
                *remaining -= 1;
                *word = v.wrapping_add(1);
            }
            v
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if o < SRAM {
            self.port.write_dword(cx, o, v);
            if self.automatic && self.port.posted() != 0 {
                sim::catch_up(self, cx);
                self.progress();
                sim::catch_up(self, cx);
            }
        } else {
            self.sram[(o - SRAM) / 4] = v;
        }
    }
}
impl<F: Service> Device for Firmware<F> {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<hw::Instant> {
        if self.presence.is_present() {
            self.service.tick(cx.now())
        } else {
            None
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && (self.port.irq())
    }
}
