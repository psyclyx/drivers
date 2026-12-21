//! DBGC channel allocator and mailbox peer with injectable service handlers.
#![forbid(unsafe_code)]
pub mod snapshot;
use core::time::Duration;
use exynos_dbgc::{
    Config, Half, Plugin,
    plugins::{ELD, S2D},
    wire::{
        BOOT_DBGC, BYTES, CH_CLEAR, CH_INIT, CH_RELEASE, COUNT, FRAMEWORK, IS_ATTACHED,
        KERNEL_BOOT, MANUAL, OK, ONE_WAY, RESPONSE, RET_ERR, SR,
    },
};
use gs_mailbox::{Config as Port, regs::INTGR};
use gs_mailbox_model::{Model as Doorbells, ModelConfig as MailConfig};
use hw::Instant;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Standard simulation layout.
pub const CONFIG: Config = Config::new(BYTES, Half::Low);
/// Plugin handler. Firmware sees only the service portion of word zero.
pub trait Service {
    /// Return true for successful handling and replace the payload in place.
    fn execute(&mut self, cx: &mut Ctx, plugin: Plugin, words: &mut [u32]) -> bool;
}
/// Firmware configuration.
#[derive(Clone, Debug)]
pub struct ModelConfig {
    /// Receive bank.
    pub half: Half,
    /// Installed services.
    pub plugins: Vec<Plugin>,
    /// Time from submission to delivery.
    pub latency: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            half: Half::Low,
            plugins: vec![ELD, S2D],
            latency: Duration::ZERO,
        }
    }
}
/// Failure applied to the next command, or next allocation for Assignment.
#[derive(Clone, Copy, Debug)]
pub enum Injection {
    /// Never consume the command.
    Stall,
    /// Consume the command without a reply.
    Drop,
    /// Reject without invoking the service.
    Reject,
    /// Send an invalid reply command.
    Corrupt,
    /// Return the specified length, shared index and channel.
    Assignment([u32; 3]),
    /// Override response latency.
    Delay(Duration),
}
/// Recorded outbound transaction.
#[derive(Clone, Debug)]
pub struct Record {
    /// Doorbell.
    pub id: u8,
    /// Request including all transport flags.
    pub frame: Vec<u32>,
}
#[derive(Clone, Copy)]
struct Alloc {
    plugin: Plugin,
    start: usize,
}
impl Alloc {
    fn range(self) -> core::ops::Range<usize> {
        self.start..self.start + usize::from(self.plugin.words)
    }
}
const CONTROL: Alloc = Alloc {
    plugin: Plugin {
        name: *b"FRM\0",
        words: 4,
    },
    start: FRAMEWORK as usize,
};
struct Work {
    due: Instant,
    request: Record,
    inject: Option<Injection>,
}
/// AP debug register sample and firmware-side timer destination.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Sjtag {
    /// Hardware status, including possible error bits.
    pub status: u32,
    /// Debug timer ticks.
    pub ticks: u32,
    /// Timer word at the start of the snapshot exchange area.
    pub timer: hw::BusAddr,
}
/// Debug core sharing interrupt registers with the AP.
pub struct Firmware<F = Plugins> {
    presence: Presence,
    cfg: ModelConfig,
    doorbells: Doorbells,
    words: Vec<u32>,
    channels: [Option<Alloc>; COUNT],
    jobs: Vec<Work>,
    injection: Option<Injection>,
    /// Recorded requests in publication order.
    pub requests: Vec<Record>,
    /// Plugin-specific implementation.
    pub service: F,
    /// Optional AP debug telemetry service.
    pub sjtag: Option<Sjtag>,
}
impl Default for Firmware {
    fn default() -> Self {
        Self::new(ModelConfig::default(), Plugins::default())
    }
}
impl<F> Firmware<F> {
    /// Create the control channel and the requested plugin directory.
    pub fn new(cfg: ModelConfig, service: F) -> Self {
        let mut channels = [None; COUNT];
        channels[0] = Some(CONTROL);
        let doorbells = Doorbells::with_config(MailConfig {
            port: Port::DBGC,
            half: cfg.half,
            echo: false,
        });
        Self {
            presence: Presence::new(BYTES),
            cfg,
            doorbells,
            words: vec![0; (BYTES - SR.offset) / 4],
            channels,
            jobs: vec![],
            injection: None,
            requests: vec![],
            service,
            sjtag: None,
        }
    }
    /// Active parameters.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Inject one failure.
    pub fn inject(&mut self, i: Injection) {
        self.injection = Some(i);
    }
    /// Remove this endpoint.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Emulate a hardware reset with a fresh framework channel.
    pub fn reset(&mut self) {
        self.channels[1..].fill(None);
        self.words.fill(0);
        self.jobs.clear();
        self.doorbells = Doorbells::with_config(MailConfig {
            port: Port::DBGC,
            half: self.cfg.half,
            echo: false,
        });
        self.injection = None;
    }
    /// Assert one unsolicited notification, including its command word.
    pub fn notify(&mut self, id: u8, words: &[u32]) {
        let ch = self.channels[usize::from(id)].unwrap();
        self.words[ch.range()].copy_from_slice(words);
        self.words[ch.start] |= ONE_WAY;
        self.doorbells.raise(1 << id);
    }
    /// Assert the boot notification.
    pub fn boot(&mut self) {
        self.notify(0, &[u32::from(BOOT_DBGC), 0, 0, 0]);
    }
    /// Count assigned plugin channels.
    #[must_use]
    pub fn assigned(&self) -> usize {
        self.channels[1..].iter().flatten().count()
    }
    fn request(&mut self, cx: &mut Ctx, id: u8) {
        let ch = self.channels[usize::from(id)].expect("posting to unallocated service");
        let request = Record {
            id,
            frame: self.words[ch.range()].to_vec(),
        };
        let mut inject = self.injection.take();
        if matches!(inject, Some(Injection::Assignment(_)))
            && (id != 0 || request.frame[0] as u16 != CH_INIT)
        {
            self.injection = inject.take();
        }
        self.requests.push(request.clone());
        if matches!(inject, Some(Injection::Stall)) {
            return;
        }
        let duration = if let Some(Injection::Delay(delay)) = inject {
            delay
        } else {
            self.cfg.latency
        };
        self.jobs.push(Work {
            due: cx.now().saturating_add(duration),
            request,
            inject,
        });
    }
    fn framework(
        &mut self,
        cx: &mut Ctx,
        header: u32,
        data: &mut [u32],
        inject: Option<Injection>,
    ) -> bool {
        match data[0] as u16 {
            0xcd06 | 0xcd07 => {
                let Some(sample) = self.sjtag else {
                    return false;
                };
                if header >> 16 != 0x1020 || data[1..] != [0; 3] {
                    return false;
                }
                if data[0] == 0xcd07 && sample.status & 0x7000_0000 == 0 {
                    cx.write_u32_le(sample.timer, sample.ticks);
                }
                data[1] = sample.status;
            }
            CH_CLEAR => self.channels[1..].fill(None),
            KERNEL_BOOT => {}
            IS_ATTACHED => {
                return self
                    .cfg
                    .plugins
                    .iter()
                    .any(|p| p.name == data[1].to_le_bytes());
            }
            CH_INIT => {
                if let Some(Injection::Assignment(v)) = inject {
                    data[1..].copy_from_slice(&v);
                    return true;
                }
                let Some(&plugin) = self.cfg.plugins.iter().find(|p| {
                    p.name == data[2].to_le_bytes() && u32::from(p.words) == data[1] && p.valid()
                }) else {
                    return false;
                };
                let Some(id) = self.channels.iter().position(Option::is_none) else {
                    return false;
                };
                // First-fit allocation can reuse holes after a release.
                let start = (CONTROL.range().end..=self.words.len() - usize::from(plugin.words))
                    .find(|&start| {
                        self.channels.iter().flatten().all(|a| {
                            a.range().end <= start || a.start >= start + usize::from(plugin.words)
                        })
                    });
                let Some(start) = start else {
                    return false;
                };
                self.channels[id] = Some(Alloc { plugin, start });
                data[2] = start as u32;
                data[3] = id as u32;
            }
            CH_RELEASE => {
                let id = data[1] as usize;
                if id == 0 || id >= COUNT || self.channels[id].take().is_none() {
                    return false;
                }
            }
            _ => return false,
        }
        true
    }
}
impl<F: Service> Firmware<F> {
    fn respond(&mut self, cx: &mut Ctx, work: Work) {
        let Record { id, mut frame } = work.request;
        let bit = 1 << id;
        assert_eq!(self.doorbells.consume(bit), bit);
        if matches!(work.inject, Some(Injection::Drop)) {
            return;
        }
        let ch = self.channels[usize::from(id)].unwrap();
        let header = frame[0];
        frame[0] &= 0xffff;
        let ok = if matches!(work.inject, Some(Injection::Reject)) {
            false
        } else if id == 0 {
            self.framework(cx, header, &mut frame, work.inject)
        } else {
            self.service.execute(cx, ch.plugin, &mut frame)
        };
        if header & ONE_WAY != 0 || id == 0 && header as u16 == CH_CLEAR {
            return;
        }
        if matches!(work.inject, Some(Injection::Corrupt)) {
            frame[0] ^= 1;
        }
        frame[0] |= RESPONSE | if ok { OK } else { RET_ERR };
        self.words[ch.range()].copy_from_slice(&frame);
        if header & MANUAL == 0 {
            self.doorbells.raise(bit);
        }
    }
}
impl<F: Service> DwordRegs for Firmware<F> {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        if o >= SR.offset {
            self.words[(o - SR.offset) / 4]
        } else {
            self.doorbells.read_dword(cx, o)
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if o >= SR.offset {
            self.words[(o - SR.offset) / 4] = v;
            return;
        }
        self.doorbells.write_dword(cx, o, v);
        if o == INTGR.offset {
            for id in 0..COUNT as u8 {
                if v & (1 << id) != 0 {
                    self.request(cx, id);
                }
            }
        }
    }
}
impl<F: Service> Device for Firmware<F> {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        sim::catch_up(self, cx);
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        sim::catch_up(self, cx);
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
            sim::catch_up(self, cx);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.doorbells.irq()
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        while let Some(i) = self.jobs.iter().position(|job| job.due <= cx.now()) {
            let work = self.jobs.remove(i);
            self.respond(cx, work);
        }
        self.jobs.iter().map(|job| job.due).min()
    }
}
mod plugins;
pub use plugins::Plugins;
