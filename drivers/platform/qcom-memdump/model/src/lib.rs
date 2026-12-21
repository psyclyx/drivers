//! IMEM plus a firmware reader for the host's shared crash tables.
#![forbid(unsafe_code)]
pub mod rtb;
use hw::{BusAddr, Kind};
use qcom_memdump::{
    Request,
    regs::{SIZE_HI, SIZE_LO, TABLE, WINDOW},
    wire,
};
use scm::memory::Region;
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};

/// Initial IMEM contents.
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// A table already owned by another publisher, or zero.
    pub pointer: u64,
    /// Previous length field.
    pub size: u64,
}
/// Registration or register fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Fail one bridge operation.
    Refuse(Kind),
    /// Ignore stores to the table pointer.
    IgnorePointer(bool),
    /// Ignore stores to the length field.
    IgnoreSize(bool),
    /// Replace the live table pointer.
    Replace(u64),
}

/// Record discovered through a table walk.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record {
    /// Firmware client ID.
    pub id: u32,
    /// NUL-terminated name.
    pub name: [u8; 32],
    /// Contained data extent.
    pub payload: Region,
}

/// A shared-memory provider and consumer of one publication.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    pointer: u64,
    size: u64,
    lease: Option<Region>,
    failure: Option<Kind>,
    ignore_size: bool,
    ignore_pointer: bool,
    valid: bool,
    records: Vec<Record>,
    requests: Vec<Request>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Create a private IMEM window.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(WINDOW),
            cfg,
            pointer: cfg.pointer,
            size: cfg.size,
            lease: None,
            failure: None,
            ignore_size: false,
            ignore_pointer: false,
            valid: true,
            records: Vec::new(),
            requests: Vec::new(),
        }
    }
    /// Original settings.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Simulate a refusal, a dropped write or a competing publisher.
    pub fn inject(&mut self, f: Injection) {
        match f {
            Injection::Refuse(k) => self.failure = Some(k),
            Injection::IgnoreSize(on) => self.ignore_size = on,
            Injection::IgnorePointer(on) => self.ignore_pointer = on,
            Injection::Replace(addr) => self.pointer = addr,
        }
    }
    /// Disconnect register access.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Reset both IMEM and the bridge.
    pub fn reset(&mut self) {
        self.pointer = 0;
        self.size = 0;
        self.lease = None;
    }
    /// Last publication read through the root pointer.
    pub fn records(&self) -> &[Record] {
        &self.records
    }
    /// Lease provider history.
    pub fn requests(&self) -> &[Request] {
        &self.requests
    }
    /// Current pointer and size, including a partly written publication.
    pub const fn window(&self) -> (u64, u64) {
        (self.pointer, self.size)
    }
    /// Current approved region.
    pub const fn lease(&self) -> Option<Region> {
        self.lease
    }
    /// Published data stayed in the authorized mapping and all leases
    /// outlived their publications.
    pub const fn valid(&self) -> bool {
        self.valid
    }
    /// Establish or retire one bridge grant.
    pub fn apply(&mut self, r: Request) -> Result<(), Kind> {
        self.requests.push(r);
        if let Some(k) = self.failure.take() {
            return Err(k);
        }
        if r.region.end().is_none() || self.lease.is_some_and(|v| v != r.region) {
            return Err(Kind::Invalid);
        }
        if r.share {
            self.lease = Some(r.region);
        } else {
            if self.pointer == r.region.base {
                self.valid = false;
                return Err(Kind::Device);
            }
            self.lease = None;
        }
        Ok(())
    }
    fn inspect(&mut self, cx: &Ctx) -> bool {
        self.records.clear();
        let Some(region) = self.lease else {
            return false;
        };
        if region.base != self.pointer
            || region.size != self.size
            || region.size < wire::FIRST as u64
        {
            return false;
        }
        let root = BusAddr(region.base);
        let apps = root.offset(wire::TABLE as u64);
        if cx.read_u32_le(root) != wire::VERSION
            || cx.read_u32_le(root.offset(4)) != 1
            || cx.read_u32_le(root.offset(8)) != wire::APPS
            || cx.read_u32_le(root.offset(44)) != wire::DIRECTORY
            || cx.read_u64_le(root.offset(48)) != apps.0
            || cx.read_u32_le(apps) != wire::VERSION
        {
            return false;
        }
        let count = cx.read_u32_le(apps.offset(4)) as usize;
        if count > wire::MAX_ENTRIES {
            return false;
        }
        let Some(end) = region.end() else {
            return false;
        };
        let mut addr = root.offset(wire::FIRST as u64);
        for i in 0..count {
            let entry = apps.offset(8 + (i * wire::ENTRY) as u64);
            if cx.read_u32_le(entry.offset(36)) != wire::DATA
                || cx.read_u64_le(entry.offset(40)) != addr.0
                || addr
                    .0
                    .checked_add(wire::HEADER as u64)
                    .is_none_or(|n| n > end)
            {
                return false;
            }
            let mut name = [0; wire::NAME];
            cx.read(addr.offset(8), &mut name);
            let payload = Region {
                base: cx.read_u64_le(addr.offset(40)),
                size: cx.read_u64_le(addr.offset(48)),
            };
            let Some(next) = payload.end() else {
                return false;
            };
            if !name.contains(&0) || payload.base != addr.0 + wire::HEADER as u64 || next > end {
                return false;
            }
            self.records.push(Record {
                id: cx.read_u32_le(entry),
                name,
                payload,
            });
            addr = BusAddr(next);
        }
        end - addr.0 < wire::PAGE as u64
    }
    /// Simulate firmware storing a result in a registered output slot.
    pub fn capture(&self, cx: &mut Ctx, index: usize, bytes: &[u8]) -> bool {
        if !self.valid
            || self
                .lease
                .is_none_or(|l| l.base != self.pointer || l.size != self.size)
        {
            return false;
        }
        let Some(record) = self.records.get(index) else {
            return false;
        };
        if bytes.len() as u64 > record.payload.size {
            return false;
        }
        cx.write(BusAddr(record.payload.base), bytes);
        true
    }
}
/// Bridge provider for tests without a separate SCM service.
pub fn provider(s: &Sim<Model>) -> impl AsyncFnMut(Request) -> Result<(), Kind> + '_ {
    async move |r| s.with_device(|d, _| d.apply(r))
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if o == SIZE_LO.offset {
            self.size as u32
        } else if o == SIZE_HI.offset {
            (self.size >> 32) as u32
        } else if o == TABLE.offset {
            self.pointer as u32
        } else if o == TABLE.offset + 4 {
            (self.pointer >> 32) as u32
        } else {
            0
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if o == SIZE_LO.offset && !self.ignore_size {
            self.size = (self.size & !0xffff_ffff) | u64::from(v);
        }
        if o == SIZE_HI.offset && !self.ignore_size {
            self.size = (self.size & 0xffff_ffff) | (u64::from(v) << 32);
        }
        if o == TABLE.offset && !self.ignore_pointer {
            self.pointer = (self.pointer & !0xffff_ffff) | u64::from(v);
        }
        if o == TABLE.offset + 4 && !self.ignore_pointer {
            self.pointer = (self.pointer & 0xffff_ffff) | (u64::from(v) << 32);
            if self.pointer != 0 && !self.inspect(cx) {
                self.valid = false;
            }
        }
    }
}
impl Device for Model {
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
    fn irq_asserted(&self) -> bool {
        false
    }
}
