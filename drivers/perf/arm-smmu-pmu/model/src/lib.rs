//! The counters and statistics of one SMMU, and the secure monitor that
//! writes the switch of the statistics.
#![forbid(unsafe_code)]
use arm_smmu_pmu::{Layout, Stat};
use hw::{Hal, Kind};
use scm::{Mode, Reply, Request, Scm};
use sim::{Ctx, Device, Presence, Sim, Width};

/// Physical address of the first window.
pub const BASE: u64 = 0x1500_2000;
/// Where the second window starts, counted from the first.
pub const SECOND: usize = 0x5000;

/// One counter.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counter {
    /// Current value.
    pub value: u64,
    /// Selected event.
    pub event: u32,
}
/// Both windows.
pub struct Model {
    presence: Presence,
    /// Configuration register.
    pub config: u32,
    /// Implemented events.
    pub events: u32,
    /// All counters.
    pub counters: [Counter; 32],
    /// Control and stream match of each group.
    pub groups: [(u32, u32); 32],
    /// Enabled counters.
    pub enabled: u32,
    /// Enabled interrupts.
    pub interrupts: u32,
    /// Counters that overflowed.
    pub overflow: u32,
    /// The unit runs.
    pub on: bool,
    /// Registers of the statistics.
    pub stats: [u32; 21],
    /// Control of the statistics.
    pub control: u32,
    /// Context bank selection of the statistics.
    pub banks: u32,
}
impl Model {
    /// `counters` in `groups` with `bits` each. Nothing is off after reset
    /// that the driver would have to turn off itself.
    pub const fn new(counters: u32, groups: u32, bits: u32) -> Self {
        Self {
            presence: Presence::new(0x6000),
            config: (counters - 1) | ((bits - 1) << 8) | ((groups - 1) << 24),
            events: 0x0007_0703,
            counters: [Counter { value: 0, event: 0 }; 32],
            groups: [(1 << 11, 0); 32],
            enabled: u32::MAX,
            interrupts: u32::MAX,
            overflow: 1,
            on: true,
            stats: [1000; 21],
            control: 2,
            banks: 0x3_0000,
        }
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Turn the power off and on.
    pub fn power_loss(&mut self) {
        let layout = self.layout();
        let bits = u32::from(layout.top) + 1;
        let new = Self::new(u32::from(layout.counters), u32::from(layout.groups), bits);
        *self = new;
    }
    /// Decoded configuration.
    pub fn layout(&self) -> Layout {
        Layout::parse(self.config).unwrap()
    }
    /// An event happens `n` times in a group for a stream.
    pub fn count(&mut self, group: usize, event: u16, stream: u32, n: u64) {
        let layout = self.layout();
        let (control, matching) = self.groups[group];
        if !self.on || control >> 11 & 1 == 0 {
            return;
        }
        if control >> 8 & 3 == 1 && matching != stream {
            return;
        }
        let per = usize::from(layout.per_group());
        for i in group * per..(group + 1) * per {
            let c = &mut self.counters[i];
            if self.enabled >> i & 1 != 0 && c.event == u32::from(event) {
                let sum = u128::from(c.value) + u128::from(n);
                if sum > u128::from(layout.mask()) {
                    self.overflow |= 1 << i;
                }
                c.value = sum as u64 & layout.mask();
            }
        }
    }
    /// A statistic goes up by `n`, if the statistics are on.
    pub fn count_stat(&mut self, stat: Stat, n: u32) {
        if (self.control, self.banks) == (0, 0) {
            let r = &mut self.stats[stat.index()];
            *r = r.wrapping_add(n);
        }
    }
    fn secure(&mut self, address: u64, value: u32) {
        match address - BASE {
            0x584 => self.control = value,
            0x690 => self.banks = value,
            o => panic!("secure write to {o:#x}"),
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, _: &mut Ctx, o: usize, w: Width) -> u64 {
        if let Some(v) = self.presence.guard(o, w) {
            return v;
        }
        let i = o % 0x80 / 4;
        match o {
            0x1000..0x1100 if w == Width::W64 => self.counters[(o - 0x1000) / 8].value,
            0x1000..0x1080 => self.counters[i].value,
            0x1cc0 => u64::from(self.overflow),
            0x1e00 => u64::from(self.config),
            0x1e20 => u64::from(self.events),
            _ if o >= SECOND + 0x588 => u64::from(self.stats[(o - SECOND - 0x588) / 4]),
            _ => panic!("read of {o:#x}"),
        }
    }
    fn mmio_write(&mut self, _: &mut Ctx, o: usize, w: Width, v: u64) {
        if !self.presence.accepts(o, w) {
            return;
        }
        let (i, bits) = (o % 0x80 / 4, v as u32);
        match o {
            0x1000..0x1100 if w == Width::W64 => {
                self.counters[(o - 0x1000) / 8].value = v & self.layout().mask();
            }
            0x1000..0x1080 => self.counters[i].value = v,
            0x1400..0x1480 => self.counters[i].event = bits,
            0x1800..0x1880 => self.groups[i].0 = bits,
            0x1a00..0x1a80 => self.groups[i].1 = bits,
            0x1c00 => self.enabled |= bits,
            0x1c20 => self.enabled &= !bits,
            0x1c40 => self.interrupts |= bits,
            0x1c60 => self.interrupts &= !bits,
            0x1c80 => self.overflow &= !bits,
            0x1e04 => self.on = bits & 1 != 0,
            _ => panic!("write of {o:#x}"),
        }
    }
    fn irq_asserted(&self) -> bool {
        self.overflow & self.interrupts & self.layout().present() != 0
    }
}
/// The secure monitor.
pub struct Monitor<'a> {
    host: &'a Sim<Model>,
    /// Accepted writes.
    pub writes: Vec<(u64, u32)>,
    /// Calls so far.
    pub calls: usize,
    /// Fail this call. The flag says whether it takes effect anyway.
    pub fail: Option<(usize, Kind, bool)>,
    /// Never answer this call, but do it.
    pub hang: Option<usize>,
}
impl<'a> Monitor<'a> {
    /// A monitor that allows both writes.
    pub const fn new(host: &'a Sim<Model>) -> Self {
        Self {
            host,
            writes: Vec::new(),
            calls: 0,
            fail: None,
            hang: None,
        }
    }
}
impl Scm for Monitor<'_> {
    type Error = Kind;
    async fn call<H: Hal + ?Sized>(&mut self, _: &H, r: &Request) -> Result<Reply, Kind> {
        let n = self.calls;
        self.calls += 1;
        assert_eq!(
            (r.command, r.mode, r.arginfo()),
            (scm::service::IO_WRITE, Mode::Fast, 2)
        );
        let failure = self.fail.filter(|f| f.0 == n);
        if let Some((_, kind, false)) = failure {
            return Err(kind);
        }
        let (address, value) = (r.words()[0], r.words()[1] as u32);
        self.host.with_device(|m, _| m.secure(address, value));
        self.writes.push((address - BASE, value));
        if self.hang == Some(n) {
            core::future::pending::<()>().await;
        }
        failure.map_or(Ok(Reply([0; 3])), |f| Err(f.1))
    }
}
