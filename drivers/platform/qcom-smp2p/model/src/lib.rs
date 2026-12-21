//! SMP2P peer coupled to the TCSR and IPCC models.
//!
//! In this fixture the model routes offset zero to a single TCSR register.
//! The IPCC window starts at 0x08. Real mappings are supplied separately.
#![forbid(unsafe_code)]
pub mod fixture;
pub mod smq;
use qcom_ipcc::Route;
use qcom_smem::Item;
pub use qcom_smem_model::firmware;
use sim::{Bus, Ctx, Device, Width};
/// Independent transport reset settings.
#[derive(Clone, Copy, Debug, Default)]
pub struct ModelConfig {
    /// Hardware mutex handoff.
    pub lock: qcom_smem_model::ModelConfig,
    /// Signal controller configuration.
    pub ipcc: qcom_ipcc_model::ModelConfig,
}
/// Fail either transport without changing the other one.
#[derive(Clone, Copy, Debug)]
pub enum Fault {
    /// Inject a hardware lock race or loss.
    Lock(qcom_smem_model::Fault),
    /// Override or restore the IPCC interface.
    Signal(Option<qcom_ipcc_model::Fault>),
}
/// Coherent simulated registers for the two transports.
#[derive(Default)]
pub struct Model {
    /// Metadata mutex.
    pub lock: qcom_smem_model::Model,
    /// Interrupt routing and outbound log.
    pub ipcc: qcom_ipcc_model::Model,
}
impl Model {
    /// Configure both transports, which each own a separate `sim::Presence`.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            lock: qcom_smem_model::Model::new(cfg.lock),
            ipcc: qcom_ipcc_model::Model::new(cfg.ipcc),
        }
    }
    /// Original hardware reset configuration.
    pub const fn config(&self) -> ModelConfig {
        ModelConfig {
            lock: self.lock.config(),
            ipcc: self.ipcc.config(),
        }
    }
    /// Inject a fault at the specified transport.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Lock(f) => self.lock.inject(f),
            Fault::Signal(f) => self.ipcc.inject(f),
        }
    }
    /// Remove both register windows.
    pub fn vanish(&mut self) {
        self.lock.vanish();
        self.ipcc.vanish();
    }
    /// Post an interrupt from the remote side.
    pub fn raise(&mut self, route: Route) {
        self.ipcc.raise(route);
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        if o == 0 {
            self.lock.mmio_read(cx, o, w)
        } else {
            self.ipcc.mmio_read(cx, o, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if o == 0 {
            self.lock.mmio_write(cx, o, w, v);
        } else {
            self.ipcc.mmio_write(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.ipcc.irq_asserted()
    }
}
/// A remote processor owns the peer-to-host table.
pub struct Peer {
    /// Remote-owned item.
    pub item: Item,
    /// Remote processor ID.
    pub local: u16,
    /// Application processor ID.
    pub remote: u16,
    /// Advertised ABI version.
    pub version: u8,
    /// Remote features.
    pub features: u32,
    /// Restart flags.
    pub flags: u32,
    /// Remote name table in publication order.
    pub entries: Vec<(String, u32)>,
}
impl Peer {
    /// Construct a v1 peer advertising SSR support.
    pub fn new(item: Item, local: u16, remote: u16) -> Self {
        Self {
            item,
            local,
            remote,
            version: 1,
            features: 1,
            flags: 0,
            entries: vec![],
        }
    }
    /// Update or append an entry.
    pub fn set(&mut self, name: &str, level: u32) {
        if let Some((_, value)) = self.entries.iter_mut().find(|(key, _)| key == name) {
            *value = level;
        } else {
            assert!(name.len() < 16 && self.entries.len() < qcom_smp2p::wire::MAX);
            self.entries.push((name.to_owned(), level));
        }
    }
    /// Publish in the device-visible bus.
    pub fn publish(&self, b: &mut Bus) {
        let mut table = [0; qcom_smp2p::wire::SIZE];
        assert!(self.item.len() >= table.len());
        table[..4].copy_from_slice(b"$SMP");
        table[4..8]
            .copy_from_slice(&((self.features << 8) | u32::from(self.version)).to_le_bytes());
        table[8..10].copy_from_slice(&self.local.to_le_bytes());
        table[10..12].copy_from_slice(&self.remote.to_le_bytes());
        table[12] = 16;
        table[14] = self.entries.len() as u8;
        table[16..20].copy_from_slice(&self.flags.to_le_bytes());
        for (i, (name, val)) in self.entries.iter().enumerate() {
            let base = 20 + i * 20;
            table[base..base + name.len()].copy_from_slice(name.as_bytes());
            table[base + 16..base + 20].copy_from_slice(&val.to_le_bytes());
        }
        b.write(self.item.bus_addr(), &table);
    }
    /// Read back one word from an output table.
    pub fn output(b: &Bus, item: Item, index: u8) -> u32 {
        assert!(index < 16);
        b.read_u32_le(item.bus_addr().offset(36 + u64::from(index) * 20))
    }
    /// Check the application's negotiated feature and restart bits.
    pub fn status(b: &Bus, item: Item) -> (u32, u32) {
        (
            b.read_u32_le(item.bus_addr().offset(4)) >> 8,
            b.read_u32_le(item.bus_addr().offset(16)),
        )
    }
}
