//! Shared memory with a modem partition.
use hw::time::ms;
use qcom_smem::{Config, Controller as Smem};
use qcom_smem_mailbox::Mailbox;
use qcom_smem_mailbox_model::{Client, Model, Peer, firmware};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
pub(crate) const LEN: usize = 16384;
/// Client zero is the one the WLAN driver uses.
pub(crate) const CLIENTS: [Client; 2] = [
    Client {
        id: 0,
        read: 64,
        write: 64,
    },
    Client {
        id: 5,
        read: 128,
        write: 32,
    },
];
pub(crate) struct World {
    pub(crate) s: Sim<Model>,
    pub(crate) mem: Smem<SimMmio<Model>, SimDma<Model>>,
    partition: usize,
}
impl World {
    pub(crate) fn new() -> Self {
        let s = Sim::new(Model::default(), DMA_BASE);
        let mut mem = Smem::new(s.mmio(), s.alloc(LEN, 4096), Config::APPS).unwrap();
        let parts = s.with_bus(|b| firmware::partitioned(b.region_mut(DMA_BASE), &[1], 1024));
        s.run_within(ms(100), mem.start(&s)).unwrap().unwrap();
        Self {
            s,
            mem,
            partition: parts[1],
        }
    }
    pub(crate) fn boot(&self, clients: &[Client]) -> Peer {
        self.s
            .with_bus(|b| Peer::boot(b, DMA_BASE, self.partition, clients))
    }
    pub(crate) fn attach(&mut self) -> qcom_smem_mailbox::Result<Option<Mailbox>> {
        self.s
            .run_within(ms(100), Mailbox::attach(&self.s, &mut self.mem))
            .unwrap()
    }
}
/// A ready channel pair.
pub(crate) fn ready() -> (World, Peer, Mailbox) {
    let mut w = World::new();
    let peer = w.boot(&CLIENTS);
    let mut m = w.attach().unwrap().unwrap();
    m.open(0).unwrap();
    m.open(5).unwrap();
    (w, peer, m)
}
