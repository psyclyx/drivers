//! Two-processor signaling fixture.
use crate::{Model, Peer, firmware};
use qcom_ipcc::{Config as Protocol, Controller as Ipcc, Route};
use qcom_smem::{Config as MemoryConfig, Controller as Smem, Target};
use qcom_smp2p::{Config, Controller, Edges, Entry, Name};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

/// Synthetic IPCC route.
pub const ROUTE: Route = Route::new(3, 2);
/// Synthetic SMEM allocation size.
pub const LEN: usize = 16384;
/// Short, bounded negotiation timeouts for this fixture.
pub const fn fast() -> Config {
    let mut cfg = Config::new(0, 2, 40, 41);
    cfg.timeouts.peer = hw::Bound::new(hw::time::ms(5), hw::time::ms(1));
    cfg
}
/// Application endpoint, including shared memory and doorbell.
pub struct World {
    /// Simulator, including the remote device.
    pub s: Sim<Model>,
    /// Shared allocation and metadata lock.
    pub mem: Smem<SimMmio<Model>, SimDma<Model>>,
    /// Host interrupt dispatcher.
    pub ipc: Ipcc<SimMmio<Model>>,
    /// One transport with its first watch at index zero.
    pub c: Controller<SimMmio<Model>>,
}
impl World {
    /// Publish caller-selected application outputs and watch one remote
    /// word. The caller later creates a peer and supplies its values.
    pub fn new(cfg: crate::ModelConfig, name: Name, edges: Edges, entries: &[Entry]) -> Self {
        let s = Sim::new(Model::new(cfg), DMA_BASE);
        let mut mem = Smem::new(s.mmio(), s.alloc(LEN, 4096), MemoryConfig::APPS).unwrap();
        s.with_bus(|b| firmware::partitioned(b.region_mut(DMA_BASE), &[2], 1024));
        s.run(mem.start(&s)).unwrap();
        let mut ipc = Ipcc::new(s.mmio(), Protocol::MPROC).unwrap();
        ipc.start(&s).unwrap();
        ipc.enable(ROUTE, true).unwrap();
        let mut c = Controller::new(ipc.doorbell(ROUTE).unwrap(), fast()).unwrap();
        c.watch(name, edges).unwrap();
        s.run(c.start(&s, &mut mem, entries)).unwrap();
        Self { s, mem, ipc, c }
    }
    /// Allocate the remote-owned table in the shared partition.
    pub fn peer(&mut self) -> Peer {
        let item = self
            .s
            .run(
                self.mem
                    .ensure(&self.s, Target::Remote(2), 40, qcom_smp2p::wire::SIZE),
            )
            .unwrap();
        Peer::new(item, 2, 0)
    }
    /// Publish the peer's state and consume the resulting IPCC IRQ.
    pub fn signal(&mut self, p: &Peer) {
        self.s.with_device(|m, cx| {
            p.publish(cx.bus());
            m.raise(ROUTE);
        });
        assert!(self.s.irq_asserted());
        assert_eq!(self.ipc.irq_handle().unwrap().take_irq(), Ok(Some(ROUTE)));
        assert!(!self.s.irq_asserted());
    }
}
