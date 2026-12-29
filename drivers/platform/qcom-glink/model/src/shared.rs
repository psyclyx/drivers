//! A simulated edge for testing GLINK service clients. Uses synthetic
//! host, route and item IDs and independently supplied FIFO sizes.
use super::{Message, Model, ModelConfig, RPM_BASE, SPSS_BASE, firmware};
use hw::Window;
use qcom_glink::{Channel, Config, Controller, Event, Rpm};
use qcom_ipcc::{Config as Protocol, Controller as Ipcc, Doorbell, Route};
use qcom_smem::{Config as SmemConfig, Controller as Smem, Item, Target};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
/// Fixture SMEM host.
pub const TARGET: Target = Target::Remote(2);
/// Fixture SMEM host of the secure processor.
pub const SPSS_TARGET: Target = Target::Remote(8);
/// Fixture mailbox route.
pub const ROUTE: Route = Route::new(3, 0);
/// Host and device resources on one simulated edge.
pub struct Shared {
    /// Simulation executor.
    pub s: Sim<Model>,
    /// Real SMEM allocator.
    pub memory: Smem<SimMmio<Model>, SimDma<Model>>,
    /// Interrupt controller.
    pub ipcc: Ipcc<SimMmio<Model>>,
    /// Shared descriptors.
    pub desc: Item,
    /// Outgoing FIFO.
    pub tx: Item,
    /// Incoming FIFO.
    pub rx: Item,
    cfg: Config,
}
impl Shared {
    /// Prepare resources before the host starts the protocol.
    pub fn new(cfg: ModelConfig, link: Config) -> Self {
        let len = (16384 + link.fifo * 4).next_multiple_of(4096);
        Self::build(cfg, link, len, &[2])
    }
    /// The same with room for a secure processor at [`SPSS_TARGET`]. Start
    /// it with [`Self::begin_spss`].
    pub fn with_spss(cfg: ModelConfig, link: Config) -> Self {
        Self::build(cfg, link, 0x1_0000, &[2, 8])
    }
    fn build(cfg: ModelConfig, link: Config, len: usize, hosts: &[u16]) -> Self {
        let s = Sim::new(Model::new(cfg), DMA_BASE);
        let mut memory = Smem::new(s.mmio(), s.alloc(len, 4096), SmemConfig::APPS).unwrap();
        s.with_bus(|bus| firmware::partitioned(bus.region_mut(DMA_BASE), hosts, 512));
        s.run(memory.start(&s)).unwrap();
        let mut ipcc = Ipcc::new(s.mmio(), Protocol::MPROC).unwrap();
        ipcc.start(&s).unwrap();
        ipcc.enable(ROUTE, true).unwrap();
        let desc = s.run(memory.ensure(&s, TARGET, 478, 32)).unwrap();
        let tx = s.run(memory.ensure(&s, TARGET, 479, link.fifo)).unwrap();
        let rx = s.run(memory.ensure(&s, TARGET, 480, link.fifo)).unwrap();
        s.with_device(|m, _| m.bind_smem(DMA_BASE, desc, tx, rx));
        Self {
            s,
            memory,
            ipcc,
            desc,
            tx,
            rx,
            cfg: link,
        }
    }
    /// IPCC transmitter.
    pub fn bell(&self) -> Doorbell<SimMmio<Model>> {
        self.ipcc.doorbell(ROUTE).unwrap()
    }
    /// Publish the version and locate both FIFOs.
    pub fn begin<'a, const R: usize>(
        &mut self,
        channels: &'a mut [Channel<'a, R>],
    ) -> Controller<'a, SimMmio<Model>, R> {
        let mut c = Controller::new(self.bell(), self.cfg, channels).unwrap();
        self.s
            .run(c.start_smem(&self.s, &mut self.memory, TARGET))
            .unwrap();
        self.s.run(c.wait_fifo(&self.s, &mut self.memory)).unwrap();
        c
    }
    /// Start as with a secure processor. It finds its FIFOs through its
    /// location registers, not through [`Self::tx`] and [`Self::rx`].
    pub fn begin_spss<'a, const R: usize>(
        &mut self,
        channels: &'a mut [Channel<'a, R>],
    ) -> Controller<'a, SimMmio<Model>, R> {
        let mut c = Controller::new(self.bell(), self.cfg, channels).unwrap();
        let at = Window::new(self.s.mmio(), SPSS_BASE);
        self.s
            .run(c.start_spss(&self.s, &mut self.memory, SPSS_TARGET, &at))
            .unwrap();
        c
    }
    /// Open a channel and finish exchanging initial buffers.
    pub fn connect<const R: usize>(
        &mut self,
        c: &mut Controller<'_, SimMmio<Model>, R>,
        index: usize,
    ) {
        self.s
            .run(c.connect(&self.s, self.memory.memory().unwrap(), index))
            .unwrap();
        self.drain(c);
    }
    /// Run to idle, detecting stuck exchanges.
    pub fn drain<const R: usize>(&mut self, c: &mut Controller<'_, SimMmio<Model>, R>) {
        for _ in 0..1024 {
            if c.pump(&self.s, self.memory.memory().unwrap()).unwrap() == Event::Idle {
                return;
            }
        }
        panic!("dispatcher did not go idle");
    }
    /// Enqueue an explicit remote event or response.
    pub fn post(&self, message: &Message) {
        self.s.with_device(|m, cx| m.post(cx, message));
    }
    /// Rebind the peer to a separate RPM aperture.
    pub fn rpm(&self, capacity: usize) -> Rpm<Window<SimMmio<Model>>> {
        let len = self.s.with_device(|m, _| m.bind_rpm(capacity));
        Rpm::new(Window::new(self.s.mmio(), RPM_BASE), len).unwrap()
    }
}
