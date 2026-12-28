//! An ITS brought up over any register block.
#![allow(dead_code, unreachable_pub)]
use gic_its::{Config, Device, Event, Its, Lpis, Place, Properties, Result};
use gic_its_model::{ItsModel, PHYS, Parts, RD_BASE, RD_STRIDE};
use hw::time::s;
use hw::{Mmio, Window};
use sim::{DMA_BASE, Sim, SimDma};

pub type S = Sim<ItsModel>;
pub type Buf = SimDma<ItsModel>;
pub type Unit<M> = Its<M, Buf, 2, 2>;

pub fn sim(parts: Parts) -> S {
    Sim::new(ItsModel::new(parts), DMA_BASE)
}
/// Drive one call within virtual time that no test should need.
pub fn run<F: Future>(sim: &S, f: F) -> F::Output {
    sim.run_within(s(5), f).expect("hung")
}
pub struct World<M: Mmio> {
    pub its: Unit<M>,
    pub properties: Properties<Buf>,
}
/// Tables, LPIs of both CPUs, and their collections.
pub fn up<M: Mmio + Copy>(sim: &S, m: M) -> Result<World<M>> {
    up_with(sim, m, Config::new(PHYS))
}
pub fn up_with<M: Mmio + Copy>(sim: &S, m: M, cfg: Config) -> Result<World<M>> {
    let mut its = Unit::new(m, cfg);
    let needs = run(sim, its.probe(sim))?;
    let tables = needs
        .tables
        .map(|t| t.map(|t| sim.alloc(t.layout.bytes as usize, t.page.bytes())));
    its.start(sim, sim.alloc(needs.queue, needs.queue as u64), tables)?;
    let properties = Properties::new(sim.alloc(0x1_0000, 0x1_0000), 24, 0xa0).map_err(|e| e.0)?;
    for cpu in 0..2 {
        let mut lpis = lpis(m, cfg, cpu)?;
        let pending = sim.alloc(0x1_0000, 0x1_0000);
        run(sim, lpis.enable(sim, &properties, pending))?;
        assert_eq!(lpis.processor(), ItsModel::target(cpu).processor);
        run(sim, its.map_collection(sim, cpu, ItsModel::target(cpu)))?;
    }
    Ok(World { its, properties })
}
pub fn lpis<M: Mmio>(m: M, cfg: Config, cpu: u16) -> Result<Lpis<Window<M>, Buf>> {
    let at = RD_BASE + usize::from(cpu) * RD_STRIDE;
    Lpis::new(Window::new(m, at), cfg)
}
impl<M: Mmio> World<M> {
    /// A device with a table for `vectors`, and a page if it needs one.
    pub fn device(&mut self, sim: &S, id: u32, vectors: u32) -> Result<Device<Buf>> {
        if let Place::Page(bytes) = self.its.place(id) {
            let page = sim.alloc(bytes as usize, bytes);
            self.its.add_page(sim, id, page).map_err(|e| e.0)?;
        }
        let (_, bytes) = self.its.table_for(vectors);
        let itt = sim.alloc(bytes, 256);
        let mut d = self.its.device(id, vectors, itt).map_err(|e| e.0)?;
        run(sim, self.its.map_device(sim, &mut d))?;
        Ok(d)
    }
    /// An event on a CPU, with its LPI on.
    pub fn event(&mut self, sim: &S, d: &Device<Buf>, event: u32, cpu: u16) -> Result<Event> {
        let mut e = Event::new(event, 8192 + event);
        run(sim, self.its.map_event(sim, d, &mut e, cpu))?;
        self.properties.set(sim, e.lpi(), true)?;
        run(sim, self.its.invalidate(sim, &e))?;
        Ok(e)
    }
}
pub fn message(sim: &S, device: u32, event: u32) {
    sim.with_device(|m, cx| m.message(cx, device, event));
}
pub fn pending(sim: &S, cpu: usize) -> Vec<u32> {
    sim.with_device(|m, cx| m.pending(cx, cpu))
}
pub fn faults(sim: &S) -> Vec<String> {
    sim.with_device(|m, _| m.faults.clone())
}
