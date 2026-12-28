//! A message of a PCIe device becomes an LPI, in a WASI runtime.
use gic_its::{Config, Event, Its, Lpis, Place, Properties};
use gic_its_model::{ItsModel, PHYS, Parts, RD_BASE};
use hw::Window;
use hw::time::s;
use sim::{DMA_BASE, Sim};

fn main() {
    let sim = Sim::new(ItsModel::new(Parts::default()), DMA_BASE);
    let mut its: Its<_, _, 1, 1> = Its::new(sim.mmio(), Config::new(PHYS));
    let out = sim.run_within(s(5), async {
        let needs = its.probe(&sim).await?;
        let tables = needs
            .tables
            .map(|t| t.map(|t| sim.alloc(t.layout.bytes as usize, t.page.bytes())));
        its.start(&sim, sim.alloc(needs.queue, needs.queue as u64), tables)?;
        let table = || sim.alloc(0x1_0000, 0x1_0000);
        let mut properties = Properties::new(table(), 16, 0xa0).map_err(|e| e.0)?;
        let mut lpis = Lpis::new(Window::new(sim.mmio(), RD_BASE), Config::new(PHYS))?;
        lpis.enable(&sim, &properties, table()).await?;
        its.map_collection(&sim, 0, ItsModel::target(0)).await?;
        if let Place::Page(n) = its.place(0x1400) {
            let page = sim.alloc(n as usize, n);
            its.add_page(&sim, 0x1400, page).map_err(|e| e.0)?;
        }
        let itt = sim.alloc(its.table_for(4).1, 256);
        let mut device = its.device(0x1400, 4, itt).map_err(|e| e.0)?;
        its.map_device(&sim, &mut device).await?;
        let mut event = Event::new(2, 8192);
        its.map_event(&sim, &device, &mut event, 0).await?;
        properties.set(&sim, event.lpi(), true)?;
        its.invalidate(&sim, &event).await?;
        Ok::<_, gic_its::Error>(its.message(&event))
    });
    let message = out.expect("in time").expect("no error");
    let seen = sim.with_device(|m, cx| {
        m.message(cx, 0x1400, message.data);
        m.pending(cx, 0)
    });
    assert_eq!(seen, [8192]);
    println!(
        "write {} to {:#x}: LPI {seen:?}",
        message.data, message.address
    );
}
