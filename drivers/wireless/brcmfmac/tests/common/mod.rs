//! Model fixtures use synthetic firmware, addresses and DMA mappings.
#![allow(dead_code, unreachable_pub)]
pub mod control;
use brcmfmac::{
    Arena, Config, Controller, Depths, Device, Download, Flow, FlowKey, Image, Slot, Timeouts, Wake,
};
use brcmfmac_model::{BrcmfmacModel, Function, ModelConfig, TCM};
use hw::{
    Bound, BusAddr, PciKey, Segment, Window,
    time::{ms, us},
};
use sim::{DmaBuffer, Sim, SimDma, SimMmio};
pub type S = Sim<BrcmfmacModel>;
pub type D = SimDma<BrcmfmacModel>;
pub type M = Window<SimMmio<BrcmfmacModel>>;
pub type Radio<'a> = Device<'a, M, D>;
pub const DEPTHS: Depths = Depths {
    control: 6,
    receive: 4,
    responses: 5,
    tx: 4,
    rx: 5,
    flow: 4,
};
pub const KEY: FlowKey = FlowKey {
    interface: 0,
    tid: 3,
    destination: eth::MacAddr([0x02, 0, 0, 0, 0, 1]),
    source: eth::MacAddr([0x02, 0, 0, 0, 0, 2]),
};
pub const HEADER: eth::frame::Header = eth::frame::Header {
    dst: KEY.destination,
    src: KEY.source,
    ethertype: 0x800,
};
pub fn image() -> Download<'static> {
    Download {
        image: Image {
            firmware: &[1, 2, 3, 4, 5, 6, 7, 8, 9],
            signature: Some(&[0x33; 17]),
        },
        nvram: b"test=value\0\0",
        entropy: &[0x55; 128],
    }
}
pub fn config(c: ModelConfig) -> Config {
    let mut cfg = Config::for_pci(PciKey::new(c.id), c.tcm_bytes).unwrap();
    let b = Bound::new(us(160), us(10));
    cfg.timeouts = Timeouts {
        domain: b,
        reset: b,
        firmware: b,
        mailbox: b,
        sleep: b,
        sync: b,
        ioctl: b,
    };
    cfg
}
pub fn world_with(c: ModelConfig) -> (S, Controller<M>, Function) {
    world_at(c, BusAddr(0x1_0010_0000))
}
pub fn world_at(c: ModelConfig, base: BusAddr) -> (S, Controller<M>, Function) {
    let sim = Sim::new(BrcmfmacModel::new(c), base);
    let ctrl = Controller::new(
        Window::new(sim.mmio(), 0),
        Window::new(sim.mmio(), TCM),
        config(c),
    )
    .unwrap();
    (sim.clone(), ctrl, Function(sim))
}
pub fn world() -> (S, Controller<M>, Function) {
    world_with(ModelConfig::default())
}
pub fn booted(c: ModelConfig) -> (S, Controller<M>, Function) {
    let (s, mut ctrl, p) = world_with(c);
    s.run_within(ms(1), ctrl.prepare(&s, &p))
        .expect("bounded")
        .unwrap();
    s.run_within(ms(1), ctrl.boot(&s, &p, &image()))
        .expect("bounded")
        .unwrap();
    (s, ctrl, p)
}
pub fn running<'a>(
    c: ModelConfig,
    wake: Wake,
    flows: &'a mut [Flow],
    slots: &'a mut [Slot],
) -> (S, Radio<'a>, Function) {
    let (s, ctrl, p) = booted(c);
    let arena = Arena::new(&ctrl.shared().unwrap(), DEPTHS, flows.len()).unwrap();
    let mut radio = Device::new(ctrl, s.alloc(arena.bytes(), Arena::ALIGN), flows, slots);
    radio.start(&s, DEPTHS, wake).unwrap();
    (s, radio, p)
}
pub fn active<'a>(flows: &'a mut [Flow], slots: &'a mut [Slot]) -> (S, Radio<'a>, Function) {
    running(ModelConfig::default(), Wake::InBand, flows, slots)
}
pub fn segment(dma: &D) -> Segment {
    Segment::new(dma.bus_addr(), dma.len() as u32)
}
