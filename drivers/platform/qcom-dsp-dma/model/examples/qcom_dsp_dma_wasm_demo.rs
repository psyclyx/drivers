//! Send a data buffer through a simulated audio context.
use hw::{DmaBuffer, time::ms};
use iommu::Prot;
use qcom_dsp_dma::{Controller, Request, Slot, Window};
use qcom_dsp_dma_model::{Channel, Model, Space};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let window = Window::audio(4096, 8192, 0x13, 0xf).unwrap();
    let mut domain = Space::default();
    let mut channel = Channel::default();
    let mut slots = [Slot::EMPTY];
    let mut c = Controller::new(&mut slots, &mut domain, &mut channel, window).unwrap();
    let remote = Model::new(window);
    let mut data = h.alloc(4096, 4096);
    data.write_u32_le(0, 0x4567);
    c.start(&h).unwrap();
    let t = c
        .reserve(Request::contiguous(4096, Prot::READ), data)
        .ok()
        .unwrap();
    h.run_within(ms(10), async {
        let mapping = c.map(&h, t).await.unwrap();
        let mut bytes = [0; 4];
        assert!(h.with_bus(|bus| remote.read(c.domain(), bus, mapping.tagged, &mut bytes)));
        assert_eq!(u32::from_le_bytes(bytes), 0x4567);
        c.unmap(&h, t).await.unwrap();
        assert!(!h.with_bus(|bus| remote.read(c.domain(), bus, mapping.tagged, &mut bytes)));
        println!("mapped and retired {} bytes", mapping.bytes);
    })
    .unwrap();
    assert_eq!(c.take(t).unwrap().read_u32_le(0), 0x4567);
    c.stop(&h).unwrap();
}
