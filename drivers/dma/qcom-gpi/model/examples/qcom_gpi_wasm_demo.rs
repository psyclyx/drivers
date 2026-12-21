//! Paired GENI DMA with a real transfer and event ring, in WASI.
use dma::gpi::{Clock, Inline, Operation, Protocol, Request, Spi, Transfer, Tx};
use hw::{DmaBuffer, Segment};
use qcom_gpi::{Buffers, Config, Controller};
use qcom_gpi_model::Model;
use sim::{DMA_BASE, Sim};
const SPI: Spi = Spi {
    select: 1,
    bits: 8,
    cpol: true,
    cpha: false,
    loopback: false,
    active_high: false,
    fragment: false,
    delay: 0,
    setup: 3,
    gap: 4,
};
const CLK: Clock = Clock {
    index: 1,
    divider: 12,
};
fn main() {
    let mut model = Model::default();
    model.spi = model.spi.with(1, spi_model::Loopback);
    let s = Sim::new(model, DMA_BASE);
    let output = s.alloc(64, 64);
    let rings = Buffers {
        tx: s.alloc(64, 64),
        rx: s.alloc(64, 64),
        events: s.alloc(128, 128),
    };
    let mut c = Controller::new(s.mmio(), rings, Config::new(2, Protocol::Spi)).unwrap();
    let bytes = *b"QUPv3";
    let req = Request::Transfer(Transfer {
        clock: CLK,
        operation: Operation::Spi(SPI),
        tx: Some(Tx::Immediate(Inline::new(&bytes).unwrap())),
        rx: Some(Segment::new(output.bus_addr(), 5)),
    });
    s.run(async {
        c.start(&s).await.unwrap();
        for _ in 0..5 {
            let done = c.execute(&s, req).await.unwrap();
            assert_eq!(done.rx, 5);
            output.sync_for_cpu(0, 5);
            let mut read = [0; 5];
            output.read_bytes(0, &mut read);
            assert_eq!(read, bytes);
            output.sync_for_device(0, 5);
        }
        println!(
            "Five SPI echoes through wrapped GPI rings, {:?}",
            c.queues().state().unwrap()
        );
        c.stop(&s).await.unwrap();
    });
}
