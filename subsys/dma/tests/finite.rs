//! Independent completion and cleanup of two leases on one engine.
use dma::{Direction, Finite, Peripheral};
use dma_model::Bank;
use hw::{BusAddr, Kind, Segment};
use sim::{DMA_BASE, FlatRegs, Sim};
const TX: Peripheral = Peripheral {
    addr: BusAddr(0x1300),
    width: 2,
    burst: 4,
};
const RX: Peripheral = Peripheral {
    addr: BusAddr(0x1304),
    width: 2,
    burst: 4,
};
#[test]
fn pair() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut dma = Bank::<2>::default();
    let tx = Segment::new(DMA_BASE, 80);
    let rx = Segment::new(DMA_BASE.offset(128), 80);
    sim.run(async {
        let bank = &mut dma;
        assert_eq!(bank.idle(2), Err(Kind::Invalid));
        assert!(bank.idle(0).unwrap());
        bank.queue(&sim, 0, Direction::ToDevice, TX, tx)
            .await
            .unwrap();
        bank.queue(&sim, 1, Direction::FromDevice, RX, rx)
            .await
            .unwrap();
        assert!(!bank.poll(&sim, 0).unwrap());
        bank.channel(1).advance(80).unwrap();
        assert!(bank.poll(&sim, 1).unwrap());
        assert_eq!(bank.poll(&sim, 1), Err(Kind::Invalid));
        assert!(!bank.poll(&sim, 0).unwrap());
        assert!(!bank.idle(1).unwrap());
        bank.halt(&sim, 1).await.unwrap();
        bank.channel(0).inject(Kind::Device);
        assert_eq!(bank.halt(&sim, 0).await, Err(Kind::Device));
        assert!(!bank.idle(0).unwrap());
        bank.halt(&sim, 0).await.unwrap();
        bank.halt(&sim, 0).await.unwrap();
        assert!(bank.idle(0).unwrap());
        bank.channel(1).vanish();
        assert_eq!(bank.idle(1), Err(Kind::Gone));
    });
}
