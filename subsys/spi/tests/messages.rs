//! Transactions through the cursor and the ideal controller.
use hw::{NopHal, error::Kind};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
use spi::{Client, Cursor, Mode, Select, Spi, Transfer};
use spi_model::{Fault, Loopback, SimSpi, TargetBus};

const DEVICE: Client = Client {
    cs: 3,
    max_hz: 5_000_000,
    mode: Mode::Mode0,
};

#[test]
fn clockless_select_requires_exclusive_use() {
    let mut bus = SimSpi::default();
    let s = Sim::new(sim::FlatRegs::new(0), DMA_BASE);
    bus.set_cs(&s, DEVICE, true).unwrap();
    assert_eq!(bus.bus.active(), Some(3));
    assert_eq!(bus.set_cs(&s, DEVICE, true), Err(Kind::Invalid));
    assert_eq!(s.run(DEVICE.write(&mut bus, &s, &[1])), Err(Kind::Invalid));
    assert_eq!(
        bus.set_cs(&s, Client { cs: 4, ..DEVICE }, false),
        Err(Kind::Invalid)
    );
    bus.set_cs(&s, DEVICE, false).unwrap();
    bus.set_cs(&s, DEVICE, false).unwrap();
    assert_eq!(bus.bus.messages, [(3, vec![])]);
    s.run(DEVICE.write(&mut bus, &s, &[2])).unwrap();
    bus.vanish();
    assert_eq!(bus.set_cs(&s, DEVICE, true), Err(Kind::Gone));
}

proptest! {
    #[test]
    fn fifo_pipeline(header in prop::collection::vec(any::<u8>(),0..32), body in prop::collection::vec(any::<u8>(),1..48), n in 0usize..64, fill in any::<u8>(), depth in 1usize..16) {
        let mut rx=vec![0;body.len()];
        let mut tail=vec![0;n];
        let mut ops=[Transfer::Write(&header),Transfer::Duplex(&body,&mut rx),Transfer::Read(&mut tail,fill)];
        let mut cursor=Cursor::new(&mut ops).unwrap();
        let mut bytes=vec![];
        let mut got=0;
        while !cursor.complete(){
            while cursor.pending()<depth {
                let Some(b)=cursor.output() else { break };
                bytes.push(b);
            }
            prop_assert!(cursor.input(bytes[got]^0xff));
            got+=1;
        }
        prop_assert!(!cursor.input(0));
        prop_assert_eq!(cursor.pending(),0);
        prop_assert_eq!(cursor.remaining(),0);
        prop_assert_eq!(bytes,[header,body.clone(),vec![fill;n]].concat());
        prop_assert_eq!(rx,body.iter().map(|b|!b).collect::<Vec<_>>());
        prop_assert_eq!(tail,vec![!fill;n]);
    }
}

#[test]
fn one_chip_select_and_failure_cleanup() {
    let sim = Sim::new(sim::FlatRegs::new(0), DMA_BASE);
    let mut bus = SimSpi::new(TargetBus::default().with(3, Loopback));
    let mut dst = [0; 3];
    let hal = NopHal::new();
    sim.run(DEVICE.write_read(&mut bus, &hal, &[13, 14], &mut dst, 0xab))
        .unwrap();
    assert_eq!(bus.bus.messages, [(3, vec![13, 14, 0xab, 0xab, 0xab])]);
    assert_eq!(dst, [0xab; 3]);
    bus.inject(Fault::FailAfter(1));
    assert_eq!(
        sim.run(DEVICE.write(&mut bus, &hal, &[1, 2])),
        Err(Kind::Device)
    );
    assert!(bus.bus.active().is_none());
    assert_eq!(
        sim.run(bus.transfer(&hal, DEVICE, &mut [Transfer::Duplex(&[1], &mut dst)])),
        Err(Kind::Invalid)
    );
    assert_eq!(
        sim.run(DEVICE.write(&mut bus, &hal, &[])),
        Err(Kind::Invalid)
    );
    assert_eq!(bus.bus.messages.len(), 2);
    bus.vanish();
    assert_eq!(
        sim.run(DEVICE.read(&mut bus, &hal, &mut dst, 0)),
        Err(Kind::Gone)
    );
}
