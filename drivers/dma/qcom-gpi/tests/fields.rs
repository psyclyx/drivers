//! Independently check descriptor encoding, width arithmetic and bounds.
use dma::gpi::{Clock, I2c, Inline, Operation, Protocol, Request, Spi, Split, Transfer, Tx};
use hw::{BusAddr, Segment, dma::HostDma};
use proptest::prelude::*;
use qcom_gpi::{
    Buffers, Error, Invalid, QueueState, Queues, regs,
    wire::{self, Event, Plan, Reference, Tre},
};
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
const RX: Segment = Segment::new(BusAddr(0x12_1234_5678), 3);
#[test]
fn encodes_unaligned_duplex_and_packed_lengths() {
    let x = Transfer {
        clock: CLK,
        operation: Operation::Spi(Spi { bits: 12, ..SPI }),
        tx: Some(Tx::Immediate(Inline::new(&[0x11, 0x22, 0x33]).unwrap())),
        rx: Some(RX),
    };
    let p = Plan::new(Protocol::Spi, Request::Transfer(x)).unwrap();
    assert_eq!(
        p.tx(),
        &[
            Tre([0x0300_2008, 0x304, 0x1_000c, 0x22_0001]),
            Tre([0x103, 0, 2, 0x20_0801]),
            Tre([0x0033_2211, 0, 3, 0x11_0200])
        ]
    );
    assert_eq!(p.rx(), Some(Tre([0x1234_5678, 0x12, 3, 0x10_0200])));
    assert_eq!(wire::spi_words(1, 4), Some(2));
    assert_eq!(wire::spi_words(3, 12), Some(2));
    assert_eq!(wire::spi_words(5, 12), None);
    assert_eq!(wire::spi_words(4, 9), Some(2));
    assert_eq!(wire::spi_words(wire::MAX_LEN, 4), None);
    assert!(Plan::new(Protocol::I2c, Request::Transfer(x)).is_err());
    for (tx, rx, err) in [
        (None, None, Invalid::Length),
        (Some(Tx::Buffer(RX)), Some(RX), Invalid::Alias),
        (
            None,
            Some(Segment::new(BusAddr(u64::MAX), 2)),
            Invalid::Length,
        ),
    ] {
        assert_eq!(
            Plan::new(Protocol::Spi, Request::Transfer(Transfer { tx, rx, ..x })),
            Err(Error::Invalid(err))
        );
    }
}
#[test]
fn i2c_layout_and_events() {
    let i2c = I2c {
        address: 0x6a,
        low: 10,
        high: 7,
        cycle: 24,
        delay: 0,
        noise: 0,
        stretch: true,
    };
    let x = Transfer {
        clock: Clock {
            index: 0,
            divider: 2,
        },
        operation: Operation::I2c(i2c),
        tx: None,
        rx: Some(RX),
    };
    let p = Plan::new(Protocol::I2c, Request::Transfer(x)).unwrap();
    assert_eq!(
        p.tx(),
        &[
            Tre([0x0318_070a, 0, 2, 0x22_0001]),
            Tre([0x0400_6a02, 0, 3, 0x20_0900])
        ]
    );
    let bytes = Tre([0x0403_0201, 0, 0x0201_0204, 0x30_0080]).bytes();
    let Event::Transfer(e) = Event::decode(&bytes, 0).unwrap() else {
        panic!()
    };
    assert_eq!(e.reference, Reference::Immediate(0x102));
    assert_eq!((e.length, e.status, e.code), (4, 128, 2));
    assert!(Event::decode(&bytes, 1).is_err());
    assert!(Event::decode(&bytes, usize::MAX).is_err());
    assert!(Event::decode(&Tre([0, 0, 0x0200_0009, 0x30_0000]).bytes(), 0).is_err());
}
#[test]
fn a_split_write_is_one_chain() {
    let data: [u8; 29] = core::array::from_fn(|i| i as u8);
    let map = Segment::new(BusAddr(0x1_2000_0010), 29);
    let x = Transfer {
        clock: CLK,
        operation: Operation::I2c(I2c {
            address: 0x0e,
            low: 11,
            high: 5,
            cycle: 22,
            delay: 0,
            noise: 0,
            stretch: false,
        }),
        tx: Some(Tx::Split(Split::new(map, &data).unwrap())),
        rx: None,
    };
    let p = Plan::new(Protocol::I2c, Request::Transfer(x)).unwrap();
    // linux: setup_tx_tre. Only CHAIN before the end, only IEOT at it.
    assert_eq!(
        p.tx()[1..],
        [
            Tre([0x0e01, 0, 0, 0x20_0001]),
            Tre([0x2000_0010, 1, 16, 0x10_0001]),
            Tre([0x1312_1110, 0x1716_1514, 8, 0x11_0001]),
            Tre([0x1b1a_1918, 0x1c, 5, 0x11_0200]),
        ]
    );
    let odd = Segment::new(BusAddr(0x1008), 29);
    assert_eq!(Split::new(odd, &data), None);
    assert_eq!(Split::new(map, &data[1..]), None);
}
fn memory(len: usize, addr: u64) -> HostDma<Vec<u8>> {
    HostDma::new(vec![0; len], BusAddr(addr))
}
#[test]
fn reject_bad_buffers_and_restore() {
    assert_eq!(regs::instance(0x10000, 4, 0x60000), Some(0x20000));
    assert_eq!(regs::instance(0x10000, 4, 0x20000), None);
    assert_eq!(regs::instance(usize::MAX, 0, usize::MAX), None);
    for (len, addr) in [
        (0, 0),
        (32, 0),
        (96, 0),
        (64, 1),
        (64, 128),
        (65536, 0),
        (64, u64::MAX - 63),
    ] {
        let buffers = Buffers {
            tx: memory(len, addr),
            rx: memory(64, 128),
            events: memory(64, 256),
        };
        assert!(buffers.validate().is_err());
    }
    let buffers = Buffers {
        tx: memory(64, 0),
        rx: memory(64, 128),
        events: memory(64, 256),
    };
    let s = QueueState {
        tx: 3,
        rx: 2,
        event: 1,
        locked: false,
    };
    let q = Queues::from_parts(buffers, s).unwrap();
    assert_eq!(q.state(), Some(s));
    assert!(Queues::from_parts(q.into_buffers(), QueueState { event: 4, ..s }).is_err());
}
proptest! {
    #[test]
    fn direct_buffers(addr in any::<u64>(),len in 0_u32..0x0200_0000){
        let t=Tre::buffer(Segment::new(BusAddr(addr),len));
        prop_assert_eq!(t.is_some(),(1..0x0100_0000).contains(&len)&&addr.checked_add(u64::from(len)).is_some());
        if let Some(t)=t{
            let bytes=t.bytes();
            let encoded=addr.to_le_bytes();prop_assert_eq!(&bytes[..8],&encoded);
            let encoded=len.to_le_bytes();prop_assert_eq!(&bytes[8..12],&encoded);
        }
    }
    #[test]
    fn event_indices(arbitrary in any::<u32>(),n in 2_u32..2049,base in 0_u32..0xff00_0000){
        let low=base+(arbitrary&0xffff);
        let expected=(0..n).find(|&i|base+i*16==low);
        prop_assert_eq!(wire::index(low,base,n),expected);
    }
    #[test]
    fn record_bounds(bytes in any::<[u8;16]>()){
        if let Ok(Event::Transfer(t))=Event::decode(&bytes,0){
            prop_assert!(t.channel<2);
            prop_assert!(t.length<=0xff_ffff);
            prop_assert!(matches!(t.code,1|2|4|16));
        }
    }
}
