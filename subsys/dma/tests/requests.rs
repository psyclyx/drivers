//! DMA geometry, provider and progress contracts.
use dma::{Channel, Cyclic, Direction, Invalid, Peripheral, Transfer};
use dma_model::{Action, Model};
use hw::{BusAddr, Kind, Segment, time::ms};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

const FIFO: Peripheral = Peripheral {
    addr: BusAddr(0x1000),
    width: 4,
    burst: 8,
};
const RING: Cyclic = Cyclic {
    buffer: Segment::new(BusAddr(0x2000), 256),
    period: 64,
};
const TX: Transfer<'static> = Transfer::Cyclic {
    ring: RING,
    peripheral: FIFO,
    direction: Direction::ToDevice,
};
#[test]
fn geometry() {
    assert_eq!(TX.validate(), Ok(256));
    assert_eq!(RING.periods(), Ok(4));
    assert_eq!(FIFO.burst_bytes(), 32);
    assert_eq!(
        RING.completed(BusAddr(0x2041)),
        Ok(Segment::new(BusAddr(0x2000), 64))
    );
    assert_eq!(
        RING.completed(BusAddr(0x2100)),
        Ok(Segment::new(BusAddr(0x20c0), 64))
    );
    assert_eq!(
        RING.completed(BusAddr(0x2101)),
        Err(Invalid::Position.into())
    );
    assert_eq!(
        Cyclic { period: 65, ..RING }.periods(),
        Err(Invalid::Period.into())
    );
    assert_eq!(
        Peripheral { width: 0, ..FIFO }.validate(RING.buffer),
        Err(Invalid::Peripheral.into())
    );
    assert_eq!(
        FIFO.validate(Segment::new(BusAddr(3), 4)),
        Err(Invalid::Alignment.into())
    );
    assert_eq!(
        FIFO.validate(Segment::new(FIFO.addr, 4)),
        Err(Invalid::Overlap.into())
    );
    assert_eq!(
        Transfer::Copy {
            source: RING.buffer,
            destination: BusAddr(u64::MAX)
        }
        .validate(),
        Err(Invalid::Overflow.into())
    );
}
#[test]
fn cyclic_cursor_and_stop_retry() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = Model::default();
    s.run(m.start_cyclic(&s, Direction::ToDevice, FIFO, RING))
        .unwrap();
    assert_eq!(s.run(m.start(&s, TX)), Err(Kind::Invalid));
    assert_eq!(m.advance(129), Ok(2));
    assert_eq!(m.position(), Ok(BusAddr(0x2081)));
    assert_eq!(m.advance(127), Ok(2));
    assert_eq!(m.position(), Ok(RING.buffer.addr));
    m.inject(Kind::Timeout);
    assert_eq!(s.run(m.stop(&s)), Err(Kind::Timeout));
    assert!(m.active());
    s.run(m.stop(&s)).unwrap();
    s.run(m.stop(&s)).unwrap();
    assert_eq!(
        m.actions(),
        [
            Action::Start {
                cyclic: true,
                peripheral: Some((Direction::ToDevice, FIFO)),
                bytes: 256
            },
            Action::Stop
        ]
    );
}
#[test]
fn finite_transfer_and_removal() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = Model::default();
    let split = [
        Segment::new(BusAddr(0x800), 16),
        Segment::new(BusAddr(0x400), 16),
    ];
    let visit = Transfer::Scatter {
        direction: Direction::FromDevice,
        peripheral: FIFO,
        segments: &split,
    };
    assert_eq!(visit.validate(), Ok(32));
    s.run(m.start(&s, visit)).unwrap();
    assert_eq!(m.advance(16), Ok(0));
    assert_eq!(m.position(), Ok(split[1].addr));
    assert_eq!(m.advance(16), Ok(1));
    assert!(!m.active());
    m.vanish();
    assert_eq!(s.run(m.start(&s, visit)), Err(Kind::Gone));
    assert_eq!(m.position(), Err(Kind::Gone));
}
#[test]
fn cancellation_before_start_has_no_effect() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = Model::default();
    m.set_latency(ms(5));
    assert!(s.run_within(ms(1), m.start(&s, TX)).is_none());
    assert!(!m.active() && m.actions().is_empty());
}
proptest! {
    #[test]
    fn ring_invariants(p in 1u32..100_000,n in 1u32..1024,pos in any::<u32>(),base in any::<u32>()){
        let ring=Cyclic{period:p,buffer:Segment::new(BusAddr(u64::from(base)),p*n)};
        let current=ring.buffer.addr.offset(u64::from(pos%ring.buffer.len));
        let part=ring.completed(current).unwrap();
        prop_assert!(part.addr.0>=ring.buffer.addr.0&&part.end()<=ring.buffer.end());
        prop_assert_eq!((part.end()-ring.buffer.addr.0)%u64::from(ring.buffer.len),
            u64::from((pos%ring.buffer.len)/p*p));
    }
    #[test]
    fn copy_intervals(source in any::<u64>(),destination in any::<u64>(),len in any::<u32>()){
        let copy=Transfer::Copy{source:Segment::new(BusAddr(source),len),destination:BusAddr(destination)};
        let valid=len>0&&source.abs_diff(destination)>=u64::from(len)&&source.max(destination)<=u64::MAX-u64::from(len);
        prop_assert_eq!(copy.validate().is_ok(),valid);
    }
}

proptest! {
    #[test]
    fn disjoint_payloads(addr in 0u64..64,other in 0u64..64,n in 0..32usize){
        let buffers=dma::Payloads{
            tx:hw::dma::HostDma::new(vec![0;16],BusAddr(addr)),
            rx:hw::dma::HostDma::new(vec![0;12],BusAddr(other))
        };
        prop_assert_eq!(buffers.validate().is_ok(),addr+16<=other || other+12<=addr);
        prop_assert_eq!(buffers.capacity(),12);
        prop_assert_eq!(buffers.source(n).is_ok(),(1..=16).contains(&n));
        prop_assert_eq!(buffers.target(n).is_ok(),(1..=12).contains(&n));
    }
}
