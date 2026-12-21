//! Processing graph controls, mapped parameter transfer and retained DMA.
mod common;
use aoc_audio::{
    Error, Fault, Invalid, Service, Wait,
    event::Component,
    processing::{Block, Span, Transfer, Window},
};
use aoc_audio_model::{Fault as Inject, Model};
use common::world;
use hw::{BusAddr, DmaBuffer, Kind, dma::HostDma, time::us};
use ipc::Packet;
use proptest::prelude::*;
use sim::{FlatRegs, Sim};

const SOURCE: Component = Component {
    block: 4,
    component: 6,
};
const SEND: Span = Span {
    offset: 3,
    start: 0,
    bytes: 13,
};
const RECEIVE: Span = Span { start: 32, ..SEND };
const EXCHANGE: Transfer = Transfer::Exchange {
    send: SEND,
    receive: RECEIVE,
};
struct Port<'a>(&'a Sim<FlatRegs>, &'a mut Model);
impl Packet for Port<'_> {
    type Error = Kind;
    fn try_send(&mut self, data: &[u8]) -> Result<bool, Kind> {
        self.0.with_bus(|bus| self.1.send_on(bus, data))
    }
    fn try_recv(&mut self, data: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.1.try_recv(data)
    }
}

#[test]
fn discovery_and_equalizer() {
    for service in [Service::Input, Service::Output] {
        let (s, mut link, mut q, mut buf) = world(service);
        let mut c = link.bind(&mut q, &mut buf).unwrap();
        assert_eq!(s.run(c.block(&s, SOURCE, Block::Module(2))), Ok(0x1100));
        assert_eq!(s.run(c.module(&s, SOURCE, 16, 0)), Ok(0x3300));
        assert!(s.run(c.module(&s, SOURCE, 13, 0)).is_err());
        assert!(s.run(c.module(&s, SOURCE, 16, 44)).is_err());
        s.run(c.block(&s, SOURCE, Block::SetTap(0x0512_3456)))
            .unwrap();
        assert_eq!(s.run(c.block(&s, SOURCE, Block::Tap(0))), Ok(0x0512_3456));
        assert!(s.run(c.equalizer(&s, 5, [1; 3])).is_err());
        let result = s.run(c.equalizer(&s, 3, [-1, 2, -3]));
        if service == Service::Input {
            assert_eq!(result, Err(Error::Invalid(Invalid::Service)));
        } else {
            result.unwrap();
            assert_eq!(q.history.last().unwrap().body, [3, 255, 2, 253]);
        }
        q.inject(Inject::Selector);
        let mut c = link.bind(&mut q, &mut buf).unwrap();
        assert_eq!(
            s.run(c.module(&s, SOURCE, 21, 5)),
            Err(Error::Device(Fault::Identity))
        );
    }
}
#[test]
fn remote_parameter_store() {
    for service in [Service::Input, Service::Output] {
        let (s, mut link, mut q, mut buf) = world(service);
        let mut memory = Window::new(s.alloc(64, 64));
        let mut port = Port(&s, &mut q);
        let mut c = link.bind(&mut port, &mut buf).unwrap();
        for (op, v) in [
            (Transfer::Set(SEND), 3),
            (Transfer::Get(RECEIVE), 3),
            (EXCHANGE, 4),
        ] {
            memory.local().unwrap().write_bytes(0, &[v; 13]);
            s.run(memory.transfer(&mut c, &s, SOURCE, op)).unwrap();
            assert!(!memory.pending());
            let mut bytes = [0; 16];
            memory.local().unwrap().read_bytes(31, &mut bytes);
            if op == Transfer::Set(SEND) {
                assert_eq!(bytes, [0; 16]);
            } else {
                assert_eq!(bytes[1..14], [v; 13]);
                assert_eq!([bytes[0], bytes[14], bytes[15]], [0; 3]);
            }
        }
        assert!(memory.into_buffer().is_ok());
        assert_eq!(q.history[0].body.len(), 14);
        assert_eq!(q.history[2].body.len(), 18);
        assert_eq!(q.history[2].body[..6], [4, 6, 3, 0, 3, 0]);
        assert_eq!(q.history[2].body[14..], [13, 0, 13, 0]);
    }
}
#[test]
fn ambiguous_ownership() {
    let (s, mut link, mut q, mut buf) = world(Service::Input);
    let mut memory = Window::new(s.alloc(64, 64));
    q.inject(Inject::Status(-4));
    let mut port = Port(&s, &mut q);
    let mut c = link.bind(&mut port, &mut buf).unwrap();
    assert_eq!(
        s.run(memory.transfer(&mut c, &s, SOURCE, EXCHANGE)),
        Err(Error::Device(Fault::Status(-4)))
    );
    assert!(!memory.pending());
    q.inject(Inject::Missing);
    let mut port = Port(&s, &mut q);
    let mut c = link.bind(&mut port, &mut buf).unwrap();
    assert!(matches!(
        s.run(memory.transfer(&mut c, &s, SOURCE, EXCHANGE)),
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    assert!(memory.local().is_err());
    assert!(
        s.run(memory.transfer(&mut c, &s, SOURCE, EXCHANGE))
            .is_err()
    );
    // A bare 32-bit status has no request identity. It cannot release
    // a different bulk window while an older reply is still outstanding.
    let mut other = Window::new(s.alloc(64, 64));
    q.inject(Inject::Short(-4));
    let mut port = Port(&s, &mut q);
    let mut c = link.bind(&mut port, &mut buf).unwrap();
    assert_eq!(
        s.run(other.transfer(&mut c, &s, SOURCE, EXCHANGE)),
        Err(Error::Device(Fault::Ambiguous(-4)))
    );
    assert!(other.pending());
    assert!(other.local().is_err());
    other.after_reset(&s);
    let mut memory = memory.into_buffer().err().unwrap();
    memory.after_reset(&s);
    assert!(!memory.pending());
    q.inject(Inject::Missing);
    let mut port = Port(&s, &mut q);
    let mut c = link.bind(&mut port, &mut buf).unwrap();
    assert!(
        s.run_within(us(1), memory.transfer(&mut c, &s, SOURCE, EXCHANGE))
            .is_none()
    );
    assert!(memory.pending());
}
#[test]
fn invalid_spans_are_local() {
    let (s, mut link, mut q, mut buf) = world(Service::Input);
    let mut memory = Window::new(s.alloc(64, 64));
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    let bad = Err(Error::Invalid(Invalid::Buffer));
    for op in [
        Transfer::Set(Span {
            offset: u32::MAX,
            ..SEND
        }),
        Transfer::Get(Span {
            start: 63,
            ..RECEIVE
        }),
        Transfer::Set(Span { bytes: 0, ..SEND }),
        Transfer::Exchange {
            send: SEND,
            receive: Span {
                start: 12,
                ..RECEIVE
            },
        },
        Transfer::Exchange {
            send: Span {
                offset: 65536,
                ..SEND
            },
            receive: RECEIVE,
        },
    ] {
        assert_eq!(s.run(memory.transfer(&mut c, &s, SOURCE, op)), bad);
        assert!(!memory.pending());
    }
    for addr in [0xffff_fff8, 0x0001_0000_0000, u64::MAX] {
        let mut mem = Window::new(HostDma::new([0; 64], BusAddr(addr)));
        assert_eq!(s.run(mem.transfer(&mut c, &s, SOURCE, EXCHANGE)), bad);
    }
    assert_eq!(q.history.len(), 0);
}

proptest! {
    #[test]
    fn disjoint_exchange(start in 0u32..66,bytes in 0u32..66){
        let (s,mut link,mut q,mut buf)=world(Service::Output);
        let mut memory=Window::new(s.alloc(64,64));
        let mut port=Port(&s,&mut q);
        let mut c=link.bind(&mut port,&mut buf).unwrap();
        let receive=Span{start,bytes,..RECEIVE};
        let result=s.run(memory.transfer(&mut c,&s,SOURCE,Transfer::Exchange{send:SEND,receive}));
        prop_assert_eq!(result.is_ok(),start>=13&&bytes>0&&start+bytes<=64);
        prop_assert!(!memory.pending());
    }
}
