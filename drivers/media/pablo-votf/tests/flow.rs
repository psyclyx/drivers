//! Live routing, credit limits, diagnostics and packed data notifications.
mod common;
use common::*;
use hw::{Reg, time::us};
use pablo_votf::{
    Endpoint, Invalid, Module, Rate, Recovery, Route, Service, Sink, Unsupported, regs as r,
};
use pablo_votf_model::{Delivery, Error, Fault};

#[test]
fn server_tokens_credit_window_and_crop() {
    let s = world();
    let mut c = bring_up(&s);
    let mut sink = Sink::new(Rate::lines(2, 5), 19);
    sink.first = Some(1);
    sink.crop = Some(2);
    let service = Service {
        route: ROUTE,
        writer: Some(Rate::lines(2, 3)),
        reader: Some(sink),
    };
    c.connect(&s, service).unwrap();
    s.with_device(|m, cx| {
        let rd = |off: usize| m.word(1, Reg::new(0x500 + off));
        assert_eq!(
            [rd(0), rd(4), rd(8), rd(12), rd(16), rd(20), rd(24), rd(28)],
            [1, 1, 5, 2, 1, 1, 2, 19]
        );
        assert_eq!(m.word(0, Reg::new(0x124)), 0xbb33a);
        assert_eq!(m.transmit(cx, ROUTE.source, 20), Err(Error::Geometry));
        m.transmit(cx, ROUTE.source, 24).unwrap();
        assert_eq!(m.transmit(cx, ROUTE.source, 24), Err(Error::Busy));
    });
    let initial = c.status(&s, ROUTE).unwrap();
    assert_eq!(initial.writer.unwrap().fullness, Some(3));
    assert!(initial.reader.unwrap().busy);
    assert_eq!(initial.writer.unwrap().phase(), Some(3));
    assert!(!c.reject_waiting(&s, ROUTE).unwrap());
    s.advance(us(22));
    assert_eq!(
        c.status(&s, ROUTE).unwrap().writer.unwrap().fullness,
        Some(1)
    );
    s.advance(us(2));
    assert!(!c.status(&s, ROUTE).unwrap().writer.unwrap().busy);
    s.with_device(|m, _| {
        assert_eq!(
            m.done(),
            [Delivery {
                route: ROUTE,
                sent: 24,
                received: 19,
                tokens: 12,
                skipped: 2,
                peak: 3
            }]
        );
    });
    s.run(c.disconnect(&s, ROUTE)).unwrap();
    assert_eq!(c.status(&s, ROUTE), Err(Invalid::Route.into()));
    c.connect(&s, BASIC).unwrap();
    s.with_device(|m, _| assert_eq!(m.word(1, Reg::new(0x510)), 0));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn simultaneous_links_and_single_route_drain() {
    let s = world();
    let mut c = bring_up(&s);
    c.connect(&s, BASIC).unwrap();
    let r = Route::new(Endpoint::new(B, 15), Endpoint::new(B, 15));
    c.connect(&s, Service::lines(r, 16)).unwrap();
    s.with_device(|m, cx| {
        assert_eq!(m.word(1, Reg::new(0x2b0)), 0xbb33f);
        assert_eq!(m.word(1, Reg::new(0x61c)), 16);
        m.transmit(cx, r.source, 16).unwrap();
        m.transmit(cx, ROUTE.source, 24).unwrap();
    });
    s.run(c.disconnect(&s, ROUTE)).unwrap();
    assert!(c.claimed(r));
    assert!(c.status(&s, r).unwrap().reader.unwrap().busy);
    s.advance(us(100));
    s.with_device(|m, _| {
        assert_eq!(m.done().len(), 1);
        assert_eq!(m.done()[0].route, r);
    });
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn wait_rejection_and_diagnostics() {
    let s = world();
    let mut c = bring_up(&s);
    c.connect(&s, BASIC).unwrap();
    s.with_device(|m, _| m.inject(Fault::Mutual(ROUTE)));
    assert!(c.status(&s, ROUTE).unwrap().waiting());
    assert!(c.reject_waiting(&s, ROUTE).unwrap());
    assert!(!c.reject_waiting(&s, ROUTE).unwrap());
    s.with_device(|m, _| {
        assert_eq!(m.word(0, r::PACKET), 0xbb33_0aa1);
        assert_eq!(m.rejections(), 1);
        m.inject(Fault::State {
            endpoint: ROUTE.destination,
            writer: false,
            value: 0x52f7,
            busy: true,
        });
        m.inject(Fault::State {
            endpoint: ROUTE.source,
            writer: true,
            value: 0xabc0,
            busy: true,
        });
    });
    let status = c.status(&s, ROUTE).unwrap();
    assert!(status.awaiting_ack());
    assert!(status.writer.unwrap().needs_flush());
    assert_eq!(status.reader.unwrap().debug, Some(0x52f7));
    s.run(c.disconnect(&s, ROUTE)).unwrap();
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn lost_connection_policy() {
    let s = world();
    let mut c = bring_up(&s);
    for recovery in [Recovery::FLUSH, Recovery::RECOVER | Recovery::FLUSH] {
        let mut sink = Sink::new(Rate::lines(1, 4), 24);
        sink.recovery = recovery;
        c.connect(
            &s,
            Service {
                reader: Some(sink),
                ..BASIC
            },
        )
        .unwrap();
        s.with_device(|m, cx| {
            m.inject(Fault::Stall);
            m.transmit(cx, ROUTE.source, 24).unwrap();
        });
        assert!(c.status(&s, ROUTE).unwrap().awaiting_ack());
        s.with_device(|m, _| {
            m.inject(Fault::Lost(ROUTE.destination));
            m.inject(Fault::Clear);
        });
        let status = c.status(&s, ROUTE).unwrap();
        assert!(status.reader.unwrap().lost);
        assert!(!status.writer.unwrap().busy);
        let next = s.with_device(|m, cx| m.transmit(cx, ROUTE.source, 24));
        if recovery.contains(Recovery::RECOVER) {
            next.unwrap();
            s.advance(us(50));
            assert!(!c.status(&s, ROUTE).unwrap().reader.unwrap().lost);
        } else {
            assert_eq!(next, Err(Error::Lost));
        }
        s.run(c.disconnect(&s, ROUTE)).unwrap();
    }
    s.with_device(|m, _| assert_eq!(m.done().len(), 1));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn agents_count_bytes_across_page_boundary() {
    let mut params = cfg();
    params.nodes[0].wrapper = false;
    for node in &mut params.nodes {
        node.module = Module::Agent6x4;
    }
    let s = world_with(params);
    let mut c = host(&s, params);
    s.run(c.start(&s)).unwrap();
    let route = Route::new(Endpoint::new(A, 5), Endpoint::new(B, 3));
    let rate = Rate::packed(640, 10, 4, 3);
    let mut sink = Sink::new(rate, 23);
    sink.first = Some(3);
    let service = Service {
        route,
        writer: Some(rate),
        reader: Some(sink),
    };
    c.connect(&s, service).unwrap();
    s.with_device(|m, cx| {
        assert_eq!(m.word(0, Reg::new(0x318)), 3200);
        assert_eq!(m.word(1, Reg::new(0x1b8)), 3200);
        assert_eq!(m.word(1, Reg::new(0x1d0)), 2400);
        assert_eq!(m.word(1, Reg::new(0x1c4)), 18400);
        m.transmit(cx, route.source, 18400).unwrap();
    });
    let status = c.status(&s, route).unwrap();
    assert_eq!(status.writer.unwrap().fullness, Some(9600));
    assert_eq!(status.reader.unwrap().fullness, Some(8800));
    assert_eq!(status.writer.unwrap().debug, None);
    assert_eq!(c.reject_waiting(&s, route), Err(Unsupported::Module.into()));
    s.advance(us(10));
    let status = c.status(&s, route).unwrap();
    assert_eq!(status.writer.unwrap().fullness, Some(2400));
    assert_eq!(status.reader.unwrap().fullness, Some(3200));
    s.advance(us(2));
    s.with_device(|m, _| assert_eq!(m.done()[0].tokens, 6));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn independently_owned_peers_are_exclusive() {
    let s = world();
    let mut c = bring_up(&s);
    let source = Endpoint::new(0xa55a, 1);
    let sink = Endpoint::new(0x3333, 5);
    let tx = Route::new(ROUTE.source, sink);
    let rx = Route::new(source, ROUTE.destination);
    let rate = Rate::lines(1, 1);
    c.connect(&s, Service::output(tx, rate)).unwrap();
    c.connect(&s, Service::input(rx, Sink::new(rate, 56)))
        .unwrap();
    assert_eq!(c.status(&s, tx).unwrap().reader, None);
    assert_eq!(c.status(&s, rx).unwrap().writer, None);
    let busy = Service::output(Route::new(Endpoint::new(B, 13), sink), rate);
    assert_eq!(c.connect(&s, busy), Err(Invalid::Occupied.into()));
    let duplicate = Service::input(Route::new(source, Endpoint::new(B, 4)), Sink::new(rate, 34));
    assert_eq!(c.connect(&s, duplicate), Err(Invalid::Occupied.into()));
    assert!(!c.claimed(ROUTE));
    assert!(c.claimed(tx) && c.claimed(rx));
    s.run(c.stop(&s)).unwrap();
}
