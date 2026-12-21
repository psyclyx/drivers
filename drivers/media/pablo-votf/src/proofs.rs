//! Bounds, disjointness and independent packet field proofs.
use super::*;
fn module() -> Module {
    match kani::any::<u8>() {
        0 => Module::Server0x4,
        1 => Module::Server2x2,
        2 => Module::Server3x1,
        3 => Module::Server16x16,
        _ => Module::Agent6x4,
    }
}
#[kani::proof]
fn disjoint_services() {
    let m = module();
    let span = |id: u8, writer: bool| {
        let port = if writer { m.writer(id) } else { m.reader(id) };
        let count = if writer { m.writers() } else { m.readers() };
        assert_eq!(port.is_some(), id < count);
        port.map(|p| {
            let bytes = match (writer, m.agent()) {
                (true, false) => 0x1c,
                (false, false) => 0x2c,
                (true, true) => 0x30,
                (false, true) => 0x38,
            };
            let lo = p.0.offset;
            assert_eq!(lo & 3, 0);
            let hi = lo + bytes;
            assert!(lo >= 0x100 && hi <= 0x630);
            assert!(lo / 256 == (hi - 1) / 256);
            (lo, hi)
        })
    };
    let a = kani::any();
    let b = kani::any();
    let ta = kani::any();
    let tb = kani::any();
    if let (Some(x), Some(y)) = (span(a, ta), span(b, tb)) {
        assert_eq!(x == y, a == b && ta == tb);
        assert!(x == y || x.1 <= y.0 || y.1 <= x.0);
    }
}

#[kani::proof]
fn packet_fields() {
    let new = || Endpoint::new(kani::any(), kani::any());
    let r = Route::new(new(), new());
    let packet = r.rejection();
    assert_eq!(packet.is_ok(), r.source.id < 16 && r.destination.id < 16);
    if let Ok(raw) = packet {
        assert_eq!(raw >> 16, u32::from(r.destination.ip));
        assert_eq!((raw >> 8) & 255, 10);
        assert_eq!(raw & 15, u32::from(r.source.id));
        assert_eq!((raw >> 4) & 15, u32::from(r.destination.id));
        assert_eq!(
            r.destination.destination().unwrap(),
            ((raw >> 16) << 4) | ((raw >> 4) & 15)
        );
        let wr = r.source.selector(false);
        let rd = r.destination.selector(true);
        assert_eq!(wr & 0x21, 1);
        assert_eq!(rd & 0x21, 0x21);
        assert_eq!((wr >> 1) & 15, u32::from(r.source.id));
        assert_eq!((rd >> 1) & 15, u32::from(r.destination.id));
    }
}

#[kani::proof]
fn row_fields() {
    let mut sink = Sink::new(Rate::lines(kani::any(), kani::any()), kani::any());
    sink.first = Some(kani::any());
    sink.crop = Some(kani::any());
    sink.recovery = Recovery(kani::any());
    let result = sink.sizes(Module::Server0x4);
    let first = sink.first.unwrap();
    let valid = (1..256).contains(&sink.rate.lines)
        && sink.rate.limit > 0
        && (1..256).contains(&first)
        && (1..16384).contains(&sink.height)
        && sink.crop.unwrap() < 4096
        && sink.recovery.0 <= 3;
    assert_eq!(result.is_ok(), valid);
    if let Ok(s) = result {
        assert_eq!(s.token, u32::from(sink.rate.lines));
        assert_eq!(s.first, u32::from(first));
        assert_eq!(s.frame, u32::from(sink.height));
    }
}

#[kani::proof]
fn byte_fields() {
    let width = kani::any::<u16>();
    let lines = kani::any::<u16>();
    let height = kani::any::<u16>();
    let rate = Rate::packed(width, 16, lines, 1);
    let result = Sink::new(rate, height).sizes(Module::Agent6x4);
    let token = u64::from(width) * u64::from(lines) * 2;
    let frame = u64::from(width) * u64::from(height) * 2;
    assert_eq!(
        result.is_ok(),
        (1..1 << 20).contains(&token) && (1..1 << 30).contains(&frame)
    );
    if let Ok(s) = result {
        assert_eq!(u64::from(s.token), token);
        assert_eq!(s.token, s.first);
        assert_eq!(u64::from(s.frame), frame);
    }
}

#[kani::proof]
fn packed_alignment() {
    let width = kani::any();
    let rate = Rate::packed(width, 10, 2, 2);
    assert_eq!(
        rate.token(Module::Agent6x4).is_ok(),
        width > 0 && width % 2 == 0
    );
    let encoded = Sink::new(rate, 3).sizes(Module::Agent6x4);
    assert_eq!(encoded.is_ok(), width > 0 && width % 4 == 0);
}

#[kani::proof]
#[kani::unwind(4)]
fn local_claims() {
    let cfg = Config::new([
        Node::new(1, Module::Server2x2),
        Node::new(2, Module::Server0x4),
    ]);
    let src = Endpoint::new(1, kani::any());
    let dst = Endpoint::new(2, kani::any());
    let route = Route::new(src, dst);
    let service = Service::lines(route, 16);
    assert_eq!(service.validate(&cfg).is_ok(), src.id < 2 && dst.id < 4);
    assert!(
        Service::output(route, Rate::lines(1, 255))
            .validate(&cfg)
            .is_err()
    );
    assert!(
        Service::input(route, Sink::new(Rate::lines(1, 255), 16))
            .validate(&cfg)
            .is_err()
    );
}
