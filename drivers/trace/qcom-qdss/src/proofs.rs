//! Control field framing and threshold representability.
use crate::{
    Block, Features, Usb,
    regs::{FLUSH, PERIOD},
    wire::count,
};
#[kani::proof]
fn alignment() {
    let n: u64 = kani::any();
    let r = count(n);
    assert_eq!(r.is_ok(), n % 8 == 0 && n <= u64::from(u32::MAX) * 8);
    if let Ok(v) = r {
        assert_eq!(u64::from(v) * 8, n);
    }
}
#[kani::proof]
fn aliases() {
    let f = Features(kani::any());
    if f.valid() && f.contains(Features::AO) {
        assert!(f.contains(Features::TIMESTAMP));
        assert!(!f.intersects(Features::USB | Features::COUNT | Features::EVENTS));
    }
}
#[kani::proof]
fn block_and_period() {
    let old: u32 = kani::any();
    let block = match kani::any::<u8>() & 3 {
        0 => Block::B256,
        1 => Block::B512,
        2 => Block::B1024,
        _ => Block::B2048,
    };
    let period: Option<u16> = kani::any();
    let ctrl = block.control(old);
    assert_eq!(ctrl & !7, old & !7);
    assert_eq!(256u16 << (ctrl & 7), block.bytes());
    let flush = Usb { block, period }.flush(old);
    assert_eq!(flush & !(FLUSH | PERIOD), old & !(FLUSH | PERIOD));
    assert_eq!(flush & FLUSH != 0, period.is_some());
    if let Some(n) = period {
        assert_eq!((flush & PERIOD) >> 2, u32::from(n));
    }
}

/// A partial timeout followed by any number of edges keeps the
/// live writer's block clear. The byte count excludes sent data.
#[kani::proof]
fn stream_overrun() {
    use crate::stream::{Config, Reader, Wake};
    use coresight::Position;
    let offset = usize::from(kani::any::<u8>() & 0x7c);
    let sent: u8 = kani::any();
    kani::assume(sent <= 8);
    let bytes = usize::from(sent) * 4;
    let edges: u32 = kani::any();
    let pos = |n: usize| Position {
        offset: (offset + n) & 127,
        capacity: 128,
    };
    let mut r = Reader::new(
        pos(0),
        Config {
            period: 32,
            ..Config::LINUX
        },
    )
    .unwrap();
    if let Some(p) = r.packet(Wake::Timeout(pos(bytes)), 32).unwrap() {
        assert_eq!(p.bytes(), bytes);
        p.commit();
    } else {
        assert_eq!(bytes, 0);
    }
    let lost = r.on_irq(edges);
    assert_eq!(
        lost,
        (u64::from(edges.saturating_sub(3)) * 32).saturating_sub(bytes as u64)
    );
    let packet = r.packet(Wake::Ready, 64).unwrap();
    let consumed = bytes as u64 + lost;
    assert_eq!(packet.is_some(), u64::from(edges) * 32 > consumed);
    if let Some(p) = packet {
        let next = (consumed % 128) as usize;
        assert_eq!(p.start(), pos(next));
        assert_eq!(p.bytes(), 32 - next % 32);
        p.commit();
    }
}

/// Timeout transfers from a partially available block cannot cross
/// either the producer or the caller's scratch space.
#[kani::proof]
fn stream_limits() {
    use crate::stream::{Config, Reader, Wake};
    use coresight::Position;
    let limit = usize::from(kani::any::<u8>());
    let offset = usize::from(kani::any::<u8>() & 0x7c);
    let available = usize::from(kani::any::<u8>() & 0x7c);
    let start = Position {
        offset,
        capacity: 128,
    };
    let end = Position {
        offset: (offset + available) % 128,
        ..start
    };
    let mut r = Reader::new(
        start,
        Config {
            period: 32,
            ..Config::LINUX
        },
    )
    .unwrap();
    let p = r.packet(Wake::Timeout(end), limit);
    assert_eq!(p.is_ok(), limit > 0 && limit.is_multiple_of(4));
    if let Ok(pkt) = p {
        assert_eq!(pkt.is_some(), available > 0);
        if let Some(pkt) = pkt {
            assert_eq!(pkt.start(), start);
            assert_eq!(pkt.bytes(), limit.min(available).min(32));
        }
    }
}

#[kani::proof]
#[kani::unwind(58)]
fn software_usb() {
    use crate::function::{Control, Function, MAX_BYTES};
    let function = Function {
        interface: kani::any(),
        string: kani::any(),
        endpoint: kani::any(),
        control: if kani::any() {
            Some(Control {
                interface: kani::any(),
                string: kani::any(),
                input: kani::any(),
                output: kani::any(),
            })
        } else {
            None
        },
    };
    let speed = match kani::any::<u8>() & 3 {
        0 => usb::Speed::Low,
        1 => usb::Speed::Full,
        2 => usb::Speed::High,
        _ => usb::Speed::Super,
    };
    let n = usize::from(kani::any::<u8>());
    kani::assume(n <= MAX_BYTES);
    let mut out = [0u8; MAX_BYTES];
    if let Ok(size) = function.descriptors(speed, &mut out[..n]) {
        assert!(size <= n);
        assert_eq!(out[2], function.interface);
        assert_eq!(out[11], function.endpoint | 0x80);
        let ep = if speed.is_superspeed() { 13 } else { 7 };
        if let Some(c) = function.control {
            assert_eq!(size, 18 + ep * 3);
            assert_eq!(out[11 + ep], c.interface);
            assert_eq!(out[20 + ep], c.input | 0x80);
            assert_eq!(out[20 + ep * 2], c.output);
        } else {
            assert_eq!(size, 9 + ep);
        }
    } else {
        assert!(out.iter().all(|b| *b == 0));
    }
}
/// Two routers share no word and every valid ID has a bit of its own.
#[kani::proof]
fn trace_id_bits() {
    use crate::Router;
    let any = || {
        let id: u8 = kani::any();
        kani::assume(id > 0 && id < 0x70);
        let router = if kani::any() {
            Router::Apps
        } else {
            Router::Modem
        };
        (router, id)
    };
    let (a, b) = (any(), any());
    let bit = |(r, id): (Router, u8)| r.bit(coresight::TraceId::new(id).unwrap());
    assert!(bit(a).0 < 8);
    assert_eq!(bit(a) == bit(b), a == b);
}
