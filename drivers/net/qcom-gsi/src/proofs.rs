//! Transfer encodings, ownership bounds and register-field proofs.
use crate::{
    Channel, ChannelKind, Detected, Part, Remote, RemoteOp,
    offload::{Wdi2, WifiRx, Xdci},
    wire::{self, Event},
};
use hw::{BusAddr, Segment};

#[kani::proof]
fn geometry() {
    let addr: u64 = kani::any();
    let exponent: u8 = kani::any();
    kani::assume(exponent < 32);
    let len = 1u32 << exponent;
    let s = Segment::new(BusAddr(addr), len);
    if wire::ring(s) {
        assert!((5..20).contains(&exponent));
        assert!(s.end() > addr);
        assert_eq!(addr >> 32, (s.end() - 1) >> 32);
        assert_eq!(addr & (u64::from(len) - 1), 0);
    }
}
#[kani::proof]
fn producer_index() {
    let base: u32 = kani::any();
    let addr: u32 = kani::any();
    let count: u32 = kani::any();
    if let Some(i) = wire::index(addr, base, count) {
        assert!(i < count);
        assert_eq!(base + 16 * i, addr);
    }
}
#[kani::proof]
fn gpi_encoding() {
    let s = Segment::new(BusAddr(kani::any()), kani::any());
    let last: bool = kani::any();
    let receive: bool = kani::any();
    let irq: bool = kani::any();
    if let Ok(t) = Part::Data(s).gpi(last, receive, irq) {
        assert_eq!(t.0[0], s.addr.0);
        assert_eq!(t.0[1] as u32, s.len);
        assert_eq!(t.0[1] >> 48, 2);
        assert_eq!((t.0[1] >> 32) & 1, u64::from(!last));
        assert_eq!((t.0[1] >> 41) & 1, u64::from(last));
        assert_eq!((t.0[1] >> 42) & 1, u64::from(last && !irq));
        assert!(s.end() > s.addr.0);
        assert!(!receive || last);
    }
}
#[kani::proof]
fn gci_encoding() {
    let s = Segment::new(BusAddr(kani::any()), kani::any());
    let tag: u64 = kani::any();
    if let Ok(t) = Part::Data(s).gci(tag) {
        assert_eq!(t.0[0] & (wire::GCI_LIMIT - 1), s.addr.0);
        assert_eq!(t.0[0] >> 48, u64::from(s.len));
        assert_eq!(t.0[1] & wire::COOKIE, tag);
        assert_eq!(t.0[1] >> 48, 8);
        assert!(s.end() <= wire::GCI_LIMIT);
    }
}
#[kani::proof]
#[kani::unwind(17)]
fn event_layout() {
    let src: [u8; 16] = kani::any();
    let pos: usize = kani::any();
    if let Ok(e) = Event::decode(&src, pos) {
        assert_eq!(pos, 0);
        assert_eq!(e.channel, src[15]);
        assert_eq!(e.code as u8, src[11]);
        assert_eq!(e.length, u16::from_le_bytes([src[8], src[9]]));
        assert_eq!(e.vector.is_some(), src[14] == wire::GCI);
        if let Some(id) = e.vector {
            assert!(id <= 4 && e.reference <= wire::COOKIE);
        }
    }
}
#[kani::proof]
fn remote_selectors() {
    let r = Remote {
        ee: kani::any(),
        channel: kani::any(),
        op: RemoteOp::DisableFlow,
        secondary: kani::any(),
    };
    if let Some(raw) = r.encode() {
        assert_eq!((raw >> 10) & 15, u32::from(r.ee));
        assert_eq!((raw >> 5) & 31, u32::from(r.channel));
        assert_eq!(raw >> 24, u32::from(r.secondary));
        assert_eq!(raw & 31, 4);
    }
    let param: u32 = kani::any();
    if let Some(cap) = Detected::decode(param, 0) {
        assert!((1..32).contains(&cap.channels) && (1..32).contains(&cap.events));
    }
}
#[kani::proof]
fn channel_context() {
    let ch = Channel::new(kani::any(), ChannelKind::Transmit, kani::any());
    let ring: u8 = kani::any();
    let count: u32 = kani::any();
    if ch.valid(count) {
        assert!(ch.id < 32 && ch.tlvs <= 64 && ch.tlvs > 0);
        assert!(u32::from(ch.tlvs) <= count);
        if let Ok(v) = ch.context(ring) {
            assert_eq!((v >> 14) & 31, u32::from(ring));
            assert_eq!(v & 15, 10);
            assert_eq!(v >> 24, 16);
        }
    }
}
#[kani::proof]
fn xdci_link() {
    let x = Xdci {
        trbs: Segment::new(BusAddr(kani::any()), kani::any()),
        producer: false,
        command: BusAddr(kani::any()),
        count: BusAddr(kani::any()),
        resource: kani::any(),
        kilobytes: kani::any(),
    };
    if let Some(words) = x.scratch() {
        assert_eq!((words[0] >> 20) & 127, u32::from(x.resource));
        assert_eq!(words[0] >> 27, u32::from(x.kilobytes));
        assert_eq!(words[0] as u16, (x.trbs.end() - 16) as u16);
        assert_eq!(
            u64::from(words[1]) | (u64::from(words[2]) << 32),
            x.command.0
        );
    }
}
#[kani::proof]
fn wifi_update() {
    let metadata: u16 = kani::any();
    let mux: u8 = kani::any();
    let rx = WifiRx {
        read_index: BusAddr(64),
        metadata,
        mux,
    };
    let w = Wdi2 {
        transfers: Segment::new(BusAddr(4096), 256),
        events: Segment::new(BusAddr(8192), 128),
        write_index: BusAddr(20),
        rx: Some(rx),
        moderation: kani::any(),
    };
    if let Some(words) = w.scratch() {
        assert_eq!(words[2] >> 16, u32::from(metadata));
        assert_eq!((words[2] >> 5) & 255, u32::from(mux));
        assert!((words[2] & 31) <= 16);
    }
}
/// Every 2.11 context field reaches its 5.x position and no other bit is set.
#[kani::proof]
fn wide_contexts() {
    use crate::{
        Version,
        regs::{ChannelContext, EventContext},
    };
    let kind: u32 = kani::any();
    let event: u32 = kani::any();
    let size: u32 = kani::any();
    let len: u32 = kani::any();
    let out: bool = kani::any();
    kani::assume(kind < 16 && event < 32 && size < 256 && len < 1 << 20);
    let c = ChannelContext(0)
        .with(ChannelContext::PROTOCOL, kind & 7)
        .with(ChannelContext::MSB, kind >> 3)
        .with(ChannelContext::DIRECTION, u32::from(out))
        .with(ChannelContext::EVENT, event)
        .with(ChannelContext::SIZE, size);
    assert_eq!(Version::V2_11.channel(c, len), [c.0, len]);
    let [a, b] = Version::V5.channel(c, len);
    assert_eq!(a, kind | u32::from(out) << 7 | size << 24);
    assert_eq!(b, len | event << 24);
    let e = EventContext(0)
        .with(EventContext::PROTOCOL, kind)
        .with(EventContext::INTERRUPT, u32::from(out))
        .with(EventContext::SIZE, size);
    assert_eq!(Version::V2_11.event(e), e.0);
    assert_eq!(Version::V5.event(e), a);
}
#[kani::proof]
fn wide_remote_selectors() {
    let r = Remote {
        ee: kani::any(),
        channel: kani::any(),
        op: RemoteOp::EnableFlow,
        secondary: kani::any(),
    };
    if let Some(raw) = crate::Version::V5.generic(r) {
        assert_eq!((raw >> 13) & 15, u32::from(r.ee));
        assert_eq!((raw >> 5) & 255, u32::from(r.channel));
        assert_eq!(raw >> 24, u32::from(r.secondary));
        assert_eq!(raw & 31, 3);
        assert_eq!(raw >> 17 & 127, 0);
    }
    if let Some(cap) = Detected::decode_v5(kani::any(), kani::any(), 0) {
        assert!(cap.channels != 0 && cap.events != 0);
    }
}
