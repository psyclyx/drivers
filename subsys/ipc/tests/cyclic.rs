//! Mapped ring observations permit peer movement and reject stale producers.
use hw::{BusAddr, Kind, Segment};
use ipc::{
    Cyclic,
    cyclic::{Flow, Snapshot},
};
use ipc_model::Mapped;
use proptest::prelude::*;
fn output() -> Snapshot {
    Snapshot {
        channel: 2,
        generation: 7,
        flow: Flow::Output,
        buffer: Segment::new(BusAddr(0x4000), 13),
        cursor: 10,
        tx: u32::MAX - 1,
        rx: u32::MAX - 4,
    }
}
#[test]
fn concurrent_consumption_and_stale_publication() {
    let mut ring = Mapped::new(output());
    let port = &mut ring;
    let seen = Cyclic::snapshot(&port).unwrap();
    port.advance(3).unwrap();
    assert_eq!(port.publish(seen, 11), Err(Kind::Invalid));
    port.publish(seen, 8).unwrap();
    let next = port.snapshot().unwrap();
    assert_eq!(
        (next.tx, next.rx, next.cursor, next.pending()),
        (6, u32::MAX - 1, 5, 8)
    );
    assert_eq!(port.publish(seen, 1), Err(Kind::Invalid));
    assert_eq!(port.advance(9), Err(Kind::Invalid));
    assert_eq!(port.snapshot().unwrap(), next);
}
#[test]
fn input_wrap_overwrite_and_nonlocal_writes() {
    let input = Snapshot {
        flow: Flow::Input,
        ..output()
    };
    let mut ring = Mapped::new(input);
    ring.advance(100).unwrap();
    let current = ring.snapshot().unwrap();
    assert_eq!((current.remote(), current.pending()), (98, 103));
    assert!(current.follows(input));
    assert_eq!(current.writable(), None);
    assert_eq!(ring.publish(current, 0), Err(Kind::Invalid));
    assert!(!current.follows(Snapshot { rx: 7, ..input }));
}
#[test]
fn wrong_owner_cursor_and_failed_commit() {
    let mut ring = Mapped::new(output());
    let s = ring.snapshot().unwrap();
    for stale in [
        Snapshot {
            flow: Flow::Input,
            ..s
        },
        Snapshot {
            buffer: Segment::new(BusAddr(7), s.buffer.len),
            ..s
        },
        Snapshot {
            buffer: Segment::new(s.buffer.addr, 12),
            ..s
        },
        Snapshot { cursor: 11, ..s },
        Snapshot {
            tx: s.tx.wrapping_sub(1),
            ..s
        },
        Snapshot {
            rx: s.rx.wrapping_add(1),
            ..s
        },
    ] {
        assert!(!s.follows(stale));
        assert_eq!(ring.publish(stale, 1), Err(Kind::Invalid));
    }
    ring.publish_error = Some(Kind::Gone);
    assert_eq!(ring.publish(s, 1), Err(Kind::Gone));
    assert_eq!(ring.snapshot(), Ok(s));
    ring.snapshot_error = Some(Kind::Device);
    assert_eq!(ring.snapshot(), Err(Kind::Device));
}
#[test]
fn windows_and_counter_limits() {
    for bad in [
        Snapshot {
            cursor: 13,
            ..output()
        },
        Snapshot {
            buffer: Segment::new(BusAddr(0), 0),
            ..output()
        },
        Snapshot {
            buffer: Segment::new(BusAddr(u64::MAX - 12), 13),
            ..output()
        },
        Snapshot { rx: 0, ..output() },
    ] {
        assert!(!bad.valid());
        assert_eq!(bad.advanced(0), None);
        assert_eq!(Mapped::new(bad).snapshot(), Err(Kind::Invalid));
    }
}
proptest! {
    #[test]
    fn bytes_and_cursor_are_independent(cap in 1..=u32::MAX, cursor in any::<u32>(), tx in any::<u32>(), bytes in any::<u32>()){
        let s=Snapshot{cursor:cursor%cap,buffer:Segment::new(BusAddr(0),cap),tx,rx:tx,..output()};
        let next=s.advanced(bytes);
        prop_assert_eq!(next.is_some(),bytes<=cap);
        if let Some(n)=next {
            prop_assert_eq!(n.pending(),bytes);
            prop_assert_eq!(u64::from(n.cursor),(u64::from(s.cursor)+u64::from(bytes))%u64::from(cap));
            prop_assert_eq!(n.writable(),Some(cap-bytes));
        }
    }
}

#[test]
fn physical_identity_alone_cannot_authorize_a_publication() {
    let seen = output();
    for moved in [
        Snapshot { channel: 5, ..seen },
        Snapshot {
            generation: 8,
            ..seen
        },
    ] {
        let mut io = Mapped::new(moved);
        assert_eq!(io.publish(seen, 2), Err(Kind::Invalid));
        assert_eq!(io.snapshot().unwrap(), moved);
        io.publish(moved, 2).unwrap();
        assert_eq!(io.snapshot().unwrap(), moved.advanced(2).unwrap());
    }
}
