//! Flow-control arithmetic and bounded lifecycle transitions.
use crate::{
    Config, Control, Credit, Direction, Format, Key,
    flow::{Active, End, Task, Update},
};
use hw::{Instant, time::ms};
use qmap::{Mode, dfc::Grant};
use qmi::data::Endpoint;
const KEY: Key = Key { mux: 4, bearer: 8 };
const MAP: Config = Config {
    control: Control::Map(Endpoint {
        kind: 4,
        interface: 11,
    }),
    ..Config::LINUX
};
#[kani::proof]
fn negotiated_geometry() {
    let up = Direction {
        mode: Mode::V5,
        bytes: kani::any(),
        datagrams: kani::any(),
    };
    let f = Format {
        up,
        down: up,
        alignment: kani::any(),
    };
    if f.validate().is_ok() {
        assert!(up.bytes >= 28 && up.datagrams > 0);
        assert!(f.alignment.is_power_of_two() && f.alignment <= 64);
    }
}
#[kani::proof]
fn credit_gates() {
    let c = Credit {
        remaining: kani::any(),
        threshold: 0,
        in_flight: 0,
        sequence: 0,
        link: kani::any(),
        switching: kani::any(),
        bidirectional: kani::any(),
    };
    let ack: bool = kani::any();
    if c.allows(ack) {
        assert!(c.link && !c.switching);
        if c.remaining == 0 {
            assert!(c.bidirectional && ack);
        }
    }
}
#[kani::proof]
fn staged_admission() {
    let mut b = Active::new(KEY, MAP);
    let n: u32 = kani::any();
    let previous: u32 = kani::any();
    b.credit.remaining = n;
    b.staged = previous;
    assert_eq!(b.admission(false), previous < n);
    b.commit(MAP.control);
    assert_eq!(b.credit.in_flight, previous);
    assert_eq!(b.credit.remaining, n.saturating_sub(previous));
    assert_eq!(b.staged, 0);
}
#[kani::proof]
fn threshold_report() {
    let mut b = Active::new(KEY, Config::LINUX);
    let bytes: u32 = kani::any();
    b.staged = bytes;
    b.commit(Control::Qmi);
    assert_eq!(b.low.is_some(), bytes >= 16_384);
    assert!(b.disable.is_none());
}
#[kani::proof]
fn deferred_marker() {
    let mut b = Active::new(KEY, MAP);
    let sequence: u16 = kani::any();
    let id: u32 = kani::any();
    let old: u16 = kani::any();
    b.credit.sequence = old;
    let end = End { id, sequence };
    let waiting = b.mark(end);
    assert_eq!(waiting, sequence == old);
    assert!(b.marker.is_none());
    b.staged = kani::any();
    b.commit(MAP.control);
    if waiting && b.credit.remaining == 0 {
        assert_eq!(b.marker, Some(end));
    } else {
        assert!(b.marker.is_none());
    }
}
#[kani::proof]
fn query_correction() {
    let mut b = Active::new(KEY, MAP);
    let sent: u32 = kani::any();
    let received: u32 = kani::any();
    let bytes: u32 = kani::any();
    b.credit.in_flight = sent;
    b.grant(
        MAP,
        Update {
            grant: Grant {
                bytes,
                received: Some(received),
                bidirectional: false,
            },
            sequence: 0xffff,
            query: true,
            switching: false,
            ack: false,
        },
        Instant::ZERO,
    );
    let left = sent.saturating_sub(received);
    assert_eq!(b.credit.in_flight, left);
    assert_eq!(b.credit.remaining, bytes.saturating_sub(left));
    assert_eq!(b.watchdog.is_some(), b.credit.remaining < bytes / 5);
}
#[kani::proof]
fn outstanding_identity() {
    let id: u32 = kani::any();
    let other: u32 = kani::any();
    let mut task = Task::Sent(id, Instant::ZERO);
    assert_eq!(task.matches(other), id == other);
    assert!(!task.expire(Instant::ZERO + ms(999), MAP));
    assert!(task.expire(Instant::ZERO + ms(1000), MAP));
    assert!(!task.matches(id));
}
#[kani::proof]
fn disabled_link_blocks_grant() {
    let mut b = Active::new(KEY, MAP);
    b.link(false, MAP);
    b.grant(
        MAP,
        Update {
            grant: Grant {
                bytes: kani::any(),
                received: None,
                bidirectional: kani::any(),
            },
            sequence: 7,
            query: false,
            switching: false,
            ack: false,
        },
        Instant::ZERO,
    );
    assert!(!b.credit.allows(true) && !b.credit.allows(false));
}

#[kani::proof]
#[kani::unwind(4)]
fn replacement_fails_link_and_resets_both_packet_paths() {
    use crate::{Controller, Error, Interface, Path, State, Tables};
    let h = hw::NopHal::new();
    let mut interfaces = [Interface::new()];
    let mut link = Controller::new(
        Tables {
            interfaces: &mut interfaces,
            bearers: &mut [],
            flows: &mut [],
        },
        Config::LINUX,
    )
    .unwrap();
    let data: Option<u64> = kani::any();
    let control: Option<u64> = kani::any();
    let replacement: Option<u64> = kani::any();
    let path = if kani::any() {
        Path::Data
    } else {
        Path::Control
    };
    let old = if path == Path::Data { data } else { control };
    let d = Direction {
        mode: Mode::Plain,
        bytes: 2048,
        datagrams: 2,
    };
    link.start(
        &h,
        Format {
            up: d,
            down: d,
            alignment: 4,
        },
    )
    .unwrap();
    link.bind_path(&h, Path::Data, data).unwrap();
    link.bind_path(&h, Path::Control, control).unwrap();
    let result = link.bind_path(&h, path, replacement);
    if old == replacement {
        assert!(result.is_ok());
        assert!(link.paths.iter().all(ipc::Binding::bound));
        assert_eq!(link.state(), State::Running);
        assert_eq!(link.generation, 0);
    } else {
        assert!(matches!(result, Err(Error::Gone)));
        assert!(!link.paths.iter().any(ipc::Binding::bound));
        assert_eq!(link.state(), State::Failed);
        assert_eq!(link.generation, 1);
        assert!(link.format().is_none());
    }
}
