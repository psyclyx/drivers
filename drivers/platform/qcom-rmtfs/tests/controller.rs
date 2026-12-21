//! Authorized requests, VM handshakes and backing-store jobs.
mod common;
use common::{BOUND, CFG, OPEN, PEER, REFUSED, allocate, fixture, io, volumes, world};
use core::num::NonZeroU8;
use hw::{BusAddr, Kind, NopHal, dma::HostDma, time::us};
use ipc_model::Socket;
use proptest::prelude::*;
use qcom_rmtfs::{
    Access, Buffer, Config, Controller, Error, Fault, Invalid, Operation, Progress, Resolution,
    Sharing, Slot, State, Wait, Window,
};
use qcom_rmtfs_model::{Disk, packet};
use qmi::{
    Message,
    rmtfs::{
        self as wire,
        Direction::{Read, Write},
        Entry, MAX_REQUEST, Request, Response, SECTOR,
    },
};
use qrtr::Address;
#[test]
fn guarded_grant_open_allocate_and_return() {
    fixture!(r);
    assert_eq!(r.c.state(), State::Attached);
    assert_eq!(r.c.window().offset(), 4096);
    assert_eq!(u64::from(r.base), r.allocation.0 + 4096);
    assert_eq!(r.service(), Err(Error::Invalid(Invalid::State)));
    r.start().unwrap();
    assert!(r.monitor.active);
    assert_eq!(r.start(), Err(Error::Invalid(Invalid::State)));
    r.clean();
    assert_eq!(r.run(allocate(512)), REFUSED);
    assert_eq!(r.run(OPEN), Response::Opened(0));
    assert_eq!(r.run(OPEN), Response::Opened(0));
    assert_eq!(r.stop(), Err(Error::Invalid(Invalid::State)));
    assert_eq!(r.run(allocate(4096)), Response::Buffer(u64::from(r.base)));
    assert_eq!(r.run(allocate(4097)), REFUSED);
    assert_eq!(r.run(allocate(0)), REFUSED);
    assert_eq!(r.c.slot(0).unwrap().allocated(), Some(4096));
    assert_eq!(r.run(Request::Close(0)), Response::Done);
    assert_eq!(r.c.slot(0).unwrap().allocated(), None);
    assert_eq!(r.run(Request::Close(0)), REFUSED);
    r.seed(0, 0x3b);
    r.stop().unwrap();
    assert_eq!(r.c.state(), State::Stopped);
    r.clean();
    assert!(!r.monitor.active);
    assert_eq!(r.monitor.assignments.len(), 2);
    r.start().unwrap();
    r.stop().unwrap();
    let (data, _) = r.c.into_buffer().ok().unwrap().into_parts();
    drop(data);
}
#[test]
fn scattered_writes_sync_once_then_gathered_reads() {
    fixture!(r);
    r.start().unwrap();
    assert_eq!(r.run(OPEN), Response::Opened(0));
    let entries = [r.entry(3, 1400, 2), r.entry(15, 0, 1)];
    r.seed(1400, 0xca);
    r.seed(1912, 0x11);
    r.seed(0, 0xed);
    r.submit(io(0, Write, &entries, false));
    for _ in 0..3 {
        assert_eq!(r.service(), Ok(Progress::More));
        assert_eq!(r.data, [0; SECTOR]);
    }
    assert_eq!(r.c.state(), State::Work);
    assert!(r.socket.outgoing.is_empty());
    let Progress::Replied(d) = r.service().unwrap() else {
        panic!()
    };
    assert_eq!(r.receive(d), Response::Done);
    assert!(r.disk.history.iter().map(|j| j.operation).eq([
        Operation::Write(3),
        Operation::Write(4),
        Operation::Write(15),
        Operation::Sync
    ]));
    assert_eq!(r.disk.volumes[0][15], [0xed; SECTOR]);
    let entries = [r.entry(3, 512, 2), r.entry(15, 3584, 1)];
    assert_eq!(r.run(io(0, Read, &entries, true)), Response::Done);
    assert_eq!(r.payload(512), [0xca; SECTOR]);
    assert_eq!(r.payload(1024), [0x11; SECTOR]);
    assert_eq!(r.payload(3584), [0xed; SECTOR]);
    assert_eq!(r.disk.history.last().unwrap().operation, Operation::Sync);
    assert!(r.disk.history[4..].iter().all(|j| j.force));
    r.c.disconnect(r.s).unwrap();
    r.clean();
    r.stop().unwrap();
}
#[test]
fn exact_identifiers_and_read_only_profiles() {
    fixture!(r);
    r.start().unwrap();
    for name in [b"cf".as_slice(), b"cfg2", b"CFG", b"/cfg"] {
        assert_eq!(r.run(Request::Open(name)), REFUSED);
    }
    let entries = [r.entry(1, 0, 1)];
    assert_eq!(r.run(io(1, Read, &entries, false)), REFUSED);
    assert_eq!(r.run(Request::Open(b"cfg")), Response::Opened(1));
    assert_eq!(r.run(io(1, Write, &entries, false)), REFUSED);
    assert_eq!(r.run(io(1, Write, &[], true)), REFUSED);
    assert_eq!(r.run(io(u32::MAX, Read, &entries, true)), REFUSED);
    assert_eq!(r.run(Request::DeviceError(0)), REFUSED);
    assert_eq!(r.disk.history.len(), 0);
    r.disk.volumes[1][1].fill(0x71);
    assert_eq!(r.run(io(1, Read, &entries, false)), Response::Done);
    assert_eq!(r.payload(0), [0x71; SECTOR]);
    assert_eq!(r.disk.history.len(), 1);
    assert_eq!(r.disk.history[0].caller, 1);
}
#[test]
fn strict_extent_limit_enforced_before_the_first_write() {
    fixture!(
        r,
        Config {
            require_allocation: true,
            ..CFG
        }
    );
    r.start().unwrap();
    r.run(OPEN);
    let first = r.entry(1, 0, 1);
    assert_eq!(r.run(io(0, Write, &[first], false)), REFUSED);
    r.run(allocate(1024));
    for bad in [
        r.entry(0, 513, 1),
        r.entry(16, 0, 1),
        r.entry(15, 0, 2),
        r.entry(1, 0, 0),
        r.entry(u32::MAX, 0, 2),
        r.entry(1, 0, u32::MAX),
        Entry {
            address: r.base - 1,
            ..first
        },
        Entry {
            address: u32::MAX,
            ..first
        },
    ] {
        assert_eq!(r.run(io(0, Write, &[first, bad], true)), REFUSED);
        assert_eq!(r.disk.history.len(), 0);
    }
    assert_eq!(
        r.run(io(0, Write, &[first, r.entry(0, 512, 1)], false)),
        Response::Done
    );
}
#[test]
fn failure_stops_vector_and_records_the_first_status() {
    fixture!(r);
    r.start().unwrap();
    r.run(OPEN);
    let entries = [r.entry(0, 0, 3), r.entry(6, 2000, 1)];
    r.seed(0, 0x42);
    r.seed(512, 0xab);
    let failure = |v| Err(NonZeroU8::new(v).unwrap());
    r.disk.results.extend([Ok(()), failure(7), failure(11)]);
    assert_eq!(r.run(io(0, Write, &entries, false)), REFUSED);
    assert!(r.disk.history.iter().map(|j| j.operation).eq([
        Operation::Write(0),
        Operation::Write(1),
        Operation::Sync
    ]));
    assert_eq!(r.disk.volumes[0][0], [0x42; SECTOR]);
    assert_eq!(r.disk.volumes[0][1], [0; SECTOR]);
    assert_eq!(r.run(Request::DeviceError(0)), Response::Device(7));
    r.disk.results.push_back(failure(17));
    assert_eq!(r.run(io(0, Read, &entries, false)), REFUSED);
    assert_eq!(r.c.slot(0).unwrap().status(), 17);
    assert_eq!(r.payload(512), [0xab; SECTOR]);
    assert_eq!(r.run(io(0, Read, &entries, false)), Response::Done);
    assert_eq!(r.run(Request::DeviceError(0)), Response::Device(0));
    r.disk.results.push_back(failure(6));
    assert_eq!(r.run(io(0, Write, &[], true)), REFUSED);
    assert_eq!(r.c.slot(0).unwrap().status(), 6);
}
#[test]
fn force_sync_callers_and_empty_vectors() {
    fixture!(r);
    r.start().unwrap();
    r.run(OPEN);
    for ids in [&[][..], &[0, 0], &[1], &[0, 3]] {
        assert_eq!(
            r.s.run(r.c.force_sync(&mut r.socket, r.s, ids)),
            Err(Error::Invalid(Invalid::Caller))
        );
    }
    r.run(Request::Open(b"cfg"));
    r.s.run(r.c.force_sync(&mut r.socket, r.s, &[1, 0]))
        .unwrap();
    let (to, bytes) = r.socket.outgoing.pop_front().unwrap();
    assert_eq!(to, PEER);
    let callers = wire::sync_callers(Message::parse(&bytes).unwrap()).unwrap();
    assert!(callers.iter().eq([1, 0]));
    assert_eq!(r.run(io(1, Read, &[], false)), Response::Done);
    assert_eq!(r.disk.history.len(), 0);
    assert_eq!(r.run(io(1, Read, &[], true)), Response::Done);
    assert_eq!(r.disk.history[0].operation, Operation::Sync);
    assert_eq!(r.run(io(0, Write, &[], false)), Response::Done);
    assert_eq!(r.disk.history[1].operation, Operation::Sync);
}
#[test]
fn cancelled_job_requires_confirmed_completion() {
    fixture!(r);
    r.start().unwrap();
    r.run(OPEN);
    r.seed(0, 0xaa);
    r.submit(io(0, Write, &[r.entry(3, 0, 2)], false));
    r.disk.latency = us(50);
    assert!(
        r.s.run_within(
            us(5),
            r.c.service(&mut r.socket, &mut r.disk, r.s, &mut r.rx, &mut r.data)
        )
        .is_none()
    );
    let (job, outcome) = r.disk.completed.unwrap();
    assert_eq!(r.c.pending(), Some(job));
    assert_eq!(r.disk.volumes[0][3], [0xaa; SECTOR]);
    assert_eq!(r.service(), Err(Error::Invalid(Invalid::State)));
    assert_eq!(r.c.disconnect(r.s), Err(Error::Invalid(Invalid::State)));
    assert_eq!(r.c.complete(r.s, job, &r.data, outcome), Ok(false));
    let next = r.c.begin(r.s, &mut r.data).unwrap();
    assert_eq!(next.operation, Operation::Write(4));
    assert_eq!(
        r.c.complete(r.s, job, &r.data, outcome),
        Err(Error::Invalid(Invalid::Job))
    );
    assert_eq!(r.c.pending(), Some(next));
    assert_eq!(r.c.complete(r.s, next, &r.data, Ok(())), Ok(false));
    let Progress::Replied(d) = r.service().unwrap() else {
        panic!()
    };
    assert_eq!(r.receive(d), Response::Done);
    assert_eq!(r.disk.history.len(), 2);
}
#[test]
fn transport_busy_preserves_commit_and_exact_duplicates_do_not_rewrite() {
    fixture!(r);
    r.start().unwrap();
    r.run(OPEN);
    let entries = [r.entry(0, 0, 1)];
    let request = io(0, Write, &entries, false);
    r.seed(0, 1);
    r.submit(request);
    let original = r.socket.incoming[0].clone();
    assert_eq!(r.service(), Ok(Progress::More));
    r.socket.busy = 100;
    assert!(matches!(
        r.service(),
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    assert_eq!(r.c.state(), State::Reply);
    r.socket.busy = 0;
    r.socket.fault = Some(Kind::Device);
    assert_eq!(
        r.service(),
        Err(Error::Device(Fault::Transport(Kind::Device)))
    );
    let Progress::Replied(d) = r.service().unwrap() else {
        panic!()
    };
    assert_eq!(r.receive(d), Response::Done);
    r.seed(0, 2);
    r.socket.incoming.push_back(original);
    let Progress::Replied(replay) = r.service().unwrap() else {
        panic!()
    };
    assert!(replay.replayed);
    assert_eq!(r.receive(replay), Response::Done);
    assert_eq!(r.disk.history.len(), 2);
    assert_eq!(r.disk.volumes[0][0], [1; SECTOR]);
    let other = packet(
        io(0, Write, &[r.entry(2, 0, 1)], false),
        d.request.transaction,
    );
    r.socket.incoming.push_back((PEER, other));
    assert_eq!(r.service(), Ok(Progress::More));
    assert_eq!(r.disk.volumes[0][2], [2; SECTOR]);
}
#[test]
fn sender_checks_and_session_rebind() {
    fixture!(r);
    r.start().unwrap();
    let next = Address {
        port: PEER.port + 1,
        ..PEER
    };
    assert!(r.socket.post(next, &packet(OPEN, 7)).unwrap());
    assert_eq!(r.service(), Err(Error::Invalid(Invalid::Peer)));
    assert!(!r.c.slot(0).unwrap().opened());
    assert!(r.socket.outgoing.is_empty());
    r.run(OPEN);
    assert_eq!(r.c.rebind(next), Err(Error::Invalid(Invalid::State)));
    r.seed(0, 2);
    r.c.disconnect(r.s).unwrap();
    r.clean();
    r.c.rebind(next).unwrap();
    assert_eq!(r.c.config().peer, next);
    assert_eq!(r.run(OPEN), Response::Opened(0));
}
#[test]
fn malformed_payloads_unrecognized_headers_and_timeout() {
    fixture!(r);
    r.start().unwrap();
    assert_eq!(r.service(), Ok(Progress::Idle));
    assert!(matches!(
        r.s.run(r.c.wait_request(&mut r.socket, r.s, &mut r.rx, BOUND)),
        Err(Error::Timeout {
            waiting_for: Wait::Request,
            ..
        })
    ));
    assert_eq!(
        r.c.accept(&mut r.socket, r.s, &mut [0; 3]),
        Err(Error::Invalid(Invalid::Storage))
    );
    for bytes in [&[1, 2][..], &[2, 0, 0, 1, 0, 0, 0]] {
        r.socket.post(PEER, bytes).unwrap();
        assert_eq!(r.service(), Err(Error::Invalid(Invalid::Message)));
    }
    let mut bad = packet(OPEN, 8);
    bad.pop();
    r.socket.post(PEER, &bad).unwrap();
    let Progress::Replied(d) = r.service().unwrap() else {
        panic!()
    };
    assert_eq!(r.receive(d), Response::Refused(wire::MALFORMED));
    assert!(!r.c.slot(0).unwrap().opened());
}
#[test]
fn uncertain_grants_require_resolution_and_reject_reentry() {
    fixture!(r);
    r.monitor.latency = us(50);
    assert!(
        r.s.run_within(us(5), r.c.start(&mut r.monitor, r.s))
            .is_none()
    );
    assert_eq!(r.c.state(), State::Sharing);
    assert!(!r.monitor.active);
    assert_eq!(r.start(), Err(Error::Invalid(Invalid::State)));
    r.c.resolve(r.s, Resolution::Unchanged).unwrap();
    assert_eq!(r.c.state(), State::Stopped);
    r.monitor.lose = true;
    assert_eq!(r.start(), Err(Error::Device(Fault::Monitor(Kind::Timeout))));
    assert!(r.monitor.active);
    r.c.resolve(r.s, Resolution::Applied).unwrap();
    assert_eq!(r.c.state(), State::Ready);
    r.monitor.monitor.status(7);
    assert_eq!(r.stop(), Err(Error::Device(Fault::Assign(7))));
    assert_eq!(r.c.state(), State::Returning);
    assert!(r.monitor.active);
    r.c.resolve(r.s, Resolution::Unchanged).unwrap();
    r.monitor.lose = true;
    assert_eq!(r.stop(), Err(Error::Device(Fault::Monitor(Kind::Timeout))));
    assert!(!r.monitor.active);
    r.c.resolve(r.s, Resolution::Applied).unwrap();
    assert_eq!(r.c.state(), State::Stopped);
    assert_eq!(
        r.c.resolve(r.s, Resolution::Applied),
        Err(Error::Invalid(Invalid::State))
    );
}
#[test]
fn missing_monitor_keeps_active_buffer_owned() {
    fixture!(r);
    r.start().unwrap();
    r.monitor.monitor.vanish();
    assert_eq!(r.stop(), Err(Error::Gone));
    assert!(r.monitor.active);
    let Err(mut c) = r.c.into_buffer() else {
        panic!()
    };
    c.resolve(r.s, Resolution::Unchanged).unwrap();
    assert_eq!(c.state(), State::Ready);
    assert!(c.into_buffer().is_err());
}
#[test]
fn guarded_range_and_scratch_validation() {
    for (base, len, guards) in [
        (4096, 8192, true),
        (1, 4096, false),
        (0, 512, false),
        (u64::MAX - 4095, 4096, false),
        (0xffff_f000, 8192, false),
    ] {
        assert_eq!(Window::new(base, len, guards), None);
    }
    let last = Window::new(0xffff_f000, 4096, false).unwrap();
    assert_eq!(
        last.locate(
            Entry {
                address: 0xffff_fe00,
                sector: 0,
                count: 1
            },
            4096
        ),
        Some(3584)
    );
    for (start, len, sharing) in [
        (0x1000, 256, Sharing::Modem),
        (0x3000, 256, Sharing::Modem),
        (0x4000, 192, Sharing::Navigation),
        (0x4001, 256, Sharing::Modem),
    ] {
        let data = HostDma::new([0; 3 * 4096], BusAddr(0x1000));
        let scratch = HostDma::new(vec![0u8; len], BusAddr(start));
        assert!(matches!(
            Buffer::new(data, scratch, true, sharing),
            Err(Error::Invalid(Invalid::Memory))
        ));
    }
}
#[test]
fn table_and_workspace_validation() {
    let s = world();
    let buffer =
        || Buffer::new(s.alloc(4096, 4096), s.alloc(192, 64), false, Sharing::Modem).unwrap();
    let mut cache = [0; MAX_REQUEST];
    for mut slots in [
        vec![],
        vec![Slot::new(b"", 1, Access::ReadOnly)],
        vec![Slot::new(b"a", 0, Access::ReadOnly)],
        vec![
            Slot::new(b"a", 1, Access::ReadOnly),
            Slot::new(b"a", 1, Access::ReadWrite),
        ],
    ] {
        assert!(matches!(
            Controller::new(buffer(), &mut slots, &mut cache, CFG),
            Err(Error::Invalid(Invalid::Config))
        ));
    }
    assert!(matches!(
        Controller::new(buffer(), &mut volumes(), &mut cache[..MAX_REQUEST - 1], CFG),
        Err(Error::Invalid(Invalid::Storage))
    ));
}
#[test]
fn future_sizes_and_send() {
    let memory = Buffer::new(
        HostDma::new([0u8; 4096], BusAddr(0x1000)),
        HostDma::new([0u8; 192], BusAddr(0x2000)),
        false,
        Sharing::Modem,
    )
    .unwrap();
    let mut slots = volumes();
    let mut cache = [0; MAX_REQUEST];
    let mut c = Controller::new(memory, &mut slots, &mut cache, CFG).unwrap();
    let mut monitor = scm_model::Model::default();
    let mut socket = Socket::new(1, MAX_REQUEST);
    let mut disk = Disk::new(&[16, 2]);
    let mut rx = [0; MAX_REQUEST];
    let mut data = [0; SECTOR];
    {
        let f = c.start(&mut monitor, &NopHal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.wait_request(&mut socket, &NopHal, &mut rx, BOUND);
        hw::testing::assert_send(&f);
        println!("wait_request {}", size_of_val(&f));
    }
    {
        let f = c.service(&mut socket, &mut disk, &NopHal, &mut rx, &mut data);
        hw::testing::assert_send(&f);
        println!("service {}", size_of_val(&f));
    }
    {
        let f = c.force_sync(&mut socket, &NopHal, &[0]);
        hw::testing::assert_send(&f);
        println!("force_sync {}", size_of_val(&f));
    }
    {
        let f = c.flush(&mut socket, &NopHal);
        hw::testing::assert_send(&f);
        println!("flush {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut monitor, &NopHal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
#[test]
fn largest_request_advances_every_entry() {
    fixture!(r);
    r.start().unwrap();
    r.run(OPEN);
    let mut entries = [r.entry(0, 0, 1); 255];
    for (i, e) in entries.iter_mut().enumerate() {
        e.sector = (i % 16) as u32;
    }
    r.disk.volumes[0][14].fill(0xab);
    let request = io(0, Read, &entries, false);
    assert_eq!(packet(request, 31).len(), MAX_REQUEST);
    assert_eq!(r.run(request), Response::Done);
    assert_eq!(r.disk.history.len(), 255);
    assert_eq!(r.payload(0), [0xab; SECTOR]);
}

proptest! {
    #[test]
    fn translated_extents_never_hit_guards(offset in 0u32..15000,count in 0u32..32,limit in 0u32..8192){
        let w=Window::new(4096,12288,true).unwrap();
        let e=Entry{address:4096+offset,sector:0,count};
        let expected=offset>=4096&&count!=0&&limit<=4096&&offset+count*512<=4096+limit;
        prop_assert_eq!(w.locate(e,limit),expected.then_some(offset as usize));
    }
}

#[test]
fn withdrawal_during_read_never_publishes_a_sector_to_new_firmware() {
    fixture!(r);
    r.start().unwrap();
    r.run(OPEN);
    r.seed(0, 0xa1);
    r.submit(io(0, Read, &[r.entry(0, 0, 2)], false));
    assert!(r.c.accept(&mut r.socket, r.s, &mut r.rx).unwrap());
    let job = r.c.begin(r.s, &mut r.data).unwrap();
    r.c.lost(r.s);
    assert!(r.c.retired());
    assert!(r.c.disconnect(r.s).is_err());
    assert_eq!(r.c.pending(), Some(job));
    r.data.fill(0x56);
    assert_eq!(r.c.complete(r.s, job, &r.data, Ok(())), Ok(true));
    assert_eq!(r.payload(0), [0xa1; SECTOR]);
    assert_eq!(r.service(), Err(Error::Gone));
    assert_eq!(r.socket.outgoing.len(), 0);
    r.c.disconnect(r.s).unwrap();
    assert!(!r.c.retired());
    assert_eq!(r.payload(0), [0; SECTOR]);
    r.stop().unwrap();
}

#[test]
fn interrupted_unstarted_vector_preserves_required_sync_only() {
    for (direction, force, needs_sync) in [
        (Read, false, false),
        (Read, true, true),
        (Write, false, true),
    ] {
        fixture!(r);
        r.start().unwrap();
        r.run(OPEN);
        r.submit(io(0, direction, &[r.entry(0, 0, 1)], force));
        assert!(r.c.accept(&mut r.socket, r.s, &mut r.rx).unwrap());
        r.c.lost(r.s);
        r.c.lost(r.s);
        if needs_sync {
            let job = r.c.begin(r.s, &mut r.data).unwrap();
            assert_eq!(job.operation, Operation::Sync);
            assert_eq!(r.c.complete(r.s, job, &r.data, Ok(())), Ok(true));
        } else {
            assert!(r.c.begin(r.s, &mut r.data).is_err());
        }
        assert_eq!(r.c.state(), State::Reply);
        assert_eq!(r.s.run(r.c.flush(&mut r.socket, r.s)), Err(Error::Gone));
        r.c.disconnect(r.s).unwrap();
        r.stop().unwrap();
    }
}

#[test]
fn boot_change_on_reply_does_not_send_or_cache_a_stale_owner() {
    fixture!(r);
    r.start().unwrap();
    r.submit(OPEN);
    assert!(r.c.accept(&mut r.socket, r.s, &mut r.rx).unwrap());
    let mut fresh = ipc_model::Boot::new(&mut r.socket, 0);
    assert_eq!(r.s.run(r.c.flush(&mut fresh, r.s)), Err(Error::Gone));
    assert_eq!(fresh.port.outgoing.len(), 0);
    assert!(r.c.slot(0).unwrap().opened());
    r.c.disconnect(r.s).unwrap();
    assert!(!r.c.slot(0).unwrap().opened());
    fresh.port.post(PEER, &packet(OPEN, 1)).unwrap();
    assert!(r.c.accept(&mut fresh, r.s, &mut r.rx).unwrap());
    let reply = r.s.run(r.c.flush(&mut fresh, r.s)).unwrap();
    assert_eq!(reply.response, Response::Opened(0));
    assert!(!reply.replayed);
    r.c.disconnect(r.s).unwrap();
    r.stop().unwrap();
}
