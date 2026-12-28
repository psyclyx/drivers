//! Fences, joins, power, resets and crashes against the `SoCCP`.
mod common;
use common::*;
use hw::time::ms;
use hw::{BusAddr, DmaBuffer};
use qcom_hw_fence::{
    Child, Client, Config, Controller, Error, Event, Fault, Invalid, Notice, Owner, RESET, Reset,
    State, Unsupported, Wait,
};
use qcom_hw_fence_model::{BASE, Host, Memory, Ticks};
use sim::Access;

const GONE: Reset = Reset {
    error: RESET,
    release: true,
};
const KEPT: Reset = Reset {
    error: RESET,
    release: false,
};

fn invalid(i: Invalid) -> Error {
    i.into()
}

/// The vendor driver's sizes on the phone, computed by hand from its macros.
#[test]
fn the_phones_memory() {
    let cfg = Config::CANOE;
    let mut w = World::cold(cfg, 1);
    w.f.start(&w.host).unwrap();
    let areas = [
        (GPU, 0x10_3000, 103_424),
        (Client::Display(0), 0x11_d000, 16_832),
        (Client::Display(5), 0x13_6000, 16_832),
        (IPE, 0x1f_1000, 103_424_usize),
        (VPU, 0x20_b000, 103_424),
        (IFE, 0x22_5000, 8448),
    ];
    for (client, at, used) in areas {
        let r = w.f.register(client, false).unwrap();
        let len = used.next_multiple_of(4096);
        assert_eq!((r.offset, r.len), (at, len), "{client:?}");
        assert_eq!(r.bus, BusAddr(BASE.0 + at as u64));
        let queues = if client == IFE { 1 } else { 2 };
        let m = |i: usize| w.host.mem.read_u32_le(at + i * 4);
        let header = [0, len as u32, 64, 192, queues, queues];
        assert_eq!([0, 1, 2, 3, 4, 5].map(m), header);
        assert_eq!([18, 66].map(m), [1, if queues == 2 { 2 } else { m(66) }]);
    }
    assert_eq!(
        cfg.bytes(),
        (0x22_8000 + 64_000_usize).next_multiple_of(4096)
    );
    let no = w.f.register(Client::Validation(0), false);
    assert_eq!(no, Err(Unsupported::Validation.into()));
    let no = w.f.register(Client::Display(6), false);
    assert_eq!(no, Err(invalid(Invalid::Client)));
    let no = w.f.register(GPU, false);
    assert_eq!(no, Err(invalid(Invalid::Registration)));
    w.f.unregister(GPU).unwrap();
    assert!(w.f.register(GPU, false).is_ok());
}

#[test]
fn refused_configurations() {
    let new = |cfg: Config, len| {
        let host = Host::new(&Config::CANOE, 1);
        let mem = Memory::new(len, 1);
        Controller::new(host.frames(), Plain(mem), Ticks::default(), cfg).map(|_| ())
    };
    let good = small(8);
    let len = good.bytes();
    assert_eq!(new(good, len), Ok(()));
    assert_eq!(new(good, len - 1), Err(invalid(Invalid::Memory)));
    let bad = Err(invalid(Invalid::Config));
    for fences in [0, 0x1_0001] {
        assert_eq!(new(Config { fences, ..good }, 1 << 24), bad);
    }
    for (i, clients, entries) in [(0, 2, 8), (1, 33, 8), (2, 60, 8), (3, 1, 1), (4, 1, 0x4000)] {
        let mut cfg = good;
        cfg.shares[i].clients = clients;
        cfg.shares[i].entries = entries;
        assert_eq!(new(cfg, 1 << 26), bad, "{i}");
    }
}

/// The memory alone, without anybody at the other side.
struct Plain(Memory);
impl DmaBuffer for Plain {
    fn bus_addr(&self) -> BusAddr {
        self.0.bus_addr()
    }
    fn len(&self) -> usize {
        self.0.len()
    }
    fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
        self.0.read_bytes(offset, dst);
    }
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        self.0.write_bytes(offset, src);
    }
}
impl qcom_hw_fence::Shared for Plain {
    fn compare_exchange(&self, offset: usize, current: u32, new: u32) -> u32 {
        self.0.compare_exchange(offset, current, new)
    }
}

/// Nothing can be made before the `SoCCP` is there, and it says so in time or
/// not.
#[test]
fn it_starts() {
    let mut w = World::cold(small(16), 5);
    assert_eq!(w.f.started(&w.host), Err(invalid(Invalid::State)));
    assert_eq!(w.f.stopping(&w.host), Err(invalid(Invalid::State)));
    w.f.start(&w.host).unwrap();
    assert_eq!(w.f.start(&w.host), Err(invalid(Invalid::State)));
    let _ = w.f.register(GPU, false).unwrap();
    let no = w.f.create(&w.host, Owner::Client(GPU), 1, 1);
    assert_eq!(no, Err(invalid(Invalid::NotReady)));
    // The vote waits until somebody can hear it.
    w.f.vote(&w.host, true).unwrap();
    assert_eq!(w.f.deadline(), None);
    w.soccp().reboot();
    w.soccp().mute = true;
    w.f.started(&w.host).unwrap();
    assert_eq!(w.f.state(), State::Starting);
    assert_eq!(w.events(), []);
    let until = w.f.deadline().unwrap();
    assert_eq!(until.since(w.host.sim.now()), ms(200));
    w.host.sim.advance(ms(199));
    assert_eq!(w.f.poll(&w.host), Ok(None));
    w.host.sim.advance(ms(1));
    let late = Event::Unanswered(Wait::Boot);
    assert_eq!(w.f.poll(&w.host), Ok(Some(late)));
    assert_eq!(w.f.poll(&w.host), Ok(None));
    // It was only slow.
    let mut hello = [0; 16];
    (hello[0], hello[1]) = (64, 0x100_0003);
    w.soccp().say(&hello);
    w.soccp().mute = false;
    assert_eq!(w.events(), [Event::Ready, Event::Awake(true)]);
    assert!(w.f.is_awake());
    w.clean();
}

/// The register accesses of a start, and nothing else.
#[test]
fn registers() {
    let mut w = World::cold(small(16), 5);
    w.f.start(&w.host).unwrap();
    let frame = |client: usize| 0x30_0000 + client * 0x1000;
    let write = |offset: usize, value: u64| (offset, value);
    let apps = [write(frame(3) + 8, 1), write(frame(3) + 0x14, 24 << 16)];
    let seen = |w: &World| -> Vec<(usize, u64)> {
        let writes = w.host.sim.trace().into_iter().filter_map(|a| match a {
            Access::Write { offset, value, .. } => Some((offset, value)),
            Access::Read { .. } | Access::Fence(_) => None,
        });
        w.host.sim.clear_trace();
        writes.collect()
    };
    assert_eq!(seen(&w), apps);
    let _ = w.f.register(Client::Display(3), false).unwrap();
    let mut display = vec![];
    for signal in 0..6 {
        for sender in [3, 24] {
            display.push(write(frame(21) + 8, 1));
            display.push(write(frame(21) + 0x14, sender << 16 | signal));
        }
    }
    assert_eq!(seen(&w), display);
    let _ = w.f.register(Client::Display(4), false).unwrap();
    let _ = w.f.register(VPU, false).unwrap();
    assert_eq!(seen(&w), []);
}

/// The hardware signals, everybody who waits is told once, and the entry is
/// free after the last reference.
#[test]
fn one_fence_many_waiters() {
    for seed in 1..60 {
        let mut w = World::ready(small(16), seed);
        let a = w.fence(GPU, 1);
        assert!(a.handle() >> 31 == 1 && a.handle() & 0xffff < 16);
        assert_eq!((a.context(), a.seqno()), (100, 1));
        for c in [VPU, IPE, IFE, DISPLAY] {
            assert_eq!(w.wait(c, &a), None);
        }
        assert_eq!(w.f.status(&w.host, &a), Ok(None));
        w.done(GPU, &a, 0);
        w.host.settle();
        assert_eq!(w.f.status(&w.host, &a), Ok(Some(0)));
        for c in [VPU, IPE] {
            assert_eq!(w.read(c), [(a.handle(), 0)]);
        }
        for c in [VPU, IPE, IFE, DISPLAY] {
            assert_eq!(w.rings(c), 1, "{c:?}");
        }
        assert_eq!(w.rings(GPU) + w.rings(Client::Display(0)), 0);
        for _ in 0..5 {
            w.release(a);
        }
        let no = w.f.release(&w.host, a);
        assert_eq!(no, Err(invalid(Invalid::Fence)));
        assert_eq!(w.told, [] as [qcom_hw_fence::Notice; 0]);
        w.clean();
    }
}

/// The client asks after the fact. Each kind is told in its own way.
#[test]
fn a_late_waiter() {
    let mut w = World::ready(small(16), 3);
    let a = w.fence(VPU, 1);
    w.f.set_client_data(&w.host, &a, 5 << 40).unwrap();
    w.done(VPU, &a, 9);
    w.host.settle();
    assert_eq!(w.wait(GPU, &a), Some(9));
    assert_eq!((w.read(GPU).len(), w.rings(GPU)), (0, 0));
    assert_eq!(w.wait(DISPLAY, &a), Some(9));
    assert_eq!((w.read(DISPLAY).len(), w.rings(DISPLAY)), (0, 1));
    assert_eq!(w.wait(IPE, &a), Some(9));
    assert_eq!(w.read(IPE), [(a.handle(), 9)]);
    assert_eq!(w.rings(IPE), 1);
    let own = w.f.wait(&w.host, VPU, &a, |_| ());
    assert_eq!(own, Err(invalid(Invalid::Client)));
    for _ in 0..4 {
        w.release(a);
    }
    w.clean();
}

/// A message holds what the vendor's does, in the same places.
#[test]
fn a_message() {
    let mut w = World::ready(small(16), 3);
    let context = 0x1_2345_6789;
    let a = w.f.create(&w.host, Owner::Native, context, 1 << 33);
    let a = a.unwrap();
    w.f.attach_native(&w.host, &a).unwrap();
    w.f.set_client_data(&w.host, &a, 0x55_0000_0066).unwrap();
    assert_eq!(w.wait(VPU, &a), None);
    let area = w.f.register(VPU, false).err();
    assert_eq!(area, Some(invalid(Invalid::Registration)));
    let told = &mut w.told;
    w.f.native_signalled(&w.host, a, 4, |n| told.push(n))
        .unwrap();
    w.host.settle();
    // The receive queue's data: behind the headers and the transmit queue.
    w.f.unregister(VPU).unwrap();
    let area = w.f.register(VPU, false).unwrap().offset;
    let at = area + 64 + 2 * 192 + 8 * 64;
    let m: Vec<u32> = (0..12)
        .map(|i| w.host.mem.read_u32_le(at + i * 4))
        .collect();
    let head = [64, 0x100_0001, 0x2345_6789, 1, 0, 2, a.handle(), 0];
    assert_eq!(m[..8], head);
    assert_eq!(m[8..], [0, 0, 0x66, 0x55]);
    assert_eq!(w.host.mem.read_u32_le(at + 48), 4);
    assert!(w.host.mem.read_u32_le(at + 52) > 0);
    // Nobody signals it but the kernel, so nothing else holds it.
    w.release(a);
    w.release(a);
    w.clean();
}

/// Fences whose hashes meet find other places, and the same fence is not
/// made twice.
#[test]
fn a_full_table() {
    let mut w = World::ready(small(8), 3);
    let all: Vec<_> = (0..8).map(|n| w.fence(GPU, n)).collect();
    let mut handles: Vec<_> = all.iter().map(qcom_hw_fence::Fence::handle).collect();
    handles.sort_unstable();
    handles.dedup();
    assert_eq!(handles.len(), 8);
    let owner = Owner::Client(GPU);
    let no = w.f.create(&w.host, owner, 100, 5);
    assert_eq!(no, Err(invalid(Invalid::Exists)));
    let no = w.f.create(&w.host, owner, 100, 9);
    assert_eq!(no, Err(invalid(Invalid::TableFull)));
    for a in &all {
        assert_eq!(w.f.find(a.handle()), Ok(*a));
        // Another driver's handle.
        let foreign = a.handle() | 1 << 27;
        assert_eq!(w.f.find(foreign), Err(invalid(Invalid::Fence)));
        w.done(GPU, a, 0);
        w.host.settle();
        w.release(*a);
        assert_eq!(w.f.find(a.handle()), Err(invalid(Invalid::Fence)));
        assert_eq!(w.f.status(&w.host, a), Err(invalid(Invalid::Fence)));
    }
    for wrong in [0, 3, 1 << 31 | 8, 1 << 31 | 1 << 27] {
        assert_eq!(w.f.find(wrong), Err(invalid(Invalid::Fence)));
    }
    w.clean();
}

/// Whoever is last, the kernel or the `SoCCP`, wakes the client: once.
#[test]
fn joins() {
    let mut by = [0, 0];
    for seed in 1..200 {
        let mut w = World::ready(small(16), seed);
        let a = w.fence(GPU, 1);
        let b = w.fence(IPE, 2);
        w.done(GPU, &a, 2);
        // It is at it while the join is made.
        let children = [Child::Fence(a), Child::Signalled(8), Child::Fence(b)];
        let told = &mut w.told;
        w.host.busy.set(seed % 3 != 0);
        if seed % 2 == 0 {
            w.host.soccp().done(Host::number(IPE), b.handle(), 0);
        }
        let j = w.f.join(&w.host, VPU, 200, 1, &children, |n| told.push(n));
        let j = j.unwrap();
        w.host.busy.set(true);
        if seed % 2 == 1 {
            assert_eq!(j.signalled, None);
            w.done(IPE, &b, 0);
        }
        w.host.settle();
        by[usize::from(j.signalled.is_some())] += 1;
        assert!(j.signalled.is_none_or(|e| e == 10));
        assert_eq!(w.read(VPU), [(j.fence.handle(), 10)], "{seed}");
        assert_eq!(w.rings(VPU), 1);
        w.release(a);
        w.release(b);
        w.release(j.fence);
        w.clean();
    }
    assert!(by.iter().all(|n| *n > 5), "{by:?}");
}

#[test]
fn refused_joins() {
    let mut w = World::ready(small(16), 3);
    let a = w.fence(GPU, 1);
    let one = [Child::Fence(a)];
    let join =
        |w: &mut World, n, c: &[Child]| w.f.join(&w.host, VPU, 200, n, c, |_| ()).map(|j| j.fence);
    assert_eq!(join(&mut w, 1, &[]), Err(invalid(Invalid::Empty)));
    let first = join(&mut w, 1, &one).unwrap();
    let nested = [Child::Fence(first)];
    assert_eq!(join(&mut w, 2, &nested), Err(invalid(Invalid::Nested)));
    // Twice the same is two parents.
    let twice = [Child::Fence(a), Child::Fence(a)];
    assert_eq!(join(&mut w, 2, &twice), Err(invalid(Invalid::Parents)));
    let second = join(&mut w, 2, &one).unwrap();
    assert_eq!(join(&mut w, 3, &one), Err(invalid(Invalid::Parents)));
    w.done(GPU, &a, 0);
    w.host.settle();
    let mut woken = w.read(VPU);
    woken.sort_unstable();
    let mut both = [(first.handle(), 0), (second.handle(), 0)];
    both.sort_unstable();
    assert_eq!(woken, both);
    for f in [a, first, second] {
        w.release(f);
    }
    assert_eq!(join(&mut w, 4, &one), Err(invalid(Invalid::Fence)));
    w.clean();
}

/// The kernel's own fence comes first, or the hardware does.
#[test]
fn the_kernels_fence() {
    for hardware_first in [false, true] {
        let mut w = World::ready(small(16), 3);
        let a = w.fence(GPU, 1);
        w.f.attach_native(&w.host, &a).unwrap();
        assert_eq!(w.wait(VPU, &a), None);
        if hardware_first {
            w.done(GPU, &a, 0);
            w.host.settle();
        }
        let told = &mut w.told;
        w.f.native_signalled(&w.host, a, 0, |n| told.push(n))
            .unwrap();
        let again = w.f.native_signalled(&w.host, a, 0, |_| ());
        assert_eq!(again, Err(invalid(Invalid::Unbalanced)));
        w.release(a);
        w.release(a);
        if !hardware_first {
            // The hardware still has it, and the SoCCP gets it.
            assert_eq!(w.soccp().used(), 1);
            w.done(GPU, &a, 0);
            w.host.settle();
        }
        assert_eq!((w.read(VPU).len(), w.rings(VPU)), (1, 1));
        w.clean();
    }
}

/// Signalled by the kernel for a client: the display's hardware signals too,
/// the others' does not.
#[test]
fn signalled_by_hand() {
    let mut w = World::ready(small(16), 3);
    for (client, left) in [(VPU, 0), (DISPLAY, 1)] {
        let a = w.fence(client, 1);
        assert_eq!(w.wait(IPE, &a), None);
        for _ in 0..2 {
            let told = &mut w.told;
            w.f.signal(&w.host, client, &a, 3, |n| told.push(n))
                .unwrap();
        }
        assert_eq!(w.read(IPE), [(a.handle(), 3)]);
        assert_eq!(w.f.status(&w.host, &a), Ok(Some(3)));
        w.release(a);
        w.release(a);
        assert_eq!(w.soccp().used(), left);
        if left == 1 {
            w.done(client, &a, 0);
            w.host.settle();
        }
        w.clean();
    }
    let a = w.fence(VPU, 2);
    // Or through the transmit queue, as if the hardware had.
    assert_eq!(w.f.room(VPU), Ok(7));
    w.f.post(&w.host, VPU, &a, 6, true).unwrap();
    w.host.settle();
    assert_eq!(w.f.status(&w.host, &a), Ok(Some(6)));
    w.release(a);
    w.clean();
}

/// A stopped client's queue: the fence that failed comes first.
#[test]
fn a_posted_fence_fails() {
    let mut w = World::ready(small(16), 3);
    let all: Vec<_> = (0..3).map(|n| w.fence(GPU, n)).collect();
    // Around the end of the queue too.
    for n in 10..16 {
        let a = w.fence(GPU, n);
        w.done(GPU, &a, 0);
        w.host.settle();
        w.release(a);
    }
    for a in &all {
        w.f.post(&w.host, GPU, a, 0, false).unwrap();
        w.wait(VPU, a);
    }
    assert_eq!(w.f.room(GPU), Ok(4));
    let third = w.f.fail_posted(&w.host, GPU, &all[2], 5);
    assert_eq!(third, Err(invalid(Invalid::NotQueued)));
    w.f.fail_posted(&w.host, GPU, &all[1], 5).unwrap();
    w.f.fail_posted(&w.host, GPU, &all[1], 7).unwrap();
    w.soccp().rung(1);
    w.host.settle();
    let h = |i: usize| all[i].handle();
    assert_eq!(w.read(VPU), [(h(1), 7), (h(0), 0), (h(2), 0)]);
    let empty = w.f.fail_posted(&w.host, GPU, &all[1], 5);
    assert_eq!(empty, Err(invalid(Invalid::NotQueued)));
    for a in all {
        w.release(a);
        w.release(a);
    }
    w.clean();
}

/// Queues that are full or broken.
#[test]
fn queues_that_do_not_work() {
    let mut w = World::ready(small(32), 3);
    let done: Vec<_> = (0..8).map(|n| w.fence(IPE, n)).collect();
    for a in &done {
        let told = &mut w.told;
        w.f.signal(&w.host, IPE, a, 0, |n| told.push(n)).unwrap();
    }
    for a in &done[..7] {
        assert_eq!(w.wait(VPU, a), Some(0));
    }
    let told = &mut w.told;
    let no = w.f.wait(&w.host, VPU, &done[7], |n| told.push(n));
    assert_eq!(no, Err(invalid(Invalid::QueueFull)));
    let lost = |fence, error| Notice::Lost {
        client: VPU,
        fence,
        error,
    };
    assert_eq!(w.told, [lost(done[7], 0)]);
    let late = w.fence(IPE, 9);
    assert_eq!(w.wait(VPU, &late), None);
    w.f.signal(&w.host, IPE, &late, 2, |n| {
        assert_eq!(n, lost(late, 2));
    })
    .unwrap();
    w.reset(VPU, GONE);
    assert_eq!(w.read(VPU), []);
    w.release(late);
    for a in done {
        w.release(a);
    }
    let last = w.fence(GPU, 10);
    w.soccp().go_mad(1);
    let bad = Err(Fault::Index(7).into());
    assert_eq!(w.f.post(&w.host, GPU, &last, 0, false), bad);
    w.reset(GPU, KEPT);
    assert_eq!(w.f.room(GPU), Ok(7));
    w.release(last);
    w.clean();
}

/// A client is reset: its fences fail, and it waits for nothing.
#[test]
fn a_client_is_reset() {
    for how in [GONE, KEPT] {
        let mut w = World::ready(small(16), 3);
        let own = w.fence(GPU, 1);
        let other = w.fence(VPU, 2);
        assert_eq!(w.wait(VPU, &own), None);
        assert_eq!(w.wait(GPU, &other), None);
        w.f.post(&w.host, GPU, &own, 0, false).unwrap();
        w.reset(GPU, how);
        assert_eq!(w.read(VPU), [(own.handle(), RESET)]);
        // What was in its queue is forgotten.
        w.soccp().rung(1);
        w.done(VPU, &other, 0);
        w.host.settle();
        assert_eq!((w.read(GPU).len(), w.rings(GPU)), (0, 0));
        if !how.release {
            w.release(own);
            w.release(other);
        }
        w.release(own);
        w.release(other);
        assert_eq!(w.told, [] as [qcom_hw_fence::Notice; 0]);
        w.clean();
    }
}

/// Votes add up, and only changes are sent.
#[test]
fn power() {
    let mut w = World::ready(small(16), 3);
    w.f.vote(&w.host, true).unwrap();
    w.f.vote(&w.host, false).unwrap();
    assert_eq!(w.events(), []);
    w.f.vote(&w.host, false).unwrap();
    assert_eq!(w.events(), [Event::Awake(false)]);
    assert_eq!(w.f.vote(&w.host, false), Err(invalid(Invalid::Unbalanced)));
    w.soccp().refuse = 5;
    w.f.vote(&w.host, true).unwrap();
    let no = Event::Refused { on: true, code: 5 };
    assert_eq!(w.events(), [no]);
    assert!(!w.f.is_awake() && w.f.deadline().is_none());
    w.soccp().refuse = 0;
    w.f.vote(&w.host, true).unwrap();
    assert_eq!(w.events(), [Event::Awake(true)]);
    // Changed twice before it answers: the last word counts.
    w.f.vote(&w.host, false).unwrap();
    w.host.busy.set(false);
    w.f.vote(&w.host, false).unwrap();
    w.f.vote(&w.host, true).unwrap();
    w.host.busy.set(true);
    assert_eq!(w.events(), [Event::Awake(false), Event::Awake(true)]);
    w.soccp().mute = true;
    w.f.vote(&w.host, false).unwrap();
    w.host.settle();
    w.host.sim.advance(ms(20));
    let late = Event::Unanswered(Wait::Power);
    assert_eq!(w.f.poll(&w.host), Ok(Some(late)));
    w.clean();
}

/// It crashes in the middle of everything. Every waiter hears of it once,
/// and all goes on after the restart.
#[test]
fn it_crashes() {
    for seed in 1..80 {
        let mut w = World::ready(small(16), seed);
        let a = w.fence(GPU, 1);
        let b = w.fence(GPU, 2);
        let synx = w.f.create(&w.host, Owner::Synx, 5, 5).unwrap();
        w.f.link_synx(&w.host, &b, 77).unwrap();
        let again = w.f.link_synx(&w.host, &b, 78);
        assert_eq!(again, Err(invalid(Invalid::Exists)));
        for f in [&a, &b, &synx] {
            assert_eq!(w.wait(VPU, f), None);
        }
        let both = [Child::Fence(a), Child::Fence(b)];
        let told = &mut w.told;
        let j = w.f.join(&w.host, IPE, 200, 1, &both, |n| told.push(n));
        let j = j.unwrap().fence;
        w.done(GPU, &a, 0);
        w.soccp().die_with_lock = true;
        w.host.settle();
        assert!(!w.soccp().up);
        w.crash();
        assert_eq!(w.f.state(), State::Down);
        assert!(!w.f.is_awake());
        let fail = |f: qcom_hw_fence::Fence| (f.handle(), RESET);
        let mut woken = w.read(VPU);
        woken.sort_unstable();
        let mut want = [fail(a), fail(b)];
        want.sort_unstable();
        assert_eq!(woken, want);
        assert_eq!(w.read(IPE), [fail(j)]);
        assert_eq!((w.rings(VPU), w.rings(IPE)), (2, 1));
        let synx_told = Notice::Synx {
            synx: 77,
            error: RESET,
        };
        assert_eq!(w.told, [synx_told]);
        assert_eq!(w.f.status(&w.host, &synx), Ok(None));
        w.told.clear();
        // synx signals its own.
        w.f.signal(&w.host, VPU, &synx, RESET, |_| ()).unwrap();
        let no = w.f.create(&w.host, Owner::Client(GPU), 1, 1);
        assert_eq!(no, Err(invalid(Invalid::NotReady)));
        let no = w.f.wait(&w.host, IPE, &a, |_| ());
        assert_eq!(no, Err(invalid(Invalid::NotReady)));
        assert_eq!(w.f.poll(&w.host), Ok(None));
        w.boot();
        assert!(w.f.is_awake(), "the vote still counts");
        for f in [a, a, b, b, synx, synx, j] {
            w.release(f);
        }
        let after = w.fence(GPU, 3);
        assert_eq!(w.wait(VPU, &after), None);
        w.done(GPU, &after, 0);
        w.host.settle();
        assert_eq!(w.read(VPU).len(), 2);
        w.release(after);
        w.release(after);
        w.clean();
    }
}

/// What was said and not heard before a crash is not said again after it.
#[test]
fn a_crash_empties_the_control_queues() {
    let mut w = World::ready(small(16), 3);
    // An answer that the kernel has not read.
    w.f.vote(&w.host, true).unwrap();
    w.f.vote(&w.host, false).unwrap();
    w.f.vote(&w.host, false).unwrap();
    w.host.settle();
    w.crash();
    w.f.vote(&w.host, true).unwrap();
    w.boot();
    assert!(w.f.is_awake());
    // A vote that the SoCCP has not read.
    w.host.busy.set(false);
    w.f.vote(&w.host, false).unwrap();
    w.crash();
    w.host.busy.set(true);
    w.boot();
    assert!(!w.f.is_awake());
    w.clean();
}

/// The display's transmit queue has a second index, which a reset takes
/// back.
#[test]
fn a_reset_display_has_room() {
    let mut w = World::ready(small(16), 3);
    let a = w.fence(DISPLAY, 1);
    w.f.post(&w.host, DISPLAY, &a, 0, false).unwrap();
    assert_eq!(w.f.room(DISPLAY), Ok(6));
    w.reset(DISPLAY, KEPT);
    assert_eq!(w.f.room(DISPLAY), Ok(7));
    w.release(a);
    w.clean();
}

/// It dies with a lock, and nobody has said so yet.
#[test]
fn a_lock_that_never_comes_back() {
    let mut w = World::ready(small(16), 3);
    let a = w.fence(GPU, 1);
    assert_eq!(w.wait(VPU, &a), None);
    w.soccp().die_with_lock = true;
    w.done(GPU, &a, 0);
    w.host.settle();
    let told = &mut w.told;
    let at = w.f.set_client_data(&w.host, &a, 1);
    assert_eq!(at, Ok(()));
    assert_eq!(w.f.state(), State::Stopping);
    assert_eq!(w.f.started(&w.host), Err(invalid(Invalid::State)));
    assert_eq!(w.f.poll(&w.host), Ok(Some(Event::Stuck)));
    assert_eq!(w.f.poll(&w.host), Ok(None));
    w.f.stopping(&w.host).unwrap();
    w.f.stopped(&w.host, |n| told.push(n)).unwrap();
    assert_eq!(w.read(VPU), [(a.handle(), RESET)]);
    w.boot();
    w.release(a);
    w.release(a);
    w.clean();
}

/// Errors reach a client that wants them from the kernel, whoever finds
/// out.
#[test]
fn errors_to_the_kernel() {
    let mut w = World::ready(small(16), 3);
    w.f.unregister(DISPLAY).unwrap();
    let _ = w.f.register(DISPLAY, true).unwrap();
    let a = w.fence(GPU, 1);
    assert_eq!(w.wait(DISPLAY, &a), None);
    w.soccp().complain(Host::number(DISPLAY), a.handle(), 4);
    let failed = Event::Failed {
        client: DISPLAY,
        handle: a.handle(),
        context: 100,
        seqno: 1,
        error: 4,
    };
    assert_eq!(w.events(), [failed]);
    // Not for one that is not there.
    for nobody in [0, 4, 99] {
        w.soccp().complain(nobody, a.handle(), 4);
    }
    assert_eq!(w.events(), []);
    w.reset(GPU, KEPT);
    let failed = Notice::Failed {
        client: DISPLAY,
        fence: a,
        error: RESET,
    };
    assert_eq!(w.told, [failed]);
    assert_eq!(w.rings(DISPLAY), 0);
    w.release(a);
    w.release(a);
    let mut odd = [0; 16];
    (odd[0], odd[1]) = (64, 0x100_0009);
    w.soccp().say(&odd);
    assert!(w.f.take_irq());
    assert_eq!(w.f.poll(&w.host), Err(Fault::Message(9).into()));
    assert_eq!(w.f.poll(&w.host), Ok(None));
    w.clean();
}

/// A message arrives while the kernel looks, with no interrupt before that
/// would order anything.
#[test]
fn a_message_in_the_middle() {
    for seed in 1..60 {
        let mut w = World::ready(small(16), seed);
        w.f.unregister(DISPLAY).unwrap();
        let _ = w.f.register(DISPLAY, true).unwrap();
        let a = w.fence(GPU, 1);
        let number = Host::number(DISPLAY);
        let mut errors = vec![];
        for error in 4..12 {
            w.soccp().complain(number, a.handle(), error);
            while let Some(e) = w.f.poll(&w.host).unwrap() {
                let Event::Failed { handle, error, .. } = e else {
                    panic!("{e:?}");
                };
                assert_eq!(handle, a.handle());
                errors.push(error);
            }
            w.host.settle();
        }
        while let Some(Event::Failed { error, .. }) = w.f.poll(&w.host).unwrap() {
            errors.push(error);
        }
        assert_eq!(errors, [4, 5, 6, 7, 8, 9, 10, 11]);
        w.f.signal(&w.host, GPU, &a, 0, |_| ()).unwrap();
        w.release(a);
        w.clean();
    }
}

/// Every lock that is given back wakes a processor that waits for one.
#[test]
fn locks_send_events() {
    let mut w = World::ready(small(16), 3);
    let before = w.ticks.events.get();
    let a = w.fence(GPU, 1);
    assert_eq!(w.ticks.events.get(), before + 1);
    w.f.signal(&w.host, GPU, &a, 0, |_| ()).unwrap();
    w.release(a);
    assert_eq!(w.ticks.events.get(), before + 4);
    w.clean();
}
