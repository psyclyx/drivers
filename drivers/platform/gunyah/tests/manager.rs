//! Calls to the resource manager.
mod common;
use common::{Memory, client, run, world};
use gunyah::{Buffers, Error, Fault, Invalid, Receiver, Rm, Sender, State, Timeouts, Wait};
use gunyah_model::{BAD, Model, PEER, Port, RM_RECEIVE, RM_SEND, SELF};
use gunyah_rm::{
    event::Event,
    irq,
    mem::{self, Accept, Access, Parcel, Range, Tell, Transfer},
    vm::{self, Check, Image, ResourceKind, Stage, StopReason},
};
use hw::{Bound, NopHal, time::ms, time::us};
use proptest::prelude::*;
use sim::Sim;

const TO_PEER: &[Access] = &[Access {
    vmid: PEER,
    rights: mem::READ | mem::WRITE,
}];
fn pieces(n: u64) -> Vec<Range> {
    let piece = |i| Range {
        base: 0x8000_0000 + i * 0x2000,
        size: 0x1000,
    };
    (0..n).map(piece).collect()
}
const fn parcel(ranges: &[Range]) -> Parcel<'_> {
    Parcel {
        io: false,
        label: 9,
        access: TO_PEER,
        ranges,
        attributes: &[],
    }
}
const fn offer(handle: u32) -> Accept<'static> {
    Accept {
        handle,
        io: false,
        transfer: Transfer::Lend,
        label: Some(9),
        access: &[],
        attributes: &[],
        ranges: &[],
        contiguous: false,
        wipe: true,
        map_for: 0,
    }
}
fn poke<R>(sim: &Sim<Model>, f: impl FnOnce(&mut Model) -> R) -> R {
    sim.with_device(|m, _| f(m))
}
const NOWHERE: Range = Range { base: 0, size: 0 };

#[test]
fn lend_and_reclaim() {
    let sim = world();
    let mut told = vec![];
    let mut memory = Memory::new();
    let mut rm = client(&Port::new(&sim), &mut memory, |e| {
        if let Event::MemAccepted { handle, .. } | Event::MemReleased { handle, .. } = e {
            told.push(handle);
        }
    });
    let ranges = pieces(3);
    let handle = run(&sim, async {
        assert_eq!(rm.start(&sim).await?, SELF);
        let p = parcel(&ranges);
        let handle = rm.give(&sim, Transfer::Lend, &p, true).await?;
        assert!(!poke(&sim, |m| m.owns(0x8000_2fff)));
        assert!(poke(&sim, |m| m.owns(0x8000_3000)));
        assert_eq!(rm.lookup(&sim, &p).await?, handle);
        rm.notify(&sim, handle, Tell::Shared(&[PEER]), mem::TAG_MEM_BUF)
            .await?;
        poke(&sim, |m| m.use_memory(handle, true));
        assert!(rm.poll()?);
        assert!(!rm.poll()?);
        let busy = rm.reclaim(&sim, handle, false).await;
        assert_eq!(busy, Err(Fault::Refused(BAD).into()));
        poke(&sim, |m| m.use_memory(handle, false));
        // The event arrives while the call waits.
        rm.reclaim(&sim, handle, true).await?;
        assert!(poke(&sim, |m| m.owns(0x8000_0000)));
        rm.stop(&sim)?;
        Ok::<_, Error>(handle)
    })
    .unwrap();
    assert_eq!(rm.state(), State::Stopped);
    drop(rm);
    assert_eq!(told, [handle, handle]);
}
#[test]
fn many_ranges() {
    let sim = world();
    let mut memory = Memory::new();
    let mut rm = client(&Port::new(&sim), &mut memory, |_| ());
    let ranges = pieces(1300);
    let p = parcel(&ranges);
    run(&sim, async {
        rm.start(&sim).await.unwrap();
        let handle = rm.give(&sim, Transfer::Share, &p, false).await.unwrap();
        let m = poke(&sim, |m| m.given[&handle].clone());
        assert!(m.complete);
        let same = m
            .ranges
            .iter()
            .zip(&ranges)
            .all(|(a, b)| *a == (b.base, b.size));
        assert_eq!((m.ranges.len(), same), (1300, true));
        assert!(poke(&sim, |m| m.owns(0x8000_0000)));
        rm.reclaim(&sim, handle, false).await.unwrap();
        // A failed append takes the first part back.
        poke(&sim, |m| m.refuse = Some((mem::APPEND, 77)));
        let r = rm.give(&sim, Transfer::Lend, &p, false).await;
        assert_eq!(r, Err(Fault::Refused(77).into()));
        assert_eq!(poke(&sim, |m| m.given.len()), 0);
        // And says so when that fails too.
        poke(&sim, |m| {
            m.refuse = None;
            m.ignore = Some(mem::APPEND);
        });
        let r = rm.give(&sim, Transfer::Lend, &p, false).await;
        assert!(matches!(r, Err(Error::Timeout { .. })), "{r:?}");
        assert_eq!(poke(&sim, |m| m.given.len()), 0);
        assert_eq!(poke(&sim, |m| m.violations), 0);
    });
}
#[test]
fn lost_memory() {
    let sim = world();
    let mut memory = Memory::new();
    let mut rm = client(&Port::new(&sim), &mut memory, |_| ());
    let ranges = pieces(513);
    run(&sim, async {
        rm.start(&sim).await.unwrap();
        poke(&sim, |m| m.refuse = Some((mem::RECLAIM, 5)));
        poke(&sim, |m| m.ignore = Some(mem::APPEND));
        let r = rm.give(&sim, Transfer::Lend, &parcel(&ranges), false).await;
        let handle = poke(&sim, |m| *m.given.keys().next().unwrap());
        assert_eq!(r, Err(Fault::Lost(handle).into()));
    });
}
#[test]
fn accept_memory() {
    let sim = world();
    let mut offers = vec![];
    let mut memory = Memory::new();
    let mut rm = client(&Port::new(&sim), &mut memory, |e| {
        if let Event::MemShared { handle, lists, .. } = e {
            offers.push((handle, lists.sizes().sum::<u64>()));
        }
    });
    let all = [(0x1000, 0x10), (0x3000, 0x20), (0x5000, 0x30)];
    let handle = poke(&sim, |m| m.offer(1, 9, &all));
    let mut got = [NOWHERE; 4];
    run(&sim, async {
        rm.start(&sim).await.unwrap();
        let mut a = offer(handle);
        assert_eq!(rm.accept(&sim, &a, &mut got).await, Ok(3));
        for (a, b) in got.iter().zip(&all) {
            assert_eq!((a.base, a.size), *b);
        }
        assert!(poke(&sim, |m| m.offered[&handle].accepted));
        rm.release(&sim, handle, false).await.unwrap();
        assert!(!poke(&sim, |m| m.offered[&handle].accepted));
        // No room for the last one: it is released again.
        let few = &mut got[..2];
        let r = rm.accept(&sim, &a, few).await;
        assert_eq!(r, Err(Invalid::Ranges(2).into()));
        let last = poke(&sim, |m| m.requests.last().unwrap().0);
        assert_eq!(last, mem::RELEASE);
        // At places of the caller, or in one piece.
        let at = [Range {
            base: 0x10_0000,
            size: 0x60,
        }];
        a.ranges = &at;
        assert_eq!(rm.accept(&sim, &a, &mut []).await, Ok(0));
        rm.release(&sim, handle, false).await.unwrap();
        a.ranges = &[];
        a.contiguous = true;
        assert_eq!(rm.accept(&sim, &a, &mut got).await, Ok(1));
        rm.release(&sim, handle, false).await.unwrap();
        // The final call is refused.
        a.contiguous = false;
        a.label = Some(8);
        let r = rm.accept(&sim, &a, &mut got).await;
        assert_eq!(r, Err(Fault::Refused(BAD).into()));
        // An answer without progress would never end.
        a.label = None;
        poke(&sim, |m| m.batch = 0);
        let r = rm.accept(&sim, &a, &mut got).await;
        assert_eq!(r, Err(Fault::Reply.into()));
    });
    drop(rm);
    assert_eq!(offers, [(handle, 0x60)]);
}
#[test]
fn interrupts() {
    let sim = world();
    let mut memory = Memory::new();
    let mut rm = client(&Port::new(&sim), &mut memory, |_| ());
    run(&sim, async {
        rm.start(&sim).await?;
        let handle = rm.lend_irq(&sim, PEER, 100, 3).await?;
        rm.notify_irq(&sim, handle, irq::Tell::Lent(&[PEER]))
            .await?;
        assert_eq!(rm.accept_irq(&sim, handle, None).await?, 0x50);
        let r = rm.reclaim_irq(&sim, handle).await;
        assert_eq!(r, Err(Fault::Refused(BAD).into()));
        rm.release_irq(&sim, handle).await?;
        assert_eq!(rm.accept_irq(&sim, handle, Some(44)).await?, 44);
        rm.release_irq(&sim, handle).await?;
        rm.reclaim_irq(&sim, handle).await
    })
    .unwrap();
    assert_eq!(poke(&sim, |m| m.irqs.len()), 0);
}
#[test]
fn life_of_a_machine() {
    let sim = world();
    let mut stages = vec![];
    let mut memory = Memory::new();
    let mut rm = client(&Port::new(&sim), &mut memory, |e| {
        if let Event::Status { status, .. } = e {
            stages.push(status.stage);
        }
    });
    let ranges = pieces(1);
    run(&sim, async {
        rm.start(&sim).await?;
        rm.set_status(&sim, 3, 0x1234).await?;
        let own = rm.status(&sim, SELF).await?;
        assert_eq!((own.stage, own.system), (Stage::Running, 3));
        assert_eq!(own.application, 0x1234);
        let vmid = rm.allocate(&sim, 0).await?;
        assert_eq!(vmid, PEER);
        let parcel = rm
            .give(&sim, Transfer::Lend, &parcel(&ranges), false)
            .await?;
        let image = Image {
            check: Check::Peripheral,
            parcel,
            image: (0, 0x800),
            tree: (0x800, 0x100),
        };
        rm.configure(&sim, vmid, &image).await?;
        rm.authenticate(&sim, vmid, 0x1c).await?;
        rm.control(&sim, vm::INIT, vmid).await?;
        rm.control(&sim, vm::START, vmid).await?;
        let queues: Vec<_> = rm.resources(&sim, vmid).await?.iter().collect();
        assert_eq!((queues.len(), queues[1].virq), (2, Some(0x42)));
        assert_eq!(queues[0].kind, ResourceKind::QueueSend);
        rm.halt(&sim, vmid, StopReason::Shutdown, false).await?;
        rm.control(&sim, vm::RESET, vmid).await?;
        rm.control(&sim, vm::DEALLOCATE, vmid).await?;
        let r = rm.control(&sim, vm::STOP, vmid).await;
        assert_eq!(r, Err(Invalid::Request.into()));
        assert_eq!(rm.allocate(&sim, 0x30).await?, 0x30);
        rm.reclaim(&sim, parcel, true).await
    })
    .unwrap();
    while rm.poll().unwrap() {}
    drop(rm);
    let all = [
        Stage::Load,
        Stage::Auth,
        Stage::Ready,
        Stage::Running,
        Stage::Exited,
        Stage::Reset,
    ];
    assert_eq!(stages, all);
}
#[test]
fn a_dropped_call() {
    let sim = world();
    let mut memory = Memory::new();
    let mut rm = client(&Port::new(&sim), &mut memory, |_| ());
    let ranges = pieces(512);
    run(&sim, async { rm.start(&sim).await }).unwrap();
    // 36 parts, and a queue of 8: the call ends in the middle.
    let p = parcel(&ranges);
    let cut = sim.run_within(us(300), rm.give(&sim, Transfer::Lend, &p, false));
    assert_eq!(cut, None);
    run(&sim, async { rm.status(&sim, SELF).await }).unwrap();
    assert_eq!(rm.counters().stale, 1);
    let (given, bad) = poke(&sim, |m| (m.given.len(), m.violations));
    assert_eq!((given, bad), (1, 0));
}
#[test]
fn a_silent_manager() {
    let sim = world();
    let mut memory = Memory::new();
    let mut rm = client(&Port::new(&sim), &mut memory, |_| ());
    run(&sim, async {
        rm.start(&sim).await.unwrap();
        poke(&sim, |m| m.ignore = Some(vm::GET_STATE));
        let r = rm.status(&sim, SELF).await;
        let waiting_for = Wait::Reply;
        let late = matches!(r, Err(Error::Timeout { waiting_for: w, .. }) if w == waiting_for);
        assert!(late, "{r:?}");
        poke(&sim, |m| m.stuck = true);
        let ranges = pieces(512);
        let r = rm.give(&sim, Transfer::Lend, &parcel(&ranges), false).await;
        let waiting_for = Wait::Room;
        let late = matches!(r, Err(Error::Timeout { waiting_for: w, .. }) if w == waiting_for);
        assert!(late, "{r:?}");
        poke(&sim, |m| (m.stuck, m.ignore) = (false, None));
        rm.status(&sim, SELF).await.unwrap();
        assert_eq!(poke(&sim, |m| m.violations), 0);
    });
}
#[test]
fn broken_messages() {
    let sim = world();
    let mut events = 0;
    let mut memory = Memory::sized(300, 232, 240);
    let mut rm = client(&Port::new(&sim), &mut memory, |_| events += 1);
    run(&sim, async { rm.start(&sim).await }).unwrap();
    poke(&sim, |m| {
        m.raw(&[1, 2, 3]);
        // The next part of nothing, and a request.
        m.raw(&[0x21, 4, 0, 0, 9, 9, 9, 9]);
        m.raw(&[0x21, 1, 0, 0, 9, 9, 9, 9]);
        // A status event of a wrong length.
        m.event(0x5610_0008, &[0; 9]);
        // An event that another one cuts off.
        m.raw(&[0x21, 7, 0, 0, 1, 0, 0, 0, 1]);
        m.event(0x5610_0008, &[0; 8]);
        // A series that changes its length.
        m.raw(&[0x21, 7, 0, 0, 1, 0, 0, 0, 1]);
        m.raw(&[0x21, 8, 0, 0, 1, 0, 0, 0, 1]);
        // Longer than the buffer.
        m.event(0x77, &[0; 241]);
        // An answer to no call.
        m.send(2, 99, vm::GET_VMID, &[0; 600]);
        m.event(0x77, &[0; 240]);
    });
    while rm.poll().unwrap() {}
    let c = rm.counters();
    assert_eq!((c.dropped, c.stale), (8, 1));
    run(&sim, async {
        // Too long for its buffer, and cut off in the middle.
        poke(&sim, |m| {
            m.ignore = Some(vm::GET_STATE);
            m.send(2, 1, vm::GET_STATE, &[0; 300]);
        });
        let r = rm.status(&sim, SELF).await;
        assert_eq!(r, Err(Fault::Long.into()));
        let head = |sequence: u8| [0x21, 6, sequence, 0, 0x17, 0, 0, 0x56, 0, 0, 0, 0];
        poke(&sim, |m| {
            m.raw(&head(2));
            m.event(0x77, &[]);
        });
        let r = rm.status(&sim, SELF).await;
        assert_eq!(r, Err(Fault::Reply.into()));
        poke(&sim, |m| m.raw(&head(3)[..10]));
        let r = rm.status(&sim, SELF).await;
        assert_eq!(r, Err(Fault::Reply.into()));
        // A reply that comes in parts after its call has ended.
        poke(&sim, |m| m.raw(&head(4)));
        assert!(rm.status(&sim, SELF).await.is_err());
        poke(&sim, |m| {
            m.raw(&[0x21, 4, 4, 0, 0x17, 0, 0, 0x56, 7]);
            m.ignore = None;
        });
        assert_eq!(rm.status(&sim, SELF).await.unwrap().system, 4);
        let long = pieces(20);
        let r = rm.give(&sim, Transfer::Lend, &parcel(&long), false).await;
        assert_eq!(r, Err(Invalid::Request.into()));
    });
    drop(rm);
    assert_eq!(events, 3);
}
#[test]
fn bad_arguments() {
    let sim = world();
    let port = Port::new(&sim);
    let make = |memory: &mut Memory, timeouts| {
        let tx = Sender::new(port.clone(), RM_SEND);
        let rx = Receiver::new(port.clone(), RM_RECEIVE);
        Rm::new(tx, rx, memory.split(), timeouts, |_| ()).err()
    };
    let slow = Timeouts {
        reply: Bound::new(ms(1), us(0)),
        ..Timeouts::DEFAULT
    };
    assert_eq!(make(&mut Memory::new(), slow), Some(Invalid::Timing.into()));
    let mut short = Memory::sized(0, 231, 232);
    let r = make(&mut short, Timeouts::DEFAULT);
    assert_eq!(r, Some(Invalid::Buffer.into()));
    let mut memory = Memory::new();
    let mut rm = client(&port, &mut memory, |_| ());
    let state = Error::from(Invalid::State);
    assert_eq!(rm.stop(&NopHal), Err(state));
    run(&sim, async {
        assert_eq!(rm.status(&sim, SELF).await, Err(state));
        rm.start(&sim).await.unwrap();
        assert_eq!(rm.start(&sim).await, Err(state));
        let r = rm
            .give(&sim, Transfer::Donate, &parcel(&pieces(1)), false)
            .await;
        assert_eq!(r, Err(Invalid::Parcel.into()));
        let long = pieces(513);
        let r = rm.lookup(&sim, &parcel(&long)).await;
        assert_eq!(r, Err(Invalid::Parcel.into()));
        let mut a = offer(1);
        a.ranges = &long;
        let r = rm.accept(&sim, &a, &mut []).await;
        assert_eq!(r, Err(Invalid::Parcel.into()));
    });
}
fn session(sim: &Sim<Model>, port: &Port) -> Result<(), Error> {
    let mut memory = Memory::new();
    let mut rm = client(port, &mut memory, |_| ());
    let ranges = pieces(520);
    let handle = poke(sim, |m| {
        m.offer(1, 9, &[(0x1000, 1), (0x2000, 1), (0x3000, 1)])
    });
    run(sim, async {
        gunyah::identify(port).map_err(|_| Error::Gone)?;
        rm.start(sim).await?;
        let mut got = [NOWHERE; 3];
        rm.accept(sim, &offer(handle), &mut got).await?;
        rm.release(sim, handle, false).await?;
        let given = rm
            .give(sim, Transfer::Lend, &parcel(&ranges), false)
            .await?;
        rm.reclaim(sim, given, false).await?;
        rm.poll()?;
        rm.stop(sim)
    })
}
/// Revoke all capabilities after each call.
#[test]
fn removal() {
    let sim = world();
    let whole = Port::new(&sim);
    session(&sim, &whole).unwrap();
    println!("{} calls", whole.calls());
    for k in 0..whole.calls() {
        let sim = world();
        let r = session(&sim, &Port::cut(&sim, k));
        assert_eq!(r, Err(Error::Gone), "k={k}");
    }
}
#[test]
fn send_and_size() {
    struct Dead;
    impl gunyah::Hypervisor for Dead {
        fn call(&self, _: u16, _: [u64; 4]) -> [u64; 4] {
            [0; 4]
        }
        fn send(&self, _: u16, _: u64, _: &[u8], _: u64) -> [u64; 2] {
            [0; 2]
        }
        fn receive(&self, _: u16, _: u64, _: &mut [u8]) -> [u64; 3] {
            [60, 0, 0]
        }
    }
    let (mut reply, mut event) = ([0; 232], [0; 232]);
    let buf = Buffers {
        request: &mut [],
        reply: &mut reply,
        event: &mut event,
    };
    let (tx, rx) = (Sender::new(Dead, 0), Receiver::new(Dead, 0));
    let mut rm = Rm::new(tx, rx, buf, Timeouts::DEFAULT, |_| ()).unwrap();
    hw::testing::assert_send(&rm);
    let p = parcel(&[NOWHERE]);
    let accept = offer(1);
    {
        let f = rm.give(&NopHal, Transfer::Lend, &p, false);
        println!("give {} bytes", size_of_val(&f));
    }
    {
        let f = rm.accept(&NopHal, &accept, &mut []);
        println!("accept {} bytes", size_of_val(&f));
    }
    let f = rm.status(&NopHal, 0);
    println!("status {} bytes", size_of_val(&f));
}
proptest! {
    // Any messages between calls do not break the next one.
    #[test]
    fn noise(messages in prop::collection::vec(prop::collection::vec(0u8..40, 0..30), 0..20)) {
        let sim = world();
        let mut memory = Memory::new();
        let mut rm = client(&Port::new(&sim), &mut memory, |_| ());
        run(&sim, async { rm.start(&sim).await }).unwrap();
        poke(&sim, |m| for (i, b) in messages.iter().enumerate() {
            let mut b = b.clone();
            if let Some(v) = b.first_mut().filter(|_| i % 4 != 0) {
                *v = 0x21;
            }
            m.raw(&b);
        });
        let status = run(&sim, async { rm.status(&sim, SELF).await });
        prop_assert_eq!(status.unwrap().stage, Stage::Running);
    }
}
