//! Boot, sessions, frames, failures and power collapse of both ICPs.
use hw::{DmaBuffer, Mmio, Window, time::ms, time::us};
use qcom_icp::{
    Class, Controller, Core, Error, Event, Fault, Flight, Invalid, MemoryRegion, Op, Property,
    Region, Result, SessionId, State, Status, Timeouts, Wait, Windows,
    queue::{self, Queue},
    regs as r,
};
use qcom_icp_model::{Fault as Injection, IcpModel, ModelConfig, VERSION, WATCHDOG};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

type World = Sim<IcpModel>;
type Buffer = SimDma<IcpModel>;
type Icp = Controller<Window<SimMmio<IcpModel>>, Buffer, Buffer, 2, 4>;

fn world(core: Core) -> World {
    Sim::new(IcpModel::new(core, ModelConfig::default()), DMA_BASE)
}
fn attach(s: &World, core: Core) -> Icp {
    let window = |base| Window::new(s.mmio(), base);
    Controller::new(
        window(0),
        window(WATCHDOG),
        s.alloc(queue::SIZE, 4096),
        core,
        Windows::oneplus_15(core),
        Timeouts::LINUX,
    )
    .unwrap()
}
fn go<T>(s: &World, f: impl Future<Output = T>) -> T {
    s.run_within(ms(7000), f).expect("hung")
}
fn started(s: &World, core: Core) -> Icp {
    let mut c = attach(s, core);
    go(s, c.start(s)).unwrap();
    c
}
fn configured(s: &World, c: &mut Icp) -> SessionId {
    let id = c.open(s, Class::RealTime).unwrap();
    assert!(go(s, c.settle(s, id, |_| {})).unwrap().is_ok());
    assert!(c.set_io(s, id, s.alloc(128, 64)).is_ok());
    assert!(go(s, c.settle(s, id, |_| {})).unwrap().is_ok());
    id
}
/// A frame command for the model and its target.
fn frame(s: &World, value: u8) -> (Buffer, Buffer) {
    let mut source = s.alloc(100, 64);
    source.write_bytes(0, &[value; 100]);
    let target = s.alloc(100, 64);
    let mut command = s.alloc(64, 64);
    let words = [source.bus_addr().0 as u32, target.bus_addr().0 as u32, 100];
    for (i, w) in words.into_iter().enumerate() {
        command.write_u32_le(4 * i, w);
    }
    (command, target)
}
fn drain(s: &World, c: &mut Icp) -> Vec<Event<Buffer>> {
    let mut out = Vec::new();
    while let Some(e) = c.poll(s).unwrap() {
        out.push(e);
    }
    out
}
/// Without the buffer, to compare it.
fn plain(e: Event<Buffer>) -> Event<()> {
    match e {
        Event::Done {
            session,
            op,
            status,
        } => Event::Done {
            session,
            op,
            status,
        },
        Event::Returned {
            flight,
            status,
            scratch,
        } => Event::Returned {
            flight: Flight {
                session: flight.session,
                request: flight.request,
                payload: (),
            },
            status,
            scratch,
        },
        Event::Pong(token) => Event::Pong(token),
        Event::Notice {
            handle,
            event,
            data,
        } => Event::Notice {
            handle,
            event,
            data,
        },
        Event::Stray(kind) => Event::Stray(kind),
    }
}
fn events(s: &World, c: &mut Icp) -> Vec<Event<()>> {
    drain(s, c).into_iter().map(plain).collect()
}
fn commands(s: &World) -> Vec<u32> {
    s.with_device(|m, _| m.commands.clone())
}
fn inject(s: &World, f: Injection) {
    s.with_device(|m, _| m.inject(f));
}
fn general(s: &World, n: usize) -> u32 {
    s.with_device(|m, _| m.word(r::GENERAL.at(n, 4).offset))
}

#[test]
fn boot_hands_over_the_memory_map() {
    for core in [Core::Ipe, Core::Ofe] {
        let s = world(core);
        let mut c = attach(&s, core);
        assert_eq!(s.records().len(), 0);
        assert_eq!(c.ping(&s, 1), Err(Invalid::State.into()));
        go(&s, c.start(&s)).unwrap();
        assert_eq!((c.state(), c.firmware()), (State::Ready, Some(VERSION)));
        let w = Windows::oneplus_15(core);
        assert_eq!(general(&s, r::SHARED), w.shared.addr);
        assert_eq!(general(&s, r::HEAP + 1), 0x10_1000);
        assert_eq!(general(&s, r::TABLE), general(&s, r::HEAP) + 0x10_1000);
        assert_eq!(general(&s, r::REASON), general(&s, r::HEAP) + 0x12_3000);
        assert_eq!(general(&s, r::IO + 1), 0x0ea0_0000);
        assert_eq!(general(&s, r::UNCACHED + 1), 0x30_0000);
        assert_eq!(general(&s, r::DEVICE), 0x8010_0000);
        assert_eq!(s.with_device(|m, _| m.word(0x200)), 0x14);

        let regions = [
            MemoryRegion::Ipc(Region::new(0x8040_0000, 0x20_0000)),
            MemoryRegion::Counter(Region::new(0x8010_2000, 0x1000)),
        ];
        c.configure(&s, Property::Memory(&regions)).unwrap();
        c.configure(&s, Property::Collapse(true)).unwrap();
        c.configure(&s, Property::Compression([0, 1, 2, 3, 4, 5]))
            .unwrap();
        c.configure(&s, Property::Frequency(600_000_000)).unwrap();
        assert_eq!(
            c.configure(&s, Property::Memory(&[])),
            Err(Invalid::Regions.into())
        );
        c.ping(&s, 0x1_0000_0002).unwrap();
        s.advance(ms(1));
        assert_eq!(events(&s, &mut c), [Event::Pong(0x1_0000_0002)]);
        let collapse = match core {
            Core::Ipe => vec![5, 1, 0x1_0000],
            Core::Ofe => vec![12, 1, 1],
        };
        assert_eq!(
            s.with_device(|m, _| m.properties.clone()),
            [
                vec![
                    14,
                    2,
                    0,
                    1,
                    0x8040_0000,
                    0,
                    0x20_0000,
                    3,
                    2,
                    0x8010_2000,
                    0,
                    0x1000
                ],
                collapse,
                vec![9, 0, 1, 2, 3, 4, 5],
                vec![10, 600_000_000],
            ]
        );
    }
}

#[test]
fn frames_come_back_with_their_buffers() {
    for core in [Core::Ipe, Core::Ofe] {
        let s = world(core);
        let mut c = started(&s, core);
        let early = SessionIdProbe::get(&s, &mut c);
        // Not configured yet.
        let (e, spare) = c.submit(&s, early, 1, frame(&s, 1).0).unwrap_err();
        assert_eq!(e, Invalid::Session.into());
        assert!(c.set_io(&s, early, spare).is_ok());
        assert_eq!(c.in_flight(), 1);
        let mut returned = None;
        let status = go(&s, c.settle(&s, early, |e| returned = Some(e))).unwrap();
        assert_eq!(status, Status::SUCCESS);
        let Some(Event::Returned {
            flight, scratch, ..
        }) = returned
        else {
            panic!("no configuration")
        };
        assert_eq!((flight.request, scratch), (None, 0x5000));

        let other = configured(&s, &mut c);
        assert_ne!(early, other);
        assert_eq!(c.open(&s, Class::RealTime), Err(Invalid::Slots.into()));
        let (first, left) = frame(&s, 3);
        let (second, right) = frame(&s, 4);
        assert!(c.submit(&s, early, 9, first).is_ok());
        assert!(c.submit(&s, other, 9, second).is_ok());
        let (e, unused) = c.submit(&s, early, 9, frame(&s, 0).0).unwrap_err();
        assert_eq!(e, Invalid::Request(9).into());
        assert_eq!(
            c.set_io(&s, early, unused).unwrap_err().0,
            Invalid::Busy.into()
        );
        s.advance(ms(1));
        let handle = c.irq_handle();
        let irq = handle.take_irq().unwrap();
        assert!(c.on_irq(&s, irq).unwrap());
        assert_eq!(handle.take_irq().unwrap().0, 0);
        let done = drain(&s, &mut c);
        let ids: Vec<_> = done
            .iter()
            .map(|e| match e {
                Event::Returned {
                    flight,
                    status,
                    scratch,
                } => (flight.session, flight.request, status.0, *scratch),
                _ => panic!("not a frame"),
            })
            .collect();
        assert_eq!(
            ids,
            [(early, Some(9), 0, 0x7000), (other, Some(9), 0, 0x7000)]
        );
        assert_eq!((left.read_u8(99), right.read_u8(0)), (!3, !4));
        assert_eq!(c.in_flight(), 0);

        inject(&s, Injection::Frame(11));
        assert!(c.submit(&s, other, 10, frame(&s, 5).0).is_ok());
        s.advance(ms(1));
        assert!(matches!(
            drain(&s, &mut c)[..],
            [Event::Returned {
                status: Status(11),
                ..
            }]
        ));
    }
}
/// Opens without configuring.
struct SessionIdProbe;
impl SessionIdProbe {
    fn get(s: &World, c: &mut Icp) -> SessionId {
        let id = c.open(s, Class::SemiRealTime).unwrap();
        assert_eq!(c.abort(s, id), Err(Invalid::Session.into()));
        assert!(go(s, c.settle(s, id, |_| {})).unwrap().is_ok());
        id
    }
}

#[test]
fn a_failed_boot_needs_a_restart() {
    let s = world(Core::Ipe);
    let mut c = attach(&s, Core::Ipe);
    let fault = |f: Fault| Err(Error::Device(f));
    for (injected, expected) in [
        (Injection::Handshake(2), Some(Fault::Handshake(2))),
        (Injection::Init(1), Some(Fault::Init(1))),
        (Injection::Handshake(0), None),
    ] {
        inject(&s, injected);
        let result = go(&s, c.start(&s));
        match expected {
            Some(f) => assert_eq!(result, fault(f)),
            None => assert!(matches!(
                result,
                Err(Error::Timeout {
                    waiting_for: Wait::Handshake,
                    ..
                })
            )),
        }
        assert_eq!(c.state(), State::Failed);
        assert_eq!(go(&s, c.start(&s)), Err(Invalid::State.into()));
        s.with_device(|m, _| m.restart());
        c.halted(&s).unwrap();
    }
    inject(&s, Injection::Hang);
    assert!(matches!(
        go(&s, c.start(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Init,
            ..
        })
    ));
    s.with_device(|m, _| m.restart());
    c.halted(&s).unwrap();
    // A dropped start is no better.
    assert!(s.run_within(us(100), c.start(&s)).is_none());
    assert_eq!(go(&s, c.start(&s)), Err(Invalid::State.into()));
    s.with_device(|m, _| m.restart());
    c.halted(&s).unwrap();
    go(&s, c.start(&s)).unwrap();
}

#[test]
fn abort_and_close_return_every_buffer() {
    let s = world(Core::Ofe);
    let mut c = started(&s, Core::Ofe);
    let id = configured(&s, &mut c);
    inject(&s, Injection::Hold);
    for n in 0..3 {
        assert!(c.submit(&s, id, n, frame(&s, 1).0).is_ok());
    }
    s.advance(ms(1));
    assert_eq!(drain(&s, &mut c).len(), 0);
    c.abort(&s, id).unwrap();
    let mut aborted = Vec::new();
    let status = go(
        &s,
        c.settle(&s, id, |e| {
            if let Event::Returned { flight, status, .. } = e {
                aborted.push((flight.request, status));
            }
        }),
    );
    assert_eq!(status, Ok(Status::SUCCESS));
    assert_eq!(aborted, [0, 1, 2].map(|n| (Some(n), Status::ABORTED)));

    // Firmware that forgets a frame gives it up with the session.
    inject(&s, Injection::Forget);
    assert!(c.submit(&s, id, 7, frame(&s, 1).0).is_ok());
    c.abort(&s, id).unwrap();
    go(&s, c.settle(&s, id, |_| {})).unwrap();
    assert!(c.reclaim().is_none(), "the session still lives");
    c.close(&s, id).unwrap();
    go(&s, c.settle(&s, id, |_| {})).unwrap();
    assert_eq!(s.with_device(|m, _| m.sessions()), 0);
    assert_eq!(c.reclaim().unwrap().request, Some(7));
    assert_eq!(c.in_flight(), 0);
    let e = c.submit(&s, id, 8, frame(&s, 1).0).unwrap_err().0;
    assert_eq!(e, Invalid::Session.into());
    s.with_device(|m, _| m.repair());
    assert_ne!(configured(&s, &mut c), id);
}

#[test]
fn collapse_keeps_the_sessions() {
    let s = world(Core::Ipe);
    let mut c = started(&s, Core::Ipe);
    let id = configured(&s, &mut c);
    assert!(c.submit(&s, id, 1, frame(&s, 1).0).is_ok());
    assert_eq!(go(&s, c.suspend(&s, |_| {})), Err(Invalid::Busy.into()));
    s.advance(ms(1));
    assert_eq!(drain(&s, &mut c).len(), 1);
    assert!(s.run_within(us(10), c.suspend(&s, |_| {})).is_none());
    assert_eq!(c.state(), State::Suspending);
    go(&s, c.suspend(&s, |_| {})).unwrap();
    assert_eq!(commands(&s).iter().filter(|k| **k == 0x1_0002).count(), 1);
    assert_eq!(c.ping(&s, 1), Err(Invalid::State.into()));
    s.with_device(|m, _| m.collapse());
    assert!(s.run_within(us(50), c.resume(&s)).is_none());
    go(&s, c.resume(&s)).unwrap();
    assert_eq!(general(&s, r::IO), 0xf160_0000);
    let (command, target) = frame(&s, 9);
    assert!(c.submit(&s, id, 2, command).is_ok());
    s.advance(ms(1));
    assert_eq!(drain(&s, &mut c).len(), 1);
    assert_eq!(target.read_u8(0), !9);

    inject(&s, Injection::Hang);
    assert!(matches!(
        go(&s, c.suspend(&s, |_| {})),
        Err(Error::Timeout {
            waiting_for: Wait::Collapse,
            ..
        })
    ));
    assert_eq!(c.state(), State::Failed);
}

#[test]
fn fatal_reports_hold_the_buffers_until_the_core_is_off() {
    type Break = fn(&World);
    let breaks: [(Break, Fault); 4] = [
        (|s| s.with_device(|m, _| m.bite()), Fault::Watchdog),
        (
            |s| s.with_device(|m, cx| m.send(cx, 0x2_0008, &[0, 1, 5, 6])),
            Fault::System(5),
        ),
        (
            |s| {
                s.with_device(|m, cx| {
                    m.inject(Injection::Index);
                    m.send(cx, 0x2_0004, &[]);
                });
            },
            Fault::Index(2048),
        ),
        (
            |s| {
                s.with_device(|m, cx| {
                    m.inject(Injection::Runt);
                    m.send(cx, 0x2_0004, &[]);
                });
            },
            Fault::Message(0x2_0004),
        ),
    ];
    for (harm, fault) in breaks {
        let s = world(Core::Ipe);
        let mut c = started(&s, Core::Ipe);
        let id = configured(&s, &mut c);
        inject(&s, Injection::Hold);
        assert!(c.submit(&s, id, 1, frame(&s, 1).0).is_ok());
        s.advance(ms(1));
        harm(&s);
        assert_eq!(c.service(&s).err(), Some(Error::Device(fault)));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.poll(&s).err(), Some(Invalid::State.into()));
        assert!(c.reclaim().is_none());
        s.with_device(|m, _| m.restart());
        c.halted(&s).unwrap();
        assert_eq!(c.reclaim().unwrap().request, Some(1));
        go(&s, c.start(&s)).unwrap();
        configured(&s, &mut c);
    }
}

#[test]
fn a_full_queue_is_backpressure_and_the_rings_wrap() {
    let s = world(Core::Ipe);
    let mut c = started(&s, Core::Ipe);
    inject(&s, Injection::Hang);
    let mut sent = 0;
    while c.ping(&s, sent).is_ok() {
        sent += 1;
    }
    assert_eq!(sent, 511);
    assert_eq!(c.ping(&s, 0), Err(Invalid::Full.into()));
    let command = frame(&s, 1).0;
    assert_eq!(c.open(&s, Class::RealTime), Err(Invalid::Full.into()));
    assert_eq!((c.state(), command.len()), (State::Ready, 64));
    s.with_device(|m, _| m.repair());
    s.mmio().write(r::DOORBELL, 1);
    let mut seen = Vec::new();
    for round in 0..4 {
        s.advance(ms(20));
        seen.extend(events(&s, &mut c));
        for n in 0..300 {
            c.ping(&s, 1000 * round + n).unwrap();
        }
    }
    s.advance(ms(20));
    seen.extend(events(&s, &mut c));
    let expected = (0..511).chain((0..4).flat_map(|r| (0..300).map(move |n| 1000 * r + n)));
    assert_eq!(seen, expected.map(Event::Pong).collect::<Vec<_>>());
}

#[test]
fn logs_and_the_failure_reason_are_text() {
    let s = world(Core::Ipe);
    let mut c = started(&s, Core::Ipe);
    let mut text = [0; 32];
    assert_eq!(c.log(&s, &mut text), Ok(None));
    s.with_device(|m, cx| {
        m.say(cx, 0x5_0000_0001, "hello icp");
        m.say(cx, 2, "a line that is longer than the slice of the caller");
    });
    let first = c.log(&s, &mut text).unwrap().unwrap();
    assert_eq!((first.stamp, first.len), (0x5_0000_0001, 9));
    assert_eq!(&text[..9], b"hello icp");
    let second = c.log(&s, &mut text[..7]).unwrap().unwrap();
    assert_eq!((second.len, &text[..7]), (50, &b"a line "[..]));
    // Logs raise no interrupt.
    assert_eq!(c.irq_handle().take_irq().unwrap().0, 0);
    assert_eq!(c.failure_reason(&mut text), 0);
    s.with_device(|m, cx| {
        let at = m.word(r::GENERAL.at(r::REASON, 4).offset) + 4;
        cx.try_write(hw::BusAddr(at.into()), b"assert\0").unwrap();
        m.post(cx, Queue::Log, &[8, 0x2_0004]);
    });
    let n = c.failure_reason(&mut text);
    assert_eq!(&text[..n], b"assert");
    assert_eq!(c.log(&s, &mut text), Err(Fault::Message(0x2_0004).into()));
}

#[test]
fn refusals_mappings_and_strays() -> Result<()> {
    let s = world(Core::Ipe);
    let mut c = started(&s, Core::Ipe);
    let id = configured(&s, &mut c);
    let regions = [
        Region::new(0x8100_0000, 0x1000),
        Region::new(0x8200_0000, 4),
    ];
    for on in [true, false] {
        c.map(&s, id, on, &regions)?;
        assert_eq!(go(&s, c.settle(&s, id, |_| {})), Ok(Status::SUCCESS));
    }
    assert_eq!(c.map(&s, id, true, &[]), Err(Invalid::Regions.into()));
    inject(&s, Injection::Refuse);
    let refused = c.open(&s, Class::NonRealTime)?;
    let mut last = None;
    let status = go(&s, c.settle(&s, refused, |e| last = Some(plain(e))))?;
    assert!(!status.is_ok());
    let expected = Event::Done {
        session: refused,
        op: Op::Open,
        status,
    };
    assert_eq!(last, Some(expected));
    assert_eq!(c.abort(&s, refused), Err(Invalid::Session.into()));

    s.with_device(|m, cx| {
        // An answer to a command nobody sent, an unknown type, an event.
        m.send(cx, 0x102_000a, &[7, 99, 0, 0, 0, 0]);
        m.send(cx, 0x2_0004, &[]);
        m.send(cx, 0x2_0008, &[3, 6, 1, 2]);
    });
    let notice = Event::Notice {
        handle: 3,
        event: 6,
        data: [1, 2],
    };
    assert_eq!(
        events(&s, &mut c),
        [Event::Stray(0x102_000a), Event::Stray(0x2_0004), notice]
    );
    // A lost command times out and stays pending.
    inject(&s, Injection::Hang);
    c.abort(&s, id)?;
    assert!(matches!(
        go(&s, c.settle(&s, id, |_| {})),
        Err(Error::Timeout {
            waiting_for: Wait::Session,
            ..
        })
    ));
    assert_eq!(c.close(&s, id), Err(Invalid::Session.into()));

    let ofe = world(Core::Ofe);
    let mut c = started(&ofe, Core::Ofe);
    let id = configured(&ofe, &mut c);
    assert_eq!(
        c.map(&ofe, id, true, &regions),
        Err(Invalid::Regions.into())
    );
    Ok(())
}
