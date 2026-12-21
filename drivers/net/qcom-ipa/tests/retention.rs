//! Ordered AP retention under coalescing traffic, wake races and cancellation.
mod common;
use common::{Command, Lan, pending, stop};
use hw::{
    Window,
    time::{ms, us},
};
use qcom_gsi::{Group, QueueState, Slot, regs::CH_CMD};
use qcom_ipa::{
    Buffer, Data, Error, Invalid, State,
    power::Wake,
    regs::{self, Causes},
};
use qcom_ipa_model::{
    Fault,
    fixture::{self as f, COAL, Core, DOWN, Dma, Engine, LAN, Map, System},
};
const RECEIVE: u32 = (1 << COAL) | (1 << DOWN) | (1 << LAN);
struct Paths<'q, 'b> {
    cmd: Command<'q>,
    lan: Lan<'q, 'b>,
    down: Data<'q, 'b, Window<Map>, Dma, 2>,
    up: Lan<'q, 'b>,
}
impl<'q> Paths<'q, '_> {
    fn groups(&mut self) -> [Group<'_, 'q, Window<Map>, Dma>; 4] {
        [
            self.down.queue_mut().group(),
            self.lan.queue_mut().group(),
            self.cmd.queue_mut().group(),
            self.up.queue_mut().group(),
        ]
    }
    fn all(&mut self, state: QueueState) {
        assert!(self.groups().iter().all(|g| g.state() == state));
    }
}
fn exercise(scenario: impl FnOnce(&System, &mut Core<'_>, &mut Engine, &mut Paths<'_, '_>)) {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut cmd_slots = [Slot::new(); 16];
    let cmd = f::initialize(&s, &mut c, &mut g, &mut cmd_slots);
    let mut lan_slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let lan = f::start(&s, &mut c, &mut g, &mut lan_slots, &mut pool);
    let mut slots = [Slot::new(); 4];
    let mut tx = f::group(&s, s.mmio(), 7, [f::ring(&s, pipes[2], &mut slots)]);
    s.run(g.setup(&s, &mut tx)).unwrap();
    s.run(g.start(&s, &mut tx)).unwrap();
    let mut pool = [Buffer::new(s.alloc(256, 64))];
    let up = Data::new(tx, [pipes[2]], &mut pool).unwrap();
    let mut down_slots = [Slot::new(); 4];
    let mut coal_slots = [Slot::new(); 4];
    let mut rx = f::group(
        &s,
        s.mmio(),
        4,
        [
            f::ring(&s, pipes[3], &mut down_slots),
            f::ring(&s, pipes[4], &mut coal_slots),
        ],
    );
    s.run(g.setup(&s, &mut rx)).unwrap();
    s.run(g.start(&s, &mut rx)).unwrap();
    let mut pool = [Buffer::new(s.alloc(512, 64)), Buffer::new(s.alloc(512, 64))];
    let mut down = Data::new(rx, [pipes[3], pipes[4]], &mut pool).unwrap();
    down.post(&s, 0, 0).unwrap();
    down.post(&s, 1, 1).unwrap();
    let mut paths = Paths { cmd, lan, down, up };
    c.interrupts(RECEIVE, RECEIVE).unwrap();
    s.with_device(|m, _| m.gsi.commands.clear());
    scenario(&s, &mut c, &mut g, &mut paths);
    assert_eq!(c.state(), State::Running);
    paths.all(QueueState::Running);
    s.run(g.release(&s, paths.up.queue_mut())).unwrap();
    s.run(g.release(&s, paths.down.queue_mut())).unwrap();
    while paths.down.cancelled().unwrap().is_some() {}
    stop(&s, &mut c, &mut g, &mut paths.cmd, &mut paths.lan);
    let records = s.records();
    assert_eq!(probe::audit::fences(&records, f::MAP).next(), None);
    assert_eq!(probe::audit::sync(&records, f::MAP).next(), None);
}
fn commands(s: &System) -> Vec<u32> {
    s.with_device(|m, _| {
        m.gsi
            .commands
            .iter()
            .filter(|(r, _)| *r == CH_CMD)
            .map(|(_, w)| *w)
            .collect()
    })
}
#[test]
fn sleep_wake_and_retained_dma() {
    exercise(|s, c, g, p| {
        assert!(c.pending_wake().is_err());
        let start = s.now();
        assert_eq!(s.run(c.suspend(s, g, &mut p.groups())), Ok(None));
        assert!(s.now().since(start) >= ms(1));
        assert_eq!(c.state(), State::Suspended);
        assert_eq!(c.pending_wake(), Ok(None));
        p.all(QueueState::Paused);
        assert!(p.up.send(s, 0, 0, b"busy").is_err());
        s.with_device(|m, cx| {
            assert!(!m.raw(cx, COAL, b"wake"));
            assert!(!m.raw(cx, DOWN, b"wake"));
            assert_eq!(m.gsi.rx.len(), 3);
        });
        let mask = (1 << COAL) | (1 << DOWN);
        assert_eq!(c.pending_wake(), Ok(Some(Wake::Endpoint(mask))));
        s.run(c.resume(s, g, &mut p.groups())).unwrap();
        let order = [8, 7, 6, 4, 5];
        let expected: Vec<_> = [2, 1]
            .into_iter()
            .flat_map(|op| order.map(|id| op << 24 | id))
            .collect();
        assert_eq!(commands(s), expected);
        let irq = c.service(s).unwrap();
        assert_eq!(irq.suspended, mask);
        assert_eq!(c.notifications().suspended, mask);
        assert!(s.with_device(|m, cx| m.raw(cx, COAL, b"retained")));
        let completion = p.down.poll(s).unwrap().unwrap();
        assert_eq!(
            (completion.slot, completion.length, completion.endpoint),
            (1, 8, COAL)
        );
        p.up.send(s, 0, 0, b"active").unwrap();
        assert_eq!(p.up.poll(s).unwrap().unwrap().length, 6);
    });
}
#[test]
fn all_groups_and_wake_masks_required() {
    exercise(|s, c, g, p| {
        assert!(
            s.run(c.suspend(s, g, &mut [] as &mut [Group<'_, '_, Window<Map>, Dma>]))
                .is_err()
        );
        let mut groups = p.groups();
        assert!(s.run(c.suspend(s, g, &mut groups[..3])).is_err());
        groups.swap(1, 2);
        assert_eq!(
            s.run(c.suspend(s, g, &mut groups)),
            Err(Invalid::Direction.into())
        );
        groups.swap(1, 2);
        groups.swap(0, 1);
        assert_eq!(
            s.run(c.suspend(s, g, &mut groups)),
            Err(Invalid::Direction.into())
        );
        groups.swap(0, 1);
        c.interrupts(1 << LAN, 0).unwrap();
        assert_eq!(
            s.run(c.suspend(s, g, &mut groups)),
            Err(Invalid::Wake.into())
        );
        assert_eq!(commands(s), Vec::<u32>::new());
    });
}
#[test]
fn no_pause_with_staged_or_pending_transfers() {
    exercise(|s, c, g, p| {
        p.up.write(0, 0, b"pending").unwrap();
        p.up.stage(0, 0, 7, true).unwrap();
        assert_eq!(
            s.run(c.suspend(s, g, &mut p.groups())),
            Ok(Some(Wake::Queue(7)))
        );
        p.up.publish(s, 0).unwrap();
        assert_eq!(
            s.run(c.suspend(s, g, &mut p.groups())),
            Ok(Some(Wake::Queue(7)))
        );
        p.up.poll(s).unwrap().unwrap();
        assert!(s.with_device(|m, cx| m.raw(cx, DOWN, b"incoming")));
        for _ in 0..2 {
            assert_eq!(
                s.run(c.suspend(s, g, &mut p.groups())),
                Ok(Some(Wake::Queue(4)))
            );
        }
        p.down.poll(s).unwrap().unwrap();
        assert_eq!(
            s.run(c.suspend(s, g, &mut p.groups())),
            Ok(Some(Wake::Queue(4)))
        );
        assert_eq!(commands(s), Vec::<u32>::new());
        p.down.post(s, 0, 0).unwrap();
        s.run(c.suspend(s, g, &mut p.groups())).unwrap();
        s.run(c.resume(s, g, &mut p.groups())).unwrap();
    });
}
#[test]
fn open_frames_or_wake_roll_back_before_stopping_producers() {
    exercise(|s, c, g, p| {
        let aggregates = 1 << LAN;
        s.with_device(|m, _| m.inject(Fault::Coalescing(11)));
        assert_eq!(
            s.run(c.suspend(s, g, &mut p.groups())),
            Ok(Some(Wake::Coalescing(11)))
        );
        p.all(QueueState::Running);
        assert_eq!(commands(s).len(), 6);
        s.with_device(|m, _| {
            m.inject(Fault::Coalescing(0));
            m.set(regs::STATE_AGGR_ACTIVE, aggregates);
        });
        assert_eq!(
            s.run(c.suspend(s, g, &mut p.groups())),
            Ok(Some(Wake::Aggregate(aggregates)))
        );
        s.with_device(|m, _| {
            m.set(regs::STATE_AGGR_ACTIVE, 0);
            m.activity(1 << DOWN, 0);
        });
        assert_eq!(
            s.run(c.suspend(s, g, &mut p.groups())),
            Ok(Some(Wake::Endpoint(1 << DOWN)))
        );
        assert_eq!(c.service(s).unwrap().suspended, 1 << DOWN);
        assert_eq!(
            s.run(c.suspend(s, g, &mut p.groups())),
            Ok(Some(Wake::Endpoint(1 << DOWN)))
        );
        c.notifications();
        s.with_device(|m, _| m.activity(0, 1 << DOWN));
        assert_eq!(
            s.run(c.suspend(s, g, &mut p.groups())),
            Ok(Some(Wake::Interrupt(Causes::DROP)))
        );
        c.service(s).unwrap();
        assert_eq!(
            s.run(c.suspend(s, g, &mut p.groups())),
            Ok(Some(Wake::Notification))
        );
        assert_eq!(c.notifications().dropped, 1 << DOWN);
        assert_eq!(commands(s).len(), 36);
    });
}
#[test]
fn late_dma_survives_rollback() {
    exercise(|s, c, g, p| {
        // First STOP targets the coalescing channel. The default receiver
        // can still complete a packet before the group becomes quiet.
        s.with_device(|m, _| m.gsi.latency = us(12));
        pending(c.suspend(s, g, &mut p.groups()));
        assert_eq!(c.state(), State::Suspending);
        assert!(s.with_device(|m, cx| m.raw(cx, DOWN, b"late data")));
        assert_eq!(
            s.run(c.suspend(s, g, &mut p.groups())),
            Ok(Some(Wake::Queue(4)))
        );
        assert_eq!(p.down.poll(s).unwrap().unwrap().length, 9);
        assert_eq!(commands(s).len(), 4);
    });
}
#[test]
fn dropped_stop_start_and_rollback_are_resumable() {
    exercise(|s, c, g, p| {
        s.with_device(|m, _| m.gsi.latency = us(20));
        pending(c.suspend(s, g, &mut p.groups()));
        let mut wrong = p.groups();
        wrong.swap(2, 3);
        assert_eq!(
            s.run(c.suspend(s, g, &mut wrong)),
            Err(Error::Invalid(Invalid::State))
        );
        s.run(c.resume(s, g, &mut p.groups())).unwrap();
        assert_eq!(commands(s).len(), 4);
        assert_eq!(
            s.run_within(us(400), c.suspend(s, g, &mut p.groups())),
            None
        );
        assert_eq!(c.state(), State::Suspending);
        assert!(s.with_device(|m, cx| !m.raw(cx, DOWN, b"late wake")));
        assert_eq!(
            s.run_within(us(1010), c.suspend(s, g, &mut p.groups())),
            None
        );
        assert_eq!(c.state(), State::Resuming);
        assert_eq!(
            s.run(c.suspend(s, g, &mut p.groups())),
            Ok(Some(Wake::Endpoint(1 << DOWN)))
        );
        c.service(s).unwrap();
        c.notifications();
        assert_eq!(s.run(c.suspend(s, g, &mut p.groups())), Ok(None));
        pending(c.resume(s, g, &mut p.groups()));
        assert_eq!(c.state(), State::Resuming);
        s.run(c.resume(s, g, &mut p.groups())).unwrap();
        assert_eq!(commands(s).len(), 20);
    });
}
