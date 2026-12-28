//! The firmware schedules: contexts, dispatch, memory for the firmware,
//! preemption, failures and what comes back after them.
#![allow(clippy::many_single_char_names, reason = "as in the other test files")]
mod common;
use adreno_gen8::hfi::Bad;
use adreno_gen8::sched::{Bell, Context, Event, Kind, Options, Settled};
use adreno_gen8::{
    Config, Controller, Error, Fault, Invalid, IrqHandle, Outcome, Result, Scheduling,
    StallsTerminated, State, Stream, Table, Taken, Wait,
};
use adreno_gen8_model::{Injection, Model, ModelConfig, Stream as Commands};
use common::{
    CODE, DATA, Finder, Gmu, HANG, LEVEL, PAGE, PATIENCE, Regs, Rest, Work, World, clean, config,
    gmu, map, power_up, space, windows, words, work,
};
use core::time::Duration;
use gpu::Point;
use hw::time::{ms, us};

struct Rig<'a> {
    s: &'a World,
    gpu: Controller<Regs>,
    gmu: Gmu,
    w: Work,
    kernel: Table,
    bell: Bell<Regs>,
    irq: IrqHandle<Regs>,
    find: Finder<'a>,
    done: Vec<(Point, Outcome)>,
    events: Vec<Event>,
}

fn cold_with<'a>(s: &'a World, cfg: &Config) -> Rig<'a> {
    let gmu = gmu(s);
    let w = work(s, &gmu);
    let kernel = space(s, w.globals(), 1, 0);
    let gpu = Controller::new(windows(&s.mmio()), *cfg, LEVEL);
    let r = Rig {
        s,
        bell: gpu.bell(),
        irq: gpu.scheduler_irq_handle(),
        gpu,
        gmu,
        w,
        kernel,
        find: Finder {
            s,
            asked: Vec::new(),
            refuse: None,
        },
        done: Vec::new(),
        events: Vec::new(),
    };
    r.power();
    r
}
fn up_with<'a>(s: &'a World, cfg: &Config) -> Rig<'a> {
    let mut r = cold_with(s, cfg);
    r.start().unwrap();
    r
}
fn up(s: &World) -> Rig<'_> {
    up_with(s, &config())
}
fn world() -> World {
    common::world()
}

impl Rig<'_> {
    fn power(&self) {
        self.s.with_device(|m, _| {
            for page in self.w.mappings() {
                m.maps.map_gmu(page.va, page.pa, page.len);
            }
        });
        power_up(self.s, &self.gmu, self.kernel);
    }
    fn start(&mut self) -> Result<()> {
        let s = self.s;
        let mut rest = Rest { s, refuse: None };
        let (gmu, w, find) = (&mut self.gmu, &mut self.w, &mut self.find);
        let f = self.gpu.start_scheduled(s, gmu, w, &mut rest, find);
        s.run_within(PATIENCE, f).expect("start ends")
    }
    fn space(&self, asid: u16, tag: u32) -> Table {
        space(self.s, self.w.globals(), asid, tag)
    }
    fn code(&self, to: Table, va: u64, c: &Commands) -> Stream {
        common::code(self.s, to, va, c)
    }
    fn open(&mut self, table: Table, priority: u8, timeline: u32) -> Context {
        let options = Options {
            priority,
            ..Options::default()
        };
        let c = self.w.open(table, options, timeline).unwrap();
        self.register(c).unwrap();
        c
    }
    fn register(&mut self, c: Context) -> Result<()> {
        let f = self.gpu.register(self.s, &mut self.gmu, &mut self.w, c);
        self.s.run_within(PATIENCE, f).expect("register ends")
    }
    fn submit(&mut self, c: Context, streams: &[Stream]) -> Point {
        self.w.submit(self.s, &self.bell, c, streams, true).unwrap()
    }
    /// The interrupt handlers and what they wake.
    fn serve(&mut self) {
        while self.s.with_device(|m, _| m.core_line()) {
            match self.irq.take_irq().unwrap() {
                Taken::Fenced => self.s.advance(us(1)),
                Taken::Irq(_) => {}
                Taken::Nothing => break,
            }
        }
        while self.s.with_device(|m, _| m.gmu_line()) {
            let irq = self.irq.take_gmu_irq().unwrap().expect("a cause");
            if irq.has_messages() {
                self.look();
            }
        }
    }
    fn look(&mut self) {
        while let Some(e) = self.w.service(self.s, &mut self.gmu).unwrap() {
            self.events.push(e);
        }
        while let Some(c) = self.w.poll(self.s) {
            self.done.push((c.point, c.outcome));
        }
    }
    /// Until nothing is outstanding or something has failed.
    fn settle(&mut self) -> Option<Bad> {
        for i in 0..4000 {
            self.serve();
            let failed = self.events.iter().find_map(|e| match e {
                Event::Failed(bad) => Some(*bad),
                _ => None,
            });
            if failed.is_some() || self.w.outstanding() == 0 {
                return failed;
            }
            self.s.advance(us(if i < 1000 { 5 } else { 50 }));
        }
        panic!(
            "neither done nor failed: {} left, {:?}, {}",
            self.w.outstanding(),
            self.w.running(self.s),
            self.s.with_device(|m, _| m.scheduling())
        );
    }
    fn cut(&mut self) {
        self.s.with_device(Model::power_down);
        self.gpu.power_lost(self.s, &mut self.w);
        assert_eq!(self.gpu.state(), State::Asleep);
    }
    fn down(&mut self) -> Result<()> {
        let s = self.s;
        let f = self.gpu.stop(s, &mut self.w);
        s.run_within(PATIENCE, f).expect("stop ends")?;
        let f = self.gpu.slumber(s, &mut self.gmu);
        s.run_within(PATIENCE, f).expect("slumber ends")?;
        self.cut();
        Ok(())
    }
    /// From any state to unpowered and settled.
    fn fall(&mut self, ttbr0: Option<u64>) -> Option<Settled> {
        let s = self.s;
        let _capture = self.gpu.abort(s, &mut self.w).unwrap();
        s.with_device(|m, _| m.terminate());
        let f = self.gpu.suspend(s, StallsTerminated);
        let core = s.run_within(PATIENCE, f).expect("suspend ends").unwrap();
        if core.is_on() {
            s.with_device(Model::cut_core);
        }
        let f = self.gpu.sleep(s, core);
        s.run_within(PATIENCE, f).expect("sleep ends").unwrap();
        self.cut();
        self.events.clear();
        let settled = self.w.settle(s, &mut self.gmu, HANG, ttbr0).unwrap();
        // Again changes nothing.
        assert_eq!(self.w.settle(s, &mut self.gmu, HANG, ttbr0), Ok(None));
        settled
    }
    fn rise(&mut self, keep: impl FnMut(Context, Point) -> bool) {
        self.power();
        self.start().unwrap();
        self.resume(keep).unwrap();
    }
    fn resume(&mut self, keep: impl FnMut(Context, Point) -> bool) -> Result<()> {
        let (gmu, w) = (&mut self.gmu, &mut self.w);
        let f = self.gpu.resume(self.s, gmu, w, keep);
        self.s.run_within(PATIENCE, f).expect("resume ends")?;
        self.look();
        Ok(())
    }
    fn close(&mut self, c: Context) -> Result<()> {
        let now = self.s.now();
        self.w.close(self.s, &mut self.gmu, &self.bell, c, now)
    }
    fn outcomes(&mut self) -> Vec<(u32, u64, Outcome)> {
        let all = self.done.drain(..);
        all.map(|(p, o)| (p.timeline, p.seqno, o)).collect()
    }
}

const DONE: Outcome = Outcome::Done;

#[test]
fn work_in_two_spaces() {
    let s = world();
    let mut r = up(&s);
    let (a, b) = (r.space(0x10, 7), r.space(0x11, 8));
    let (out_a, out_b) = (map(&s, a, DATA, &[]), map(&s, b, DATA, &[]));
    let draw = |v| Commands::new().bin(DATA + 8, v).work(300).draw(DATA, v);
    let (ja, jb) = (r.code(a, CODE, &draw(5)), r.code(b, CODE, &draw(6)));
    let (ca, cb) = (r.open(a, 8, 1), r.open(b, 8, 2));
    for _ in 0..3 {
        r.submit(ca, &[ja, ja]);
        r.submit(cb, &[jb]);
    }
    // Nothing at all to run is work too.
    r.submit(ca, &[]);
    assert_eq!(r.w.outstanding(), 7);
    assert_eq!(r.settle(), None);
    let mut all = r.outcomes();
    all.sort_by_key(|o| (o.0, o.1));
    let want = [(1, 1), (1, 2), (1, 3), (1, 4), (2, 1), (2, 2), (2, 3)];
    assert_eq!(all, want.map(|(t, n)| (t, n, DONE)));
    assert_eq!((words(&out_a, 1), words(&out_b, 1)), (vec![5], vec![6]));
    assert_eq!((words(&out_a, 3)[2], words(&out_b, 3)[2]), (5, 6));
    // The core sleeps in between, and the firmware wakes it.
    s.advance(ms(2));
    assert!(!s.with_device(|m, _| m.core_on()));
    r.submit(cb, &[jb]);
    assert_eq!(r.settle(), None);
    assert_eq!(r.outcomes(), [(2, 4, DONE)]);
    r.down().unwrap();
    clean(&s);
}

/// The queue of a context wraps in the middle of messages.
#[test]
fn many_submissions() {
    let s = common::quick();
    let mut r = up(&s);
    let a = r.space(0x10, 7);
    let out = map(&s, a, DATA, &[]);
    let c = r.open(a, 0, 3);
    let mut n = 0;
    for round in 0..40u32 {
        for i in 0..=(round % 24) {
            n += 1;
            let job = Commands::new().store(DATA + u64::from(n) * 4 % 0x1000, n);
            let job = r.code(a, CODE + u64::from(i) * 0x1000, &job);
            r.submit(c, &vec![job; 1 + (i % 3) as usize]);
        }
        assert_eq!(r.settle(), None);
        // The code pages are used again.
    }
    let all = r.outcomes();
    let want: Vec<_> = (1..=u64::from(n)).map(|i| (3, i, DONE)).collect();
    assert_eq!(all, want);
    assert!(words(&out, 1024).contains(&n));
    clean(&s);
}

#[test]
fn what_a_submission_may_be() {
    let s = world();
    let mut r = up(&s);
    let a = r.space(0x10, 7);
    let c = r.w.open(a, Options::default(), 1).unwrap();
    let ok = r.code(a, CODE, &Commands::new());
    let ok = Stream { dwords: 1, ..ok };
    let refused = |r: &mut Rig<'_>, c, streams: &[Stream]| {
        let e = r.w.submit(r.s, &r.bell, c, streams, false).unwrap_err();
        let Error::Invalid(e) = e else { panic!("{e}") };
        e
    };
    assert_eq!(refused(&mut r, c, &[]), Invalid::Unregistered);
    r.register(c).unwrap();
    r.register(c).unwrap();
    assert!(r.w.is_registered(c));
    let four = Invalid::Streams { have: 4, max: 3 };
    assert_eq!(refused(&mut r, c, &[ok; 4]), four);
    for (va, dwords) in [(CODE + 2, 1), (CODE, 0), (CODE, 1 << 20), (1 << 49, 1)] {
        assert_eq!(
            refused(&mut r, c, &[Stream { va, dwords }]),
            Invalid::Stream { va }
        );
    }
    s.with_device(|m, cx| m.inject(cx, Injection::Mute));
    for _ in 0..24 {
        r.submit(c, &[]);
    }
    assert_eq!(refused(&mut r, c, &[]), Invalid::Full);
    let sixteen = Options {
        priority: 16,
        ..Options::default()
    };
    assert_eq!(r.w.open(a, sixteen, 1), Err(Invalid::Priority(16).into()));
    for i in 0..5 {
        r.w.open(a, Options::default(), i).unwrap();
    }
    let e = r.w.open(a, Options::default(), 9);
    assert_eq!(e, Err(Invalid::Contexts.into()));
    // The other way to submit is not open now.
    let mut q = common::queue(&s);
    assert_eq!(
        q.submit(&s, &r.gpu.doorbell(), a, &[]).unwrap_err(),
        Invalid::Asleep.into()
    );
}

/// The first start finds memory for everything, a later one asks for the
/// same and gets it, cleared where that is wanted.
#[test]
fn memory_for_the_firmware() {
    let s = world();
    let mut r = up(&s);
    let asked = core::mem::take(&mut r.find.asked);
    let kinds: Vec<_> = asked.iter().map(|w| w.kind).collect();
    assert_eq!(kinds, [1, 1, 1, 1, 2, 22, 0, 19, 4]);
    let cached = asked[6].gmu.unwrap();
    assert_eq!(cached.va, 0x10_0000);
    assert_eq!((asked[6].gpu, asked[6].bytes), (None, 0x2000));
    assert_eq!(asked[8].gmu, None);
    assert_eq!(
        asked[8].bytes,
        (4usize * (18 * 1024 + 4)).next_multiple_of(PAGE)
    );
    // Nothing overlaps.
    let mut gpu: Vec<_> = r.w.globals().map(|g| (g.va, g.va + g.len)).collect();
    gpu.sort_unstable();
    assert!(gpu.windows(2).all(|w| w[0].1 <= w[1].0));
    assert_eq!(gpu.len(), 3 + 6);
    r.down().unwrap();
    r.power();
    r.start().unwrap();
    assert_eq!(r.find.asked, [] as [adreno_gen8::sched::Want; 0]);
    clean(&s);
    r.down().unwrap();
    let (_pages, grants) = r.w.into_buffers();
    assert_eq!(grants.iter().flatten().count(), 9);
    assert_eq!(
        grants.iter().flatten().filter(|g| g.mem.is_some()).count(),
        7
    );
}

#[test]
fn memory_that_cannot_be_had() {
    for kind in [1, 4, 22] {
        let s = world();
        let mut r = cold_with(&s, &config());
        r.find.refuse = Some(kind);
        assert_eq!(r.start(), Err(Fault::Memory { kind }.into()));
        // It can be tried again.
        r.find.refuse = None;
        r.fall(None);
        r.power();
        r.start().unwrap();
        clean(&s);
    }
}

#[test]
fn a_context_leaves() {
    let s = world();
    let mut r = up(&s);
    let a = r.space(0x10, 7);
    let long = r.code(a, CODE, &Commands::new().work(100_000));
    let c = r.open(a, 8, 1);
    r.submit(c, &[long]);
    r.submit(c, &[long]);
    r.close(c).unwrap();
    r.close(c).unwrap();
    let e = r.w.submit(&s, &r.bell, c, &[], false);
    assert_eq!(e.unwrap_err(), Invalid::Unregistered.into());
    assert!(r.w.holds(a));
    assert_eq!(r.gpu_stop_error(), Invalid::Busy.into());
    s.advance(us(110));
    r.serve();
    // Not before its work has ended.
    assert_eq!(r.events, []);
    assert_eq!(r.settle(), None);
    s.advance(us(50));
    r.serve();
    assert_eq!(r.outcomes(), [(1, 1, DONE), (1, 2, DONE)]);
    assert_eq!(r.events, [Event::Closed(c)]);
    assert!(!r.w.holds(a));
    assert_eq!(s.with_device(|m, _| m.contexts()), 0);
    // Its handle is worth nothing any more, also after someone else has the
    // place.
    let d = r.open(a, 8, 2);
    assert_ne!(c, d);
    assert_eq!(r.close(c), Err(Invalid::Context.into()));
    r.submit(d, &[]);
    assert_eq!(r.settle(), None);
    assert_eq!(r.outcomes(), [(2, 1, DONE)]);
    // One the firmware never knew, and one while it sleeps.
    let e = r.w.open(a, Options::default(), 3).unwrap();
    r.close(e).unwrap();
    r.look();
    assert_eq!(r.events[1..], [Event::Closed(e)]);
    r.down().unwrap();
    r.close(d).unwrap();
    r.look();
    assert_eq!(r.events[2..], [Event::Closed(d)]);
    clean(&s);
}
impl Rig<'_> {
    fn gpu_stop_error(&mut self) -> Error {
        let f = self.gpu.stop(self.s, &mut self.w);
        self.s
            .run_within(PATIENCE, f)
            .expect("it ends")
            .unwrap_err()
    }
}

/// The answer to a goodbye comes while someone waits for another answer.
#[test]
fn a_goodbye_in_between() {
    let s = world();
    let mut r = up(&s);
    let a = r.space(0x10, 7);
    let c = r.open(a, 8, 1);
    r.close(c).unwrap();
    let f = r.gpu.set_level(&s, &mut r.gmu, Some(0), None, None);
    s.run_within(PATIENCE, f).unwrap().unwrap();
    r.look();
    assert_eq!(r.events, [Event::Closed(c)]);
}

/// The firmware never says goodbye.
#[test]
fn a_context_that_stays() {
    let s = world();
    let mut r = up(&s);
    let a = r.space(0x10, 7);
    let c = r.open(a, 8, 1);
    s.with_device(|m, cx| m.inject(cx, Injection::Mute));
    r.close(c).unwrap();
    assert!(!r.w.is_overdue(s.now()));
    assert!(r.w.is_overdue(s.now() + ms(30_000)));
    s.with_device(|m, _| m.repair());
    assert_eq!(r.fall(None), None);
    r.rise(|_, _| true);
    r.look();
    assert_eq!(r.events, [Event::Closed(c)]);
    clean(&s);
}

/// Urgent work does not wait for other work to end.
#[test]
fn preemption() {
    for preempts in [true, false] {
        let cfg = Config {
            scheduling: Scheduling {
                preemption: Scheduling::LINUX.preemption.filter(|_| preempts),
                ..Scheduling::LINUX
            },
            ..config()
        };
        let s = world();
        let mut r = up_with(&s, &cfg);
        let (a, b) = (r.space(0x10, 7), r.space(0x11, 8));
        let (out_a, out_b) = (map(&s, a, DATA, &[]), map(&s, b, DATA, &[]));
        let mut slow = Commands::new().draw(DATA, 1);
        for _ in 0..100 {
            slow = slow.work(5000);
        }
        let slow = r.code(a, CODE, &slow.draw(DATA + 4, 2));
        let quick = r.code(b, CODE, &Commands::new().draw(DATA, 3));
        let (low, high) = (r.open(a, 15, 1), r.open(b, 0, 2));
        r.submit(low, &[slow]);
        s.advance(us(100));
        r.submit(high, &[quick]);
        assert_eq!(r.settle(), None);
        let order: Vec<_> = r.outcomes().iter().map(|o| o.0).collect();
        assert_eq!(order, if preempts { [2, 1] } else { [1, 2] });
        assert_eq!((words(&out_a, 2), words(&out_b, 1)), (vec![1, 2], vec![3]));
        let times = u32::from(preempts);
        assert_eq!(r.w.preemptions(), [times, 0, times, 0]);
        assert_eq!(s.with_device(|m, _| m.interruptions()), times);
        clean(&s);
    }
}

fn hung(error: u32, job: &Commands, check: impl Fn(&Bad), condemned: bool) {
    let s = world();
    let mut r = up(&s);
    let (a, b) = (r.space(0x10, 7), r.space(0x11, 8));
    let (out_a, out_b) = (map(&s, a, DATA, &[]), map(&s, b, DATA, &[]));
    let count = |n: u64| Commands::new().draw(DATA + n * 4, 1);
    let bad = r.code(a, CODE, job);
    let (ca, cb) = (r.open(a, 8, 1), r.open(b, 8, 2));
    let good = [
        r.code(a, CODE + 0x1000, &count(1)),
        r.code(b, CODE, &count(1)),
    ];
    let more = [
        r.code(a, CODE + 0x2000, &count(2)),
        r.code(b, CODE + 0x1000, &count(2)),
    ];
    r.submit(ca, &[good[0]]);
    r.submit(cb, &[good[1]]);
    r.submit(ca, &[bad]);
    r.submit(cb, &[more[1]]);
    r.submit(ca, &[more[0]]);
    let why = r.settle().expect("it fails");
    assert_eq!((why.error, why.graphics.context), (error, 1));
    assert!(why.is_fatal());
    check(&why);
    let settled = r
        .fall(None)
        .unwrap_or_else(|| panic!("nobody named: {why:?}"));
    assert_eq!((settled.context, settled.point.seqno), (ca, 2));
    assert_eq!(settled.condemned, condemned);
    // Nothing goes on before the others are back.
    r.power();
    r.start().unwrap();
    assert!(!r.w.is_registered(ca));
    let e = r.w.submit(&s, &r.bell, ca, &[], false).unwrap_err();
    assert_eq!(e, Invalid::Unregistered.into());
    r.register(ca).unwrap();
    let e = r.w.submit(&s, &r.bell, ca, &[], false).unwrap_err();
    assert_eq!(e, Invalid::Replay.into());
    r.resume(|c, _| c != ca || !condemned).unwrap();
    if condemned {
        // Whoever waits for the numbers in memory sees the dropped ones too.
        let ended = r.w.globals().next().unwrap().pa.0 + 40 + 8;
        let ended = s.with_device(|_, cx| cx.read_u32_le(hw::BusAddr(ended)));
        assert_eq!(ended, 3);
    }
    assert_eq!(r.settle(), None);
    let mut all = r.outcomes();
    all.sort_by_key(|o| (o.0, o.1));
    let last = if condemned { Outcome::Dropped } else { DONE };
    let want = [
        (1, 1, DONE),
        (1, 2, Outcome::Failed(HANG)),
        (1, 3, last),
        (2, 1, DONE),
        (2, 2, DONE),
    ];
    assert_eq!(all, want);
    let ran = u32::from(!condemned);
    assert_eq!(
        (words(&out_a, 3), words(&out_b, 3)),
        (vec![0, 1, ran], vec![0, 1, 1])
    );
    // Numbers go on after those that were dropped.
    r.submit(ca, &[good[0]]);
    assert_eq!(r.settle(), None);
    assert_eq!(r.outcomes(), [(1, 4, DONE)]);
    r.down().unwrap();
    clean(&s);
}

#[test]
fn the_firmware_names_the_culprit() {
    hung(601, &Commands::new().hang(), |_| {}, false);
    hung(
        603,
        &Commands::new().spin(),
        |b| assert_eq!(b.reset, 2),
        true,
    );
    // BV is ahead, so it meets them first.
    let opcode = Commands::new().packet(0x48, &[0; 7]);
    hung(610, &opcode, |b| assert_eq!(b.registers[3], 0x48), false);
    let register = Commands::new().register(0x800, 1);
    let protection = |b: &Bad| assert_eq!(b.registers[4] & 0x3_ffff, 0x800);
    hung(611, &register, protection, false);
}

/// A page fault that stalls: the SMMU's owner knows before the firmware
/// does, and the space says whose it was.
#[test]
fn a_page_fault() {
    let s = world();
    let mut r = up(&s);
    let (a, b) = (r.space(0x10, 7), r.space(0x11, 8));
    let wild = r.code(b, CODE, &Commands::new().draw(0x66_0000_0000, 1));
    let (ca, cb) = (r.open(a, 8, 1), r.open(b, 8, 2));
    r.submit(cb, &[wild]);
    r.submit(ca, &[]);
    s.advance(us(100));
    let f = s.with_device(|m, _| m.take_fault()).expect("a fault");
    assert!(f.is_stalled() && f.ttbr0 == b.ttbr0 && f.contextidr == 8);
    assert_eq!(f.far, 0x66_0000_0000);
    let settled = r.fall(Some(f.ttbr0)).unwrap();
    assert_eq!((settled.context, settled.condemned), (cb, false));
    r.rise(|_, _| true);
    assert_eq!(r.settle(), None);
    let mut all = r.outcomes();
    all.sort_by_key(|o| o.0);
    assert_eq!(all, [(1, 1, DONE), (2, 1, Outcome::Failed(HANG))]);
    clean(&s);
}

/// The one in the space of a fault is behind the most urgent one.
#[test]
fn whose_fault_among_the_interrupted() {
    let s = world();
    let mut r = up(&s);
    let (a, b) = (r.space(0x10, 7), r.space(0x11, 8));
    let slow = r.code(a, CODE, &Commands::new().work(50_000).work(50_000));
    let hang = r.code(b, CODE, &Commands::new().work(400_000).hang());
    let (low, high) = (r.open(a, 15, 1), r.open(b, 0, 2));
    r.submit(low, &[slow]);
    s.advance(us(90));
    r.submit(high, &[hang]);
    s.advance(us(80));
    // Both have started.
    assert_eq!(r.w.running(&s), Some(2));
    let settled = r.fall(Some(a.ttbr0)).unwrap();
    assert_eq!(settled.context, low);
    r.rise(|c, _| c != high);
    assert_eq!(r.settle(), None);
    clean(&s);
}

/// Errors for the log only.
#[test]
fn an_error_that_does_not_stop() {
    let s = world();
    let mut r = up(&s);
    let a = r.space(0x10, 7);
    let c = r.open(a, 8, 1);
    for error in [650, 651, 652, 654, 655] {
        s.with_device(|m, cx| m.inject(cx, Injection::Bad(error)));
        // Also if someone waits for an answer.
        let d = r.w.open(a, Options::default(), 9).unwrap();
        r.register(d).unwrap();
        r.close(d).unwrap();
        s.advance(us(100));
        r.look();
        let events = core::mem::take(&mut r.events);
        assert!(matches!(events[0], Event::Refused(b) if b.error == error));
        assert_eq!(events[1], Event::Closed(d));
    }
    r.submit(c, &[]);
    assert_eq!(r.settle(), None);
    // And one that does, while someone waits.
    s.with_device(|m, cx| m.inject(cx, Injection::Bad(653)));
    let f = r.gpu.set_level(&s, &mut r.gmu, Some(0), None, None);
    let e = s.run_within(PATIENCE, f).unwrap();
    assert_eq!(e, Err(Fault::Context { error: 653 }.into()));
    r.look();
    assert!(matches!(r.events[..], [Event::Failed(b)] if b.registers[2] == 1 << 12));
}

/// The message about the end of work is only a hint.
#[test]
fn a_lost_interrupt() {
    let s = world();
    let mut r = up(&s);
    let a = r.space(0x10, 7);
    let c = r.open(a, 8, 1);
    r.serve();
    s.with_device(|m, cx| m.inject(cx, Injection::DropInterrupts(1)));
    r.submit(c, &[]);
    s.advance(us(200));
    r.serve();
    assert_eq!(r.w.outstanding(), 1);
    r.look();
    assert_eq!(r.outcomes(), [(1, 1, DONE)]);
}

/// Numbers that a broken firmware or a stray write leaves are not believed.
#[test]
fn numbers_of_nonsense() {
    let s = world();
    let mut r = up(&s);
    let a = r.space(0x10, 7);
    let c = r.open(a, 8, 1);
    s.with_device(|m, cx| m.inject(cx, Injection::Mute));
    r.submit(c, &[]);
    let memstore = r.w.globals().next().unwrap().pa;
    for raw in [2u32, 0x8000_0000, u32::MAX] {
        s.with_device(|_, cx| {
            cx.write_u32_le(hw::BusAddr(memstore.0 + 40), raw);
            cx.write_u32_le(hw::BusAddr(memstore.0 + 48), raw);
        });
        assert_eq!(r.w.poll(&s), None);
        assert_eq!(r.w.running(&s), None);
    }
}

/// The host stops everything at any moment. Nobody is to blame, and all of
/// it runs once or again, in order.
#[test]
fn at_every_moment() {
    for t in 0..100u64 {
        let s = common::quick();
        let mut r = up(&s);
        let (a, b) = (r.space(0x10, 7), r.space(0x11, 8));
        let out = map(&s, a, DATA, &[]);
        let (ca, cb) = (r.open(a, 12, 1), r.open(b, 4, 2));
        for n in 0..4u64 {
            let job = Commands::new().bin(DATA + 0x800 + n * 4, 1).work(400);
            let job = r.code(a, CODE + n * 0x1000, &job.draw(DATA + n * 4, 1));
            r.submit(ca, &[job]);
            r.submit(cb, &[]);
        }
        s.advance(Duration::from_nanos(t * 300));
        if t % 2 == 0 {
            r.serve();
        }
        assert_eq!(r.fall(None), None);
        r.rise(|_, _| true);
        assert_eq!(r.settle(), None);
        let mut all = r.outcomes();
        for timeline in [1, 2] {
            let mine: Vec<_> = all.iter().filter(|o| o.0 == timeline).copied().collect();
            assert_eq!(mine, [1, 2, 3, 4].map(|n| (timeline, n, DONE)));
        }
        all.clear();
        assert_eq!(words(&out, 4), [1; 4]);
        assert_eq!(words(&out, 0x204)[0x200..], [1; 4]);
        clean(&s);
    }
}

/// Cancelled at every await of the way up and of coming back.
#[test]
fn cancelled_starts() {
    let mut n = 0;
    loop {
        let s = common::quick();
        let mut r = cold_with(&s, &config());
        let mut rest = Rest {
            s: &s,
            refuse: None,
        };
        let f = r
            .gpu
            .start_scheduled(&s, &mut r.gmu, &mut r.w, &mut rest, &mut r.find);
        let ended = common::cut(&s, f, n + 1);
        if ended.is_some() {
            break;
        }
        if r.gpu.state() == State::Asleep {
            r.cut();
        } else {
            r.fall(None);
        }
        r.power();
        r.start().unwrap();
        let a = r.space(0x10, 7);
        let c = r.open(a, 8, 1);
        r.submit(c, &[]);
        assert_eq!(r.settle(), None);
        clean(&s);
        n += 1;
    }
    assert!(n > 60, "{n}");
}

#[test]
fn refusals_of_the_firmware() {
    for id in [10, 11, 14, 117, 131] {
        let s = world();
        let mut r = cold_with(&s, &config());
        s.with_device(|m, cx| m.inject(cx, Injection::Refuse(id)));
        if id == 117 {
            r.start().unwrap();
            continue;
        }
        let e = r.start().unwrap_err();
        assert!(matches!(e, Error::Device(Fault::Refused { id: i, .. }) if i == id));
    }
    for id in [128, 134] {
        let s = world();
        let mut r = up(&s);
        let a = r.space(0x10, 7);
        let c = r.w.open(a, Options::default(), 1).unwrap();
        s.with_device(|m, cx| m.inject(cx, Injection::Refuse(id)));
        let e = r.register(c).unwrap_err();
        assert!(matches!(e, Error::Device(Fault::Refused { id: i, .. }) if i == id));
        assert!(!r.w.is_registered(c));
    }
    // Silence.
    let s = world();
    let mut r = cold_with(&s, &config());
    s.with_device(|m, cx| m.inject(cx, Injection::Mute));
    assert!(matches!(
        r.start(),
        Err(Error::Timeout {
            waiting_for: Wait::Ack,
            ..
        })
    ));
}

/// Steps of the two ways cannot be mixed.
#[test]
fn one_way_at_a_time() {
    let s = world();
    let mut r = up(&s);
    let mut q = common::queue(&s);
    let wrong = Err(Error::from(Invalid::State));
    let f = r.gpu.boot(&s, &mut q, r.kernel);
    assert_eq!(s.run_within(PATIENCE, f).unwrap(), wrong);
    let f = r.gpu.wake(&s, &mut r.gmu);
    assert_eq!(s.run_within(PATIENCE, f).unwrap(), wrong);
    clean(&s);
    let s = world();
    let mut r = common::bring_up(&s);
    let gmu = common::gmu(&s);
    let mut w = work(&s, &gmu);
    assert_eq!(r.gpu.accept(&s, &mut w), wrong);
    let c = w.open(r.kernel, Options::default(), 1).unwrap();
    let f = r.gpu.register(&s, &mut r.gmu, &mut w, c);
    assert_eq!(s.run_within(PATIENCE, f).unwrap(), wrong);
    clean(&s);
}

/// An older protocol, two slices, the other way out of secure mode.
#[test]
fn another_part() {
    let s = common::world_with(ModelConfig {
        slices: 0b101,
        protocol: 4,
        secure_exit: adreno_gen8_model::SecureExit::TrustRegister,
        ..ModelConfig::canoe()
    });
    let mut r = up(&s);
    let a = r.space(0x10, 7);
    let cl = Options {
        kind: Kind::Cl,
        patient: true,
        priority: 3,
    };
    let c = r.w.open(a, cl, 1).unwrap();
    r.register(c).unwrap();
    r.submit(c, &[]);
    assert_eq!(r.settle(), None);
    clean(&s);
}

/// A message is in memory before the index that announces it, and the number
/// of ended work is read before what it vouches for.
#[test]
fn the_order_in_memory() {
    use probe::{DmaOp, Record};
    let s = world();
    let mut r = up(&s);
    let a = r.space(0x10, 7);
    let c = r.open(a, 8, 1);
    let before = s.records().len();
    r.submit(c, &[]);
    let trace: Vec<_> = s.records()[before..].iter().map(|r| r.record).collect();
    let wrote = |at: usize| {
        let mine =
            |r: &Record| matches!(r, Record::Dma(d) if d.op == DmaOp::Write && d.offset == at);
        trace.iter().position(mine).expect("written")
    };
    let fenced = |a: usize, b: usize| {
        trace[a..b]
            .iter()
            .any(|r| matches!(r, Record::Fence(hw::Fence::DmaWrite)))
    };
    // The last word of the message, and `write_index`.
    assert!(fenced(wrote(48 + 7 * 4), wrote(24)));
    assert_eq!(r.settle(), None);
    r.submit(c, &[]);
    s.advance(us(200));
    let before = s.records().len();
    assert!(r.w.poll(&s).is_some());
    let last = s.records()[before..].last().map(|r| r.record);
    assert!(matches!(last, Some(Record::Fence(hw::Fence::DmaRead))));
}
