//! Fences, cache maintenance, surprise removal, Send and future sizes.
#![allow(clippy::many_single_char_names, reason = "a and b are address spaces")]
mod common;
use adreno_gen8::regs::{CORE, GMU, GMU_BASE, MISC, MISC_BASE, RSCC, RSCC_BASE};
use adreno_gen8::sched::{Event, MEMSTORE_BYTES, Options, PARAMETER_BYTES, Provider, Want};
use adreno_gen8::{
    Controller, CorePower, Error, GmuPages, LOG_BYTES, Microcode, Outcome, Pages, Platform, Queue,
    Refused, Result, RingPages, Rings, Scheduler, SchedulerPages, SecureExit, StallsTerminated,
    Taken, Verdict, Watchdog, fw, hfi,
};
use adreno_gen8_model::{Model, Stream};
use common::*;
use core::future::{Future, ready};
use hw::dma::HostDma;
use hw::regmap::RegInfo;
use hw::testing::{ZeroMmio, assert_send};
use hw::time::{ms, us};
use hw::{BusAddr, Mmio, NopHal, Window};
use probe::{Faulty, Removal, audit};

/// All windows in one map.
fn everything() -> &'static [RegInfo] {
    let mut all = CORE.to_vec();
    for (map, base) in [(GMU, GMU_BASE), (MISC, MISC_BASE), (RSCC, RSCC_BASE)] {
        all.extend(map.iter().map(|r| {
            let mut r = *r;
            r.offset += base;
            r
        }));
    }
    all.leak()
}

/// Up, work in two spaces, a hang and its recovery, and down, all through
/// `m`.
async fn path(s: &World, m: impl Mmio + Clone) -> Result<()> {
    let (mut q, mut firmware) = (queue(s), gmu(s));
    let kernel = space(s, q.globals(), 1, 0);
    let (a, b) = (
        space(s, q.globals(), 0x10, 7),
        space(s, q.globals(), 0x11, 8),
    );
    let out = map(s, a, DATA, &[]);
    let good = code(s, a, CODE, &Stream::new().draw(DATA, 0x77));
    let hang = code(s, a, CODE + 0x1000, &Stream::new().hang());

    let mut gpu = Controller::new(windows(&m), config(), LEVEL);
    let (bell, irq) = (gpu.doorbell(), gpu.irq_handle());
    let mut rest = Rest { s, refuse: None };
    power_up(s, &firmware, kernel);
    gpu.start(s, &mut firmware, &mut q, kernel, &mut rest)
        .await?;
    irq.take_irq()?;
    // Collapsed, so that the write pointer has to be repeated.
    s.sleep(ms(1)).await;
    let _flushed = q.submit(s, &bell, a, &[good, good])?;
    q.flush(s, &bell).await?;
    let _flushed = q.submit(s, &bell, b, &[])?;
    let _flushed = q.submit(s, &bell, a, &[hang])?;
    let last = q.submit(s, &bell, a, &[good])?;
    q.flush(s, &bell).await?;
    gpu.set_level(s, &mut firmware, Some(0), None, Some(100))
        .await?;
    let mut dog = Watchdog::new(config().patience);
    let mut seen = Vec::new();
    for recovered in [false, true] {
        loop {
            while irq.take_irq()? == Taken::Fenced && q.outstanding() > 0 {
                s.sleep(us(1)).await;
            }
            irq.take_gmu_irq()?;
            while let Some(done) = q.poll(s) {
                seen.push(done.outcome);
            }
            match dog.look(s.now(), q.running(s), || gpu.progress())? {
                Verdict::Idle => break,
                Verdict::Hung(_) => {
                    assert!(!recovered);
                    break;
                }
                Verdict::Wait(until) => {
                    s.sleep(until.since(s.now()).min(us(50))).await;
                }
            }
        }
        gpu.busy_ticks()?;
        if recovered {
            gpu.stop(s, &mut q).await?;
            gpu.slumber(s, &mut firmware).await?;
        } else {
            gpu.abort(s, &mut q)?;
            s.with_device(|m, _| m.terminate());
            let core = gpu.suspend(s, StallsTerminated).await?;
            if core.is_on() {
                s.with_device(Model::cut_core);
            }
            gpu.sleep(s, core).await?;
        }
        s.with_device(Model::power_down);
        gpu.power_lost(s, &mut q);
        if !recovered {
            q.settle(s, HANG, None)?;
            power_up(s, &firmware, kernel);
            gpu.start(s, &mut firmware, &mut q, kernel, &mut rest)
                .await?;
            q.replay(s, &bell, |_, _| true)?;
            q.flush(s, &bell).await?;
        }
    }
    assert_eq!(q.is_done(last.point), Some(true));
    let ends = [
        Outcome::Done,
        Outcome::Done,
        Outcome::Failed(HANG),
        Outcome::Done,
    ];
    assert_eq!(seen, ends);
    assert_eq!(words(&out, 1), [0x77]);
    Ok(())
}

/// The same with the firmware's scheduler: work in two contexts, one that
/// leaves, a hang, recovery and down.
async fn scheduled_path(s: &World, m: impl Mmio + Clone) -> Result<()> {
    let mut firmware = gmu(s);
    let mut w = work(s, &firmware);
    let kernel = space(s, w.globals(), 1, 0);
    let mut find = Finder {
        s,
        asked: Vec::new(),
        refuse: None,
    };
    let mut rest = Rest { s, refuse: None };
    let mut gpu = Controller::new(windows(&m), config(), LEVEL);
    let (bell, irq) = (gpu.bell(), gpu.scheduler_irq_handle());
    let power = |firmware: &Gmu, w: &Work| {
        s.with_device(|m, _| {
            for page in w.mappings() {
                m.maps.map_gmu(page.va, page.pa, page.len);
            }
        });
        power_up(s, firmware, kernel);
    };
    power(&firmware, &w);
    gpu.start_scheduled(s, &mut firmware, &mut w, &mut rest, &mut find)
        .await?;
    let (a, b) = (
        space(s, w.globals(), 0x10, 7),
        space(s, w.globals(), 0x11, 8),
    );
    let out = map(s, a, DATA, &[]);
    let good = code(s, a, CODE, &Stream::new().draw(DATA, 0x77));
    let hang = code(s, a, CODE + 0x1000, &Stream::new().hang());
    let ca = w.open(a, Options::default(), 1)?;
    let cb = w.open(b, Options::default(), 2)?;
    gpu.register(s, &mut firmware, &mut w, ca).await?;
    gpu.register(s, &mut firmware, &mut w, cb).await?;
    w.submit(s, &bell, ca, &[good, good], false)?;
    w.submit(s, &bell, cb, &[], true)?;
    w.close(s, &mut firmware, &bell, cb, s.now())?;
    w.submit(s, &bell, ca, &[hang], false)?;
    w.submit(s, &bell, ca, &[good], false)?;
    gpu.set_level(s, &mut firmware, Some(0), None, Some(100))
        .await?;
    let (mut seen, mut closed) = (Vec::new(), 0);
    for recovered in [false, true] {
        'busy: loop {
            irq.take_irq()?;
            irq.take_gmu_irq()?;
            while let Some(e) = w.service(s, &mut firmware)? {
                match e {
                    Event::Closed(_) => closed += 1,
                    Event::Failed(bad) => {
                        assert!(!recovered, "{bad:?}");
                        break 'busy;
                    }
                    _ => {}
                }
            }
            while let Some(done) = w.poll(s) {
                seen.push((done.point.timeline, done.outcome));
            }
            if w.outstanding() == 0 {
                break;
            }
            s.sleep(us(50)).await;
        }
        if recovered {
            gpu.stop(s, &mut w).await?;
            gpu.slumber(s, &mut firmware).await?;
        } else {
            gpu.abort(s, &mut w)?;
            s.with_device(|m, _| m.terminate());
            let core = gpu.suspend(s, StallsTerminated).await?;
            if core.is_on() {
                s.with_device(Model::cut_core);
            }
            gpu.sleep(s, core).await?;
        }
        s.with_device(Model::power_down);
        gpu.power_lost(s, &mut w);
        if !recovered {
            w.settle(s, &mut firmware, HANG, None)?;
            power(&firmware, &w);
            gpu.start_scheduled(s, &mut firmware, &mut w, &mut rest, &mut find)
                .await?;
            gpu.resume(s, &mut firmware, &mut w, |_, _| true).await?;
        }
    }
    let ends = |t| -> Vec<_> { seen.iter().filter(|e| e.0 == t).map(|e| e.1).collect() };
    assert_eq!(
        ends(1),
        [Outcome::Done, Outcome::Failed(HANG), Outcome::Done]
    );
    assert_eq!((ends(2), closed), (vec![Outcome::Done], 1));
    assert_eq!(words(&out, 1), [0x77]);
    Ok(())
}

/// The same with rings that interrupt each other: out of a collapse, a
/// change in the middle of a stream, a hang in the urgent one.
async fn rings_path(s: &World, m: impl Mmio + Clone) -> Result<()> {
    let (mut q, mut firmware) = (rings(s, HOW), gmu(s));
    let kernel = space(s, q.globals(), 1, 0);
    let (a, b) = (
        space(s, q.globals(), 0x10, 7),
        space(s, q.globals(), 0x11, 8),
    );
    let out = map(s, a, DATA, &[]);
    let bins = Stream::new().work(20_000).work(20_000).work(20_000);
    let slow = code(s, a, CODE, &bins.draw(DATA, 0x77));
    let hang = code(s, b, CODE, &Stream::new().hang());
    let mut gpu = Controller::new(windows(&m), config(), LEVEL);
    let (switch, irq) = (gpu.switch(), gpu.irq_handle());
    let mut rest = Rest { s, refuse: None };
    power_up(s, &firmware, kernel);
    gpu.start_rings(s, &mut firmware, &mut q, kernel, &mut rest)
        .await?;
    irq.take_irq()?;
    s.sleep(ms(1)).await;
    q.submit(s, &switch, 2, a, &[slow])?;
    q.drive(s, &switch).await?;
    s.sleep(us(30)).await;
    q.submit(s, &switch, 0, b, &[hang])?;
    let mut dog = Watchdog::new(config().patience);
    let mut seen = Vec::new();
    for recovered in [false, true] {
        loop {
            irq.take_irq()?;
            irq.take_gmu_irq()?;
            let change = q.drive(s, &switch).await?;
            while let Some(done) = q.poll(s) {
                seen.push(done.outcome);
            }
            if change.is_none() && q.outstanding() == 0 {
                break;
            }
            if let Verdict::Hung(_) = dog.look(s.now(), q.running(s), || gpu.progress())? {
                assert!(!recovered);
                break;
            }
            s.sleep(us(20)).await;
        }
        if recovered {
            gpu.stop(s, &mut q).await?;
            gpu.slumber(s, &mut firmware).await?;
            s.with_device(Model::power_down);
            gpu.power_lost(s, &mut q);
            break;
        }
        let capture = gpu.abort(s, &mut q)?;
        let core = gpu.suspend(s, StallsTerminated).await?;
        if core.is_on() {
            s.with_device(Model::cut_core);
        }
        gpu.sleep(s, core).await?;
        s.with_device(Model::power_down);
        gpu.power_lost(s, &mut q);
        q.settle(s, HANG, None, capture.map(|c| c.base))?;
        power_up(s, &firmware, kernel);
        gpu.start_rings(s, &mut firmware, &mut q, kernel, &mut rest)
            .await?;
        q.replay(s, &switch, |_, _| true)?;
    }
    assert_eq!(seen, [Outcome::Failed(HANG), Outcome::Done]);
    assert_eq!(words(&out, 1), [0x77]);
    Ok(())
}

fn run(k: u64, mode: usize) -> u64 {
    let s = if k == u64::MAX { world() } else { quick() };
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = match mode {
        0 => s.run_within(ms(200), path(&s, &regs)),
        1 => s.run_within(ms(200), scheduled_path(&s, &regs)),
        _ => s.run_within(ms(200), rings_path(&s, &regs)),
    };
    let result = result.unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        clean(&s);
        let (trace, map) = (s.records(), everything());
        assert_eq!(audit::fences(&trace, map).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&trace, map).collect::<Vec<_>>(), []);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k}"),
        }
    }
    plan.accesses()
}

#[test]
fn clean_path() {
    for mode in 0..3 {
        assert!(run(u64::MAX, mode) > 1000);
    }
}

#[test]
fn surprise_removal() {
    for mode in 0..3 {
        let count = run(u64::MAX, mode);
        eprintln!("over {count} register accesses");
        std::thread::scope(|t| {
            for part in 0..6 {
                t.spawn(move || {
                    for k in (part..=count).step_by(6) {
                        run(k, mode);
                    }
                });
            }
        });
    }
}

#[test]
fn futures_are_send_and_small() {
    #[allow(clippy::needless_pass_by_value, reason = "futures come by value")]
    fn measured(f: impl Future + Send) -> usize {
        assert_send(&f);
        size_of_val(&f)
    }
    struct Yes;
    type Answer<T> = core::result::Result<T, Refused>;
    impl Platform for Yes {
        fn init_registers(&mut self, _: u32) -> impl Future<Output = Answer<bool>> {
            ready(Ok(true))
        }
        fn ticks(&mut self) -> u64 {
            0
        }
        fn vote_memory(&mut self) -> impl Future<Output = Answer<()>> {
            ready(Ok(()))
        }
        fn open_aperture(&mut self) -> impl Future<Output = Answer<()>> {
            ready(Ok(()))
        }
        fn load_zap(&mut self) -> impl Future<Output = Answer<SecureExit>> {
            ready(Ok(SecureExit::ZapLoaded))
        }
    }
    impl<D> Provider<D> for Yes {
        fn provide(&mut self, _: &Want) -> impl Future<Output = Answer<Option<D>>> {
            ready(Ok(None))
        }
    }
    /// Only `suspend` makes a `CorePower`, and it needs a device.
    fn last_step(gpu: &mut Controller<Window<ZeroMmio>>, core: CorePower) {
        measured(gpu.sleep(&NopHal, core));
    }
    let _ = last_step;
    let h = NopHal;
    let mut next = 0x1000_0000;
    let mut mem = |len: usize| {
        next += 0x10_0000;
        HostDma::new(vec![0u8; len], BusAddr(next))
    };
    let image = adreno_gen8_model::microcode();
    let code = Microcode::parse(&image).unwrap();
    let pages = Pages {
        ring: mem(0x8000),
        shared: mem(PAGE),
        restore: mem(PAGE),
        microcode: mem(PAGE),
    };
    let mut q: Queue<_, 8, 4> = Queue::new(config().chip, pages, &code, BASE, 1)
        .map_err(|e| e.0)
        .unwrap();
    let file = adreno_gen8_model::firmware(5);
    let pages = GmuPages {
        queues: mem(hfi::BYTES),
        log: mem(LOG_BYTES),
        regions: [mem(0x3000), mem(0x2000)],
    };
    let image = fw::Image::parse(&file).unwrap();
    let mut gmu = adreno_gen8::Gmu::new(image, tables(), pages)
        .map_err(|e| e.0)
        .unwrap();
    let kernel = adreno_gen8::Table {
        ttbr0: 0x1000,
        tag: 0,
    };
    let pages = SchedulerPages {
        memstore: mem(MEMSTORE_BYTES),
        restore: mem(PAGE),
        microcode: mem(PAGE),
        parameters: mem(PARAMETER_BYTES),
        contexts: [mem(PAGE), mem(PAGE)],
        fences: None,
    };
    let w = Scheduler::<_, 2, 8, 4>::new(config().chip, &gmu, pages, &code, BASE, ROOM);
    let mut w = w.map_err(|e| e.0).unwrap();
    let c = w.open(kernel, Options::default(), 1).unwrap();
    let mut gpu = Controller::new(windows(&ZeroMmio), config(), LEVEL);
    let (bell, switch) = (gpu.doorbell(), gpu.switch());
    let record = Rings::<HostDma<Vec<u8>>, 2, 8>::record_bytes(config().chip, &code);
    let pages = RingPages {
        rings: [mem(0x8000), mem(0x8000)],
        shared: [mem(PAGE), mem(PAGE)],
        records: [
            HostDma::new(vec![0; record], BusAddr(1 << 40)),
            HostDma::new(vec![0; record], BusAddr(1 << 41)),
        ],
        info: mem(PAGE),
        restore: mem(PAGE),
        microcode: mem(PAGE),
    };
    let mut r = Rings::<_, 2, 8>::new(config().chip, pages, &code, BASE, [1, 2], HOW).unwrap();
    let sizes = [
        (
            "start",
            measured(gpu.start(&h, &mut gmu, &mut q, kernel, &mut Yes)),
        ),
        ("stop", measured(gpu.stop(&h, &mut q))),
        ("slumber", measured(gpu.slumber(&h, &mut gmu))),
        ("suspend", measured(gpu.suspend(&h, StallsTerminated))),
        (
            "set_level",
            measured(gpu.set_level(&h, &mut gmu, None, None, None)),
        ),
        ("flush", measured(q.flush(&h, &bell))),
        (
            "start_rings",
            measured(gpu.start_rings(&h, &mut gmu, &mut r, kernel, &mut Yes)),
        ),
        ("drive", measured(r.drive(&h, &switch))),
        (
            "start_scheduled",
            measured(gpu.start_scheduled(&h, &mut gmu, &mut w, &mut Yes, &mut Yes)),
        ),
        ("register", measured(gpu.register(&h, &mut gmu, &mut w, c))),
        (
            "resume",
            measured(gpu.resume(&h, &mut gmu, &mut w, |_, _| true)),
        ),
        ("stop scheduled", measured(gpu.stop(&h, &mut w))),
    ];
    eprintln!("control futures {sizes:?}");
    assert!(sizes.iter().all(|v| v.1 < 2048), "{sizes:?}");
}

/// Whoever only looks also learns that the device has gone.
#[test]
fn looking_at_nothing() {
    let s = world();
    let r = bring_up(&s);
    s.with_device(|m, _| m.vanish());
    assert_eq!(r.gpu.progress(), Err(Error::Gone));
    assert_eq!(r.gpu.busy_ticks(), Err(Error::Gone));
    assert_eq!(r.irq.take_irq(), Err(Error::Gone));
    assert_eq!(r.irq.take_gmu_irq(), Err(Error::Gone));
    let fault = adreno_gen8::SmmuFault {
        fsynr1: 3,
        ..adreno_gen8::SmmuFault::default()
    };
    assert_eq!(r.gpu.blame(&fault), Err(Error::Gone));
}
