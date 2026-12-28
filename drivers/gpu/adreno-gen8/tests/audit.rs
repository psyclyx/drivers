//! Fences, cache maintenance, surprise removal, Send and future sizes.
#![allow(clippy::many_single_char_names, reason = "a and b are address spaces")]
mod common;
use adreno_gen8::regs::{CORE, GMU, GMU_BASE, MISC, MISC_BASE, RSCC, RSCC_BASE};
use adreno_gen8::{
    Controller, CorePower, Error, GmuPages, LOG_BYTES, Microcode, Outcome, Pages, Platform, Queue,
    Refused, Result, SecureExit, StallsTerminated, Taken, Verdict, Watchdog, fw, hfi,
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

fn run(k: u64) -> u64 {
    let s = if k == u64::MAX { world() } else { quick() };
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(200), path(&s, &regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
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
    assert!(run(u64::MAX) > 1000);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("over {count} register accesses");
    for k in 0..=count {
        run(k);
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
    /// Only `suspend` makes a `CorePower`, and it needs a device.
    fn last_step(gpu: &mut Controller<Window<ZeroMmio>>, h: &NopHal, core: CorePower) {
        measured(gpu.sleep(h, core));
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
    let mut gpu = Controller::new(windows(&ZeroMmio), config(), LEVEL);
    let bell = gpu.doorbell();
    let kernel = adreno_gen8::Table {
        ttbr0: 0x1000,
        tag: 0,
    };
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
