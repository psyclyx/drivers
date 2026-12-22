//! Fences, cache maintenance, surprise removal, Send and future sizes.
#![allow(clippy::many_single_char_names, reason = "a and b are address spaces")]
mod common;
use adreno::regs::{CORE, CORE_LEN, WRAPPER, WRAPPER_BASE};
use adreno::{
    Controller, Error, Globals, Microcode, Outcome, Pages, Queue, Refused, Result, RetainGx,
    SecureExit, Space, StallsTerminated, Verdict, Watchdog,
};
use adreno_model::{Model, Resume, Stream};
use common::*;
use core::future::{Future, ready};
use hw::dma::HostDma;
use hw::regmap::RegInfo;
use hw::testing::{ZeroMmio, assert_send};
use hw::time::{ms, us};
use hw::{BusAddr, Mmio, NopHal, Window};
use iommu::arm::Request;
use probe::{Faulty, Removal, audit};

const _: () = assert!(CORE_LEN <= WRAPPER_BASE);
/// Both windows in one map.
const ALL: [RegInfo; CORE.len() + WRAPPER.len()] = {
    let mut all = [CORE[0]; CORE.len() + WRAPPER.len()];
    let mut i = 0;
    while i < all.len() {
        if i < CORE.len() {
            all[i] = CORE[i];
        } else {
            all[i] = WRAPPER[i - CORE.len()];
            all[i].offset += WRAPPER_BASE;
        }
        i += 1;
    }
    all
};

/// Up, work in two spaces, a hang and its recovery, and down, all through
/// `m`.
async fn path(s: &World, m: impl Mmio + Clone) -> Result<()> {
    let mut q = queue(s);
    let kernel = space(s, &q, 1, 0);
    let (mut a, b) = (space(s, &q, 0x10, 7), space(s, &q, 0x11, 8));
    let out = map(s, &mut a, DATA, &[]);
    let mut stream = |va, work: Stream| {
        let bytes = work.bytes();
        map(s, &mut a, va, &bytes);
        adreno::Stream {
            va,
            dwords: (bytes.len() / 4) as u32,
        }
    };
    let good = stream(CODE, Stream::new().shade(DATA, 4, 0x77));
    let hang = stream(CODE + 0x1000, Stream::new().stall());

    let mut gpu = windows(m);
    let (bell, irq) = (gpu.doorbell(), gpu.irq_handle());
    let mut world = Firmware { s, refuse: None };
    power_up(s, kernel.table());
    gpu.start(s, &mut q, kernel.table(), &mut world).await?;
    q.submit(s, &bell, a.table(), &[good, good])?;
    q.submit(s, &bell, b.table(), &[])?;
    q.submit(s, &bell, a.table(), &[hang])?;
    let last = q.submit(s, &bell, a.table(), &[good])?;
    let mut dog = Watchdog::new(config().patience);
    let mut seen = Vec::new();
    for recovered in [false, true] {
        loop {
            irq.take_irq()?;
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
        gpu.sample()?;
        if recovered {
            gpu.stop(s, &mut q).await?;
        } else {
            gpu.abort(s, &mut q)?;
        }
        s.with_device(|m, _| m.mmu.resume(Resume::Terminate));
        let retain = gpu.halt(s, StallsTerminated).await?;
        gpu.power_off(s, retain).await?;
        s.with_device(Model::power_down);
        gpu.power_lost(s, &mut q);
        if !recovered {
            q.settle(s, HANG, None)?;
            power_up(s, kernel.table());
            gpu.start(s, &mut q, kernel.table(), &mut world).await?;
            q.replay(s, &bell, |_, _| true)?;
        }
    }
    assert_eq!(q.is_done(last), Some(true));
    assert_eq!(
        seen,
        [
            Outcome::Done,
            Outcome::Done,
            Outcome::Failed(HANG),
            Outcome::Done
        ]
    );
    assert_eq!(words(&out, 4), [0x77; 4]);
    Ok(())
}

fn run(k: u64) -> u64 {
    let s = world();
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(200), path(&s, &regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        clean(&s);
        let trace = s.records();
        assert_eq!(audit::fences(&trace, &ALL).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&trace, &ALL).collect::<Vec<_>>(), []);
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
    assert!(run(u64::MAX) > 400);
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
    impl adreno::SecureWorld for Yes {
        fn open_aperture(&mut self) -> impl Future<Output = core::result::Result<(), Refused>> {
            ready(Ok(()))
        }
        fn load_zap(&mut self) -> impl Future<Output = core::result::Result<SecureExit, Refused>> {
            ready(Ok(SecureExit::ZapLoaded))
        }
    }
    struct Smmu;
    impl iommu::Invalidate<Request> for Smmu {
        type Error = ();
        fn invalidate<H: hw::Hal + ?Sized>(
            &mut self,
            _: &H,
            _: &Request,
        ) -> impl Future<Output = core::result::Result<(), ()>> {
            ready(Ok(()))
        }
    }
    /// Only `halt` makes a `RetainGx`, and it needs a device.
    #[allow(clippy::trivially_copy_pass_by_ref, reason = "as the driver takes it")]
    fn last_step(gpu: &mut Controller<Window<ZeroMmio>>, h: &NopHal, retain: RetainGx) {
        measured(gpu.power_off(h, retain));
    }
    let _ = last_step;
    let h = NopHal::new();
    let mut next = 0x1000_0000;
    let mut mem = |len: usize| {
        next += 0x10_0000;
        HostDma::new(vec![0u8; len], BusAddr(next))
    };
    let image: Vec<u8> = adreno_model::microcode(0x190)
        .iter()
        .flat_map(|w| w.to_le_bytes())
        .collect();
    let code = Microcode::parse(&image).unwrap();
    let pages = Pages {
        ring: mem(0x8000),
        shadow: mem(PAGE),
        fence: mem(PAGE),
        microcode: mem(code.body().len().next_multiple_of(PAGE)),
    };
    let mut q: Queue<_, 8, 4> = Queue::new(config().chip, pages, &code, Globals::VENDOR_BASE, 1)
        .map_err(|e| e.0)
        .unwrap();
    let mut kernel: Space<_, 1> = Space::new(&h, mem(16 * PAGE), &q.globals(), 1, 0)
        .map_err(|e| e.0)
        .unwrap();
    let mut gpu = windows(ZeroMmio);
    let sizes = [
        (
            "start",
            measured(gpu.start(&h, &mut q, kernel.table(), &mut Yes)),
        ),
        ("stop", measured(gpu.stop(&h, &mut q))),
        ("halt", measured(gpu.halt(&h, StallsTerminated))),
        (
            "release",
            measured(kernel.release(&h, &mut Smmu, DATA, 0x1000)),
        ),
    ];
    eprintln!("control futures {sizes:?}");
    assert!(sizes.iter().all(|v| v.1 < 1024), "{sizes:?}");
}

/// Whoever only looks also learns that the device has gone.
#[test]
fn looking_at_nothing() {
    let s = world();
    let r = bring_up(&s);
    s.with_device(|m, _| m.vanish());
    assert_eq!(r.gpu.progress(), Err(Error::Gone));
    assert_eq!(r.gpu.sample(), Err(Error::Gone));
    let fault = adreno::SmmuFault {
        fsynr1: 1,
        ..adreno::SmmuFault::default()
    };
    assert_eq!(r.gpu.blame(&fault), Err(Error::Gone));
}
