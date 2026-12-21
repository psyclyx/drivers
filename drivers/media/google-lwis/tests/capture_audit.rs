//! Audit CSIS_CORE grouped completion, cancellation and release.
mod common;
use common::{BANKS, FINISH, FIRST, IMAGE, Storage, launch_first, world};
use google_lwis::{
    Bank, Buffer, Config, Controller, Direction, Entry, Error, Response, Result, Snapshot,
    regs::IOREG,
    zuma::capture::{
        Capture, Channel, Completion, Layout, Packing, Raw10, Stream, regs::CSIS_CORE,
    },
};
use google_lwis_model::capture::{Core, Fault, abort, block, format, pointer};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use sim::Sim;

async fn path(s: &Sim<Core>, m: impl Mmio) -> Result<()> {
    let mut storage = Storage::new();
    let mut c = storage.attach(s, m, [FIRST])?;
    let mut scratch = [Snapshot::EMPTY; BANKS];
    c.start(s)?;
    c.configure(s, &format(FIRST, 24, 32, 4), &mut Response::empty())
        .await?;
    s.with_device(|d, _| d.queue(FIRST, [[0x83; 24]; 4].iter().map(<[u8; 24]>::as_slice)));
    c.submit(s, &mut launch_first())?;
    let Completion::Frame(frame) = c.finish(s, &mut scratch, FINISH).await? else {
        panic!()
    };
    let mut data = [0; 4];
    c.read(s, frame, FIRST, 38, &mut data)?;
    assert_eq!(data, [0x83; 4]);
    s.with_device(|d, _| d.inject(Fault::Stall));
    c.submit(s, &mut launch_first())?;
    c.abort(s, &[abort(1)])?;
    let done = c.finish(s, &mut scratch, FINISH).await?;
    assert_eq!(done, Completion::Aborted);
    c.stop(s)?;
    assert!(!c.pending());
    assert_eq!(c.into_buffers().len(), 1);
    Ok(())
}

async fn image(s: &Sim<Core>, m: impl Mmio) -> Result<()> {
    let mut storage = Storage::new();
    let mut c = storage.images(s, m, [FIRST], [IMAGE])?;
    let mut scratch = [Snapshot::EMPTY; BANKS];
    let mode = Raw10::new(2, 16, 4, Packing::Lsb16)?;
    let mut program = [Entry::Ignore; Raw10::ENTRIES];
    c.start(s)?;
    c.prepare_raw10(s, ms(1)).await?;
    c.submit_raw10(s, [mode], &mut program)?;
    s.with_device(|d, _| d.image(2, [&[0x40; 20][..]; 4]));
    let Completion::Frame(frame) = c.finish(s, &mut scratch, FINISH).await? else {
        panic!()
    };
    let mut data = [0; 8];
    c.read(s, frame, FIRST, 32, &mut data)?;
    assert_eq!(data, [0, 1, 0, 1, 0, 1, 1, 1]);
    c.stop(s)?;
    assert!(s.with_device(|m, _| m.images_stopped()));
    assert!(!c.pending());
    Ok(())
}

async fn stream(s: &Sim<Core>, m: impl Mmio) -> Result<()> {
    let mut storage = Storage::new();
    let mut c = storage.stream(s, m)?;
    let mut scratch = [Snapshot::EMPTY; BANKS];
    let mode = Raw10::new(2, 16, 4, Packing::Packed)?;
    let mut program = [Entry::Ignore; Raw10::ENTRIES];
    c.start(s)?;
    c.prepare_raw10(s, ms(1)).await?;
    let result = async {
        c.submit_raw10(s, mode, &mut program)?;
        for (sample, last) in [(0xa5, false), (0x5a, true)] {
            if last {
                c.drain()?;
            }
            s.with_device(|d, _| d.image(2, [&[sample; 20][..]; 4]));
            let Completion::Frame(ticket) = c.finish(s, &mut scratch, FINISH).await? else {
                panic!()
            };
            let mut data = [0; 20];
            c.read(s, ticket, 64, &mut data)?;
            assert_eq!(data, [sample; 20]);
            c.release(ticket)?;
        }
        assert_eq!(c.pending(), 0);
        c.stop(s)
    }
    .await;
    if result.is_err() && c.pending() != 0 {
        // Stop all DMA before releasing either mapping on removal,
        // even if the destination address write succeeded.
        s.with_device(|d, _| d.reset());
        assert_eq!(c.after_reset(s), Err(Error::Gone));
        assert_eq!(c.pending(), 0);
    }
    result
}

#[derive(Debug, Clone, Copy)]
enum Path {
    External,
    Native,
    Stream,
}
const PATHS: [Path; 3] = [Path::External, Path::Native, Path::Stream];

fn run(k: u64, mode: Path) -> u64 {
    let s = world();
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(10), async {
            match mode {
                Path::External => path(&s, regs).await,
                Path::Native => image(&s, regs).await,
                Path::Stream => stream(&s, regs).await,
            }
        })
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, IOREG).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, IOREG).collect::<Vec<_>>(), []);
        if !matches!(mode, Path::External) {
            assert_eq!(audit::fences(&t, CSIS_CORE).collect::<Vec<_>>(), []);
            assert_eq!(audit::sync(&t, CSIS_CORE).collect::<Vec<_>>(), []);
        }
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "after {k}"),
        }
    }
    plan.accesses()
}

#[test]
fn clean_path() {
    for mode in PATHS {
        assert!(run(u64::MAX, mode) > 120);
    }
}
#[test]
fn surprise_removal() {
    for mode in PATHS {
        let count = run(u64::MAX, mode);
        eprintln!("CSIS_CORE {mode:?} removal sweep over {count} accesses");
        for at in 0..=count {
            run(at, mode);
        }
    }
}
#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        dma::HostDma,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let n = core::mem::size_of_val(&f);
        drop(f);
        n
    }
    let h = NopHal::new();
    let tree = Layout::new(0, 0, &[FIRST]).unwrap();
    let mut banks = [Bank::EMPTY; BANKS];
    let mut enabled = [0; BANKS];
    let io = Controller::new(
        [block(ZeroMmio)],
        &mut enabled,
        Config::new(4, tree.banks(&mut banks).unwrap()),
    )
    .unwrap();
    let buffer = Buffer::new(HostDma::new([0; 256], sim::DMA_BASE), Direction::FromDevice).unwrap();
    let mut c = Capture::new(
        io,
        tree,
        [Channel::new(FIRST, pointer(FIRST), buffer, IMAGE).unwrap()],
    )
    .unwrap();
    let mut scratch = [Snapshot::EMPTY; BANKS];
    let mut response = Response::empty();
    let mut storage = Storage::new();
    let (io, layout) = storage.image_io(ZeroMmio, [FIRST]).unwrap();
    let pair = [0, 256].map(|offset| {
        let dma = HostDma::new([0; 256], hw::BusAddr(sim::DMA_BASE.0 + offset));
        let b = Buffer::new(dma, Direction::FromDevice).unwrap();
        Channel::new(FIRST, layout.image_pointer(FIRST).unwrap(), b, IMAGE).unwrap()
    });
    let mut stream = Stream::new(io, layout, pair).unwrap();
    let sizes = [
        measured(c.configure(&h, &[], &mut response)),
        measured(c.prepare_raw10(&h, ms(1))),
        measured(c.finish(&h, &mut scratch, FINISH)),
        measured(stream.prepare_raw10(&h, ms(1))),
        measured(stream.finish(&h, &mut scratch, FINISH)),
    ];
    eprintln!("CSIS_CORE future sizes {sizes:?}");
    assert!(sizes.into_iter().all(|n| n < 4096));
}
