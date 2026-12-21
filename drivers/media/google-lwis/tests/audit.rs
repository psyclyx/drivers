//! Real register path, audit and removal after every access.
use google_lwis::{Block, Config, Guard, Register, Width};
use google_lwis::{Controller, Error, Result, regs::IOREG};
use google_lwis_model::{BANKS, ID, LwisModel, ModelConfig, SIZE};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use sim::DMA_BASE;
use sim::Sim;
const OWNER: u16 = 0x15;
fn world() -> Sim<LwisModel> {
    Sim::new(LwisModel::new(ModelConfig::default()), DMA_BASE)
}
fn block<M>(m: M) -> Block<M> {
    Block::new(
        m,
        SIZE,
        Width::W32,
        Guard::Probe {
            offset: 0,
            mask: u32::MAX.into(),
            expected: ID.into(),
        },
    )
}
fn cfg() -> Config<'static> {
    Config::new(OWNER, &BANKS)
}
const fn reg(offset: usize) -> Register {
    Register::dword(0, offset)
}

use google_lwis::{Buffer, Check, Direction, Entry, Read, Response, Snapshot};
use google_lwis_model::{ADDRESS, DATA, DONE, Fault as Injection, GO, LENGTH};
use hw::time::us;
use lwis::EventId;

async fn path<M: Mmio>(s: &Sim<LwisModel>, m: M) -> Result<()> {
    let mut bits = [0; 5];
    let mut c = Controller::new([block(m)], &mut bits, cfg())?;
    let d = s.alloc(128, 64);
    s.with_device(|model, _| model.map(&d));
    let mut images = [Buffer::new(d, Direction::Bidirectional)?];
    c.start(s)?;
    for code in [0, 70, 96] {
        c.set_enabled(s, EventId::irq(OWNER, code), true)?;
    }
    let commands = [
        Entry::WriteBuffer {
            index: 0,
            offset: 64,
            data: &[0x40; 16],
        },
        Entry::Write(reg(DATA), u32::MAX.into()),
        Entry::Modify(Check::new(Register::new(0, DATA + 2, Width::W8), 1, 0)),
        Entry::ReadBatch {
            start: reg(DATA),
            bytes: 8,
        },
    ];
    c.execute_with(
        s,
        &commands,
        &mut Response::new(&mut [Read::EMPTY], &mut [0; 8]),
        &mut images,
    )
    .await?;
    let region = images[0].publish(s, 64, 16)?;
    let addr = region.address().0.to_le_bytes();
    let start = [
        Entry::WriteBatch {
            start: reg(ADDRESS),
            data: &addr,
            fixed: false,
        },
        Entry::Write(reg(LENGTH), region.bytes() as u64),
        Entry::Write(reg(GO), 1),
        Entry::Wait(us(5)),
        Entry::Poll {
            check: Check::new(reg(DONE), 3, 1),
            timeout: ms(5),
            short: true,
        },
    ];
    c.execute(s, &start, &mut Response::empty()).await?;
    let mut out = [Snapshot::EMPTY; 3];
    assert_eq!(c.poll(s, 0, &mut out)?.count(), 1);
    images[0].complete(s)?;
    let mut data = [0; 16];
    images[0].read(s, 64, &mut data)?;
    assert_eq!(data, [0xbf; 16]);
    s.with_device(|model, _| {
        model.inject(Injection::Leaves(0x200, 1));
        model.inject(Injection::Leaves(0x200, 1));
    });
    assert_eq!(c.poll(s, 1, &mut out)?.count(), 2);
    for code in [0, 70, 96] {
        c.set_enabled(s, EventId::irq(OWNER, code), false)?;
    }
    c.stop(s)
}
fn run(k: u64) -> u64 {
    let s = world();

    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(100), path(&s, regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, IOREG).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, IOREG).collect::<Vec<_>>(), []);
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
    assert!(run(u64::MAX) > 68);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("google_lwis removal sweep over {count} accesses");
    for k in 0..=count {
        run(k);
    }
}
#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let size = core::mem::size_of_val(&f);
        drop(f);
        size
    }
    let h = NopHal::new();
    let mut bits = [0; 5];
    let mut c = Controller::new([block(ZeroMmio)], &mut bits, cfg()).unwrap();
    let mut out = Response::empty();
    let mut buffers = [Buffer::new(
        hw::dma::HostDma::new([0; 64], DMA_BASE),
        Direction::ToDevice,
    )
    .unwrap()];
    let sizes = [
        measured(c.execute(&h, &[], &mut out)),
        measured(c.execute_with(&h, &[], &mut out, &mut buffers)),
    ];
    eprintln!("google_lwis future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
