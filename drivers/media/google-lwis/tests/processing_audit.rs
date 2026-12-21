//! Processing launch, packet patch, data transfer and abort audits.
mod common;

use common::{FINISH, processing::*};
use google_lwis::{
    Bank, Buffer, Config, Controller, Direction, Entry, Error, Register, Response, Result,
    regs::IOREG,
    zuma::processing::{Binding, Completion, MAX, Processor, Role, Slot, Stage},
};
use google_lwis_model::processing::{Fault, Model, Operand, abort, block, pointer};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use sim::Sim;

async fn sequence<const P: usize>(
    s: &Sim<Model>,
    m: impl Mmio,
    stage: Stage,
    ops: [Operand; P],
) -> Result<()> {
    let mut storage = Storage::new();
    let mut c = storage.attach(s, m, ops)?;
    c.start(s)?;
    let setup = [Entry::Write(Register::dword(0, 0x84), 11)];
    c.configure(s, &setup, &mut Response::empty()).await?;
    c.input(s, 0, 0, &[0xb3; 32])?;
    let mut packet = vec![0; c.packet_bytes()];
    c.submit(s, &mut program(), &mut packet)?;
    let Completion::Frame(f) = c.finish(s, FINISH).await? else {
        panic!()
    };
    let mut data = [0; 4];
    c.read(s, f, 1, 23, &mut data)?;
    assert_eq!(data, [0xb3; 4]);
    if stage.can_abort() {
        s.with_device(|m, _| m.inject(Fault::Stall));
        c.submit(s, &mut program(), &mut packet)?;
        c.abort(s, &[abort()])?;
        assert_eq!(c.finish(s, FINISH).await?, Completion::Aborted);
    }
    c.stop(s)?;
    assert!(!c.pending());
    assert_eq!(c.into_buffers().len(), P);
    Ok(())
}

fn run(stage: Stage, at: u64) -> u64 {
    let s = world(stage);
    let plan = Removal::after(at);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(10), async {
            if stage.command() {
                sequence(&s, regs, stage, command()).await
            } else {
                sequence(&s, regs, stage, direct()).await
            }
        })
        .unwrap_or_else(|| panic!("hung at {at}"));
    if at == u64::MAX {
        result.unwrap();
        let records = s.records();
        assert_eq!(audit::fences(&records, IOREG).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&records, IOREG).collect::<Vec<_>>(), []);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "lost read after {at}"),
            Err(e) => assert_eq!(e, Error::Gone, "after {at}"),
        }
    }
    plan.accesses()
}

#[test]
fn clean_path() {
    for stage in ALL {
        assert!(run(stage, u64::MAX) > 65);
    }
}
#[test]
fn surprise_removal() {
    for stage in ALL {
        let count = run(stage, u64::MAX);
        eprintln!("Processing {stage:?} removal sweep over {count} accesses");
        for at in 0..=count {
            run(stage, at);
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
    let mut banks = [Bank::EMPTY; MAX];
    let mut enabled = [0; MAX];
    let io = Controller::new(
        [block(ZeroMmio)],
        &mut enabled,
        Config::new(9, GSE.banks(&mut banks).unwrap()),
    )
    .unwrap();
    let cmd = Buffer::new(HostDma::new([0; 64], sim::DMA_BASE), Direction::ToDevice).unwrap();
    let slot = Slot::new(Role::Command, Binding::Direct(pointer(0)), cmd, 0, 64).unwrap();
    let mut c = Processor::new(io, GSE, [slot]).unwrap();
    let mut response = Response::empty();
    let sizes = [
        measured(c.configure(&h, &[], &mut response)),
        measured(c.finish(&h, FINISH)),
    ];
    eprintln!("Processing future sizes {sizes:?}");
    assert!(sizes.into_iter().all(|x| x < 4096));
}
