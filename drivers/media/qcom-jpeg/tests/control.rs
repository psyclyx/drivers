//! Passes on both blocks, errors, aborts and removal.
use hw::{DmaBuffer, Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_jpeg::{
    Block, Buffers, Controller, Error, Fault, Invalid, Program, Result, State, Timeouts, Wait,
    regs as r,
};
use qcom_jpeg_model::{Fault as Injection, JpegModel, ModelConfig};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

type World = Sim<JpegModel>;
type Jpeg = Controller<SimMmio<JpegModel>, SimDma<JpegModel>>;
const LEN: usize = 300;

fn world(block: Block) -> World {
    Sim::new(JpegModel::new(block, ModelConfig::default()), DMA_BASE)
}
fn attach(s: &World, block: Block) -> Jpeg {
    Controller::new(s.mmio(), block, Timeouts::LINUX).unwrap()
}
fn buffers(s: &World, value: u8) -> Buffers<SimDma<JpegModel>> {
    let mut source = s.alloc(LEN, 64);
    source.write_bytes(0, &[value; LEN]);
    Buffers {
        source,
        target: s.alloc(LEN, 64),
    }
}
/// The three fixture registers of the model.
fn program(b: &Buffers<SimDma<JpegModel>>) -> [[u32; 2]; 3] {
    [
        [0x200, b.source.bus_addr().0 as u32],
        [0x204, b.target.bus_addr().0 as u32],
        [0x208, LEN as u32],
    ]
}
fn first(b: &SimDma<JpegModel>) -> u8 {
    let mut byte = [0];
    b.read_bytes(0, &mut byte);
    byte[0]
}
fn launch(s: &World, c: &mut Jpeg, value: u8) {
    let b = buffers(s, value);
    let writes = program(&b);
    c.load(&Program::new(c.block(), &writes).unwrap()).unwrap();
    c.launch(s, b).map_err(|e| e.0).unwrap();
}
fn inject(s: &World, f: Injection) {
    s.with_device(|m, _| m.inject(f));
}

#[test]
fn an_encoded_picture_has_a_size() {
    let s = world(Block::Encoder);
    let mut c = attach(&s, Block::Encoder);
    assert_eq!(s.records().len(), 0);
    assert_eq!(
        c.load(&Program::new(Block::Encoder, &[[0x200, 0]]).unwrap()),
        Err(Invalid::State.into())
    );
    s.run(c.prepare(&s)).unwrap();
    assert_eq!((c.state(), c.version()), (State::Ready, Some(0x0708_0000)));
    launch(&s, &mut c, 0x0f);
    let (e, b) = c.launch(&s, buffers(&s, 1)).unwrap_err();
    assert_eq!((e, b.source.len()), (Invalid::State.into(), LEN));
    let irq = c.irq_handle();
    assert!(!c.poll(&s).unwrap());
    s.advance(ms(1));
    assert!(s.irq_asserted());
    let snapshot = irq.take_irq().unwrap();
    assert!(!s.irq_asserted());
    assert!(c.on_irq(&s, snapshot).unwrap());
    let done = c.finish().unwrap();
    assert_eq!((done.bytes, first(&done.buffers.target)), (Some(150), 0xf0));
    assert_eq!(c.state(), State::Idle);
    // The next pass needs a reset first.
    assert!(c.launch(&s, done.buffers).is_err());
    assert_eq!(s.run(c.wait(&s)).err().unwrap(), Invalid::State.into());
    s.run(c.prepare(&s)).unwrap();
}

#[test]
fn two_planes_are_two_passes_with_a_reset_after_each() {
    let s = world(Block::Dma);
    let mut c = attach(&s, Block::Dma);
    let mut b = buffers(&s, 9);
    for _ in 0..2 {
        s.run(c.prepare(&s)).unwrap();
        let writes = program(&b);
        c.load(&Program::new(Block::Dma, &writes).unwrap()).unwrap();
        c.launch(&s, b).map_err(|e| e.0).unwrap();
        assert_eq!(s.mmio().read(r::DMA_IRQ_MASK), 0x601);
        s.advance(ms(1));
        assert!(!c.poll(&s).unwrap());
        assert_eq!(c.state(), State::Settling);
        let done = s.run(c.wait(&s)).unwrap();
        assert_eq!((done.bytes, first(&done.buffers.target)), (None, 9));
        b = done.buffers;
    }
    assert_eq!(s.with_device(|m, _| m.passes()), 2);
}

#[test]
fn a_rejected_pass_keeps_its_buffers_until_abort() {
    let s = world(Block::Encoder);
    let mut c = attach(&s, Block::Encoder);
    s.run(c.prepare(&s)).unwrap();
    launch(&s, &mut c, 1);
    inject(&s, Injection::Raise(1 << 20));
    assert_eq!(c.poll(&s), Err(Fault::Pass(1 << 20).into()));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(s.run(c.prepare(&s)), Err(Invalid::State.into()));
    assert!(s.run(c.abort(&s)).unwrap().is_some());
    assert!(s.run(c.abort(&s)).unwrap().is_none());
    s.run(c.prepare(&s)).unwrap();
    launch(&s, &mut c, 1);
    inject(&s, Injection::Raise(1 << 27));
    assert_eq!(c.poll(&s), Err(Fault::Unexpected(1 << 27).into()));
}

#[test]
fn abort_falls_back_to_a_reset() {
    for block in [Block::Encoder, Block::Dma] {
        let s = world(block);
        let mut c = attach(&s, block);
        s.run(c.prepare(&s)).unwrap();
        inject(&s, Injection::Hang);
        launch(&s, &mut c, 1);
        let e = s.run(c.wait(&s)).err().unwrap();
        assert!(
            matches!(
                e,
                Error::Timeout {
                    waiting_for: Wait::Pass,
                    ..
                }
            ),
            "{e}"
        );
        assert_eq!(c.state(), State::Running);
        inject(&s, Injection::DeadStop);
        inject(&s, Injection::DeadReset);
        let e = s.run(c.abort(&s)).err().unwrap();
        assert!(
            matches!(
                e,
                Error::Timeout {
                    waiting_for: Wait::Reset,
                    ..
                }
            ),
            "{e}"
        );
        inject(&s, Injection::Recover);
        inject(&s, Injection::DeadStop);
        assert!(s.run(c.abort(&s)).unwrap().is_some());
        inject(&s, Injection::Recover);
        s.run(c.prepare(&s)).unwrap();
        launch(&s, &mut c, 1);
        s.run(c.wait(&s)).unwrap();
        s.run(c.prepare(&s)).unwrap();
        assert!(c.into_buffers().is_none());
    }
}

#[test]
fn a_cancelled_reset_or_abort_repeats() {
    let s = world(Block::Encoder);
    let mut c = attach(&s, Block::Encoder);
    assert!(s.run_within(hw::time::us(10), c.prepare(&s)).is_none());
    assert_eq!(c.state(), State::Resetting);
    s.run(c.prepare(&s)).unwrap();
    launch(&s, &mut c, 3);
    assert!(s.run_within(hw::time::us(10), c.abort(&s)).is_none());
    assert_eq!(c.state(), State::Aborting);
    assert!(s.run(c.abort(&s)).unwrap().is_some());
}

proptest! {
    /// Command lists decode to the same writes.
    #[test]
    fn commands_carry_the_program(
        words in prop::collection::vec((0u32..0x400, any::<u32>()), 1..40),
        base in 0u32..0x40_0000,
    ) {
        let writes: Vec<[u32; 2]> = words.iter().map(|w| [w.0 * 4, w.1]).collect();
        for block in [Block::Encoder, Block::Dma] {
            match Program::new(block, &writes) {
                Err(e) => {
                    let Error::Invalid(Invalid::Register(at)) = e else { panic!("{e}") };
                    prop_assert!(block.reserved(at));
                }
                Ok(p) => {
                    let mut out = vec![0; p.words()];
                    let base = base & !3;
                    prop_assert_eq!(p.commands(base, &mut out).unwrap(), out.len());
                    let list: Vec<_> = cdm::Decoder::new(&out).map(|c| c.unwrap()).collect();
                    prop_assert_eq!(list, [cdm::Command::Base(base), cdm::Command::Random(&writes)]);
                }
            }
        }
    }
}

async fn path<M: Mmio>(s: &World, m: M, block: Block) -> Result<()> {
    let mut c = Controller::new(m, block, Timeouts::LINUX)?;
    for stop in [false, true] {
        c.prepare(s).await?;
        let b = buffers(s, 1);
        c.load(&Program::new(block, &program(&b))?)?;
        c.launch(s, b).map_err(|e| e.0)?;
        if stop {
            c.abort(s).await?;
        } else {
            c.wait(s).await?;
        }
    }
    Ok(())
}
fn run(block: Block, k: u64) -> u64 {
    let s = world(block);
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(5000), path(&s, regs, block))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        let map = if block == Block::Dma {
            r::DMA
        } else {
            r::ENCODER
        };
        assert_eq!(audit::fences(&t, map).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, map).collect::<Vec<_>>(), []);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k}"),
        }
    }
    plan.accesses()
}
#[test]
fn audit_and_surprise_removal() {
    for block in [Block::Encoder, Block::Dma] {
        let count = run(block, u64::MAX);
        eprintln!("qcom_jpeg {block:?} removal sweep over {count} accesses");
        for k in 0..=count {
            run(block, k);
        }
    }
}
#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        BusAddr, NopHal,
        dma::HostDma,
        testing::{ZeroMmio, assert_send},
    };
    fn measured<F: Future + Send>(f: &F) -> usize {
        assert_send(f);
        core::mem::size_of_val(f)
    }
    let h = NopHal::new();
    let mut c =
        Controller::<_, HostDma<Vec<u8>>>::new(ZeroMmio, Block::Encoder, Timeouts::LINUX).unwrap();
    assert_eq!(HostDma::new(vec![0u8; 4], BusAddr(0)).len(), 4);
    let prepare = measured(&c.prepare(&h));
    let wait = measured(&c.wait(&h));
    let abort = measured(&c.abort(&h));
    let sizes = [prepare, wait, abort];
    eprintln!("qcom_jpeg future sizes {sizes:?}");
    assert!(sizes.iter().all(|n| *n < 4096));
}
