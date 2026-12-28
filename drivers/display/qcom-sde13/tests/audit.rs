//! Register ordering, lost writes and surprise removal at every access.
mod common;
use common::LINK;
use fb::{Format, Geometry};
use hw::{BusAddr, Segment};
use probe::{Faulty, Removal, audit, fault::DropWrites};
use qcom_sde13::{Config, Error, Frame, Pipe, Plane, State, regs, regs::SDE};
use qcom_sde13_model::{Display, bind};
use scanout::{Image, Layer};
use sim::{DMA_BASE, Sim};

const CFG: Config = Config::new(LINK, 3);

fn run(plan: &Removal) -> (Sim<Display>, Result<(), Error>) {
    let s = Sim::new(Display::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let layer = Layer::full(Image::rgb(
        Geometry::new(16, 16, 64, Format::Argb8888).unwrap(),
        Segment::new(BusAddr(4096), 1024),
    ));
    let planes = [Plane::new(Pipe::Dma3, &layer, 0)];
    let frame = Frame {
        planes: &planes,
        ..Frame::BLACK
    };
    let r = s
        .run_within(hw::time::ms(1000), async {
            let mut c = bind(&m, CFG)?;
            c.handoff(&s)?;
            c.reset(&s).await?;
            c.configure(&s).await?;
            c.commit(&s, &frame).await?;
            c.retime(&s, LINK)?;
            c.autorefresh(1)?;
            c.autorefresh(0)?;
            c.commit(&s, &Frame::BLACK).await?;
            c.position()?;
            c.stop(&s).await
        })
        .expect("hung");
    (s, r)
}

#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, SDE).count(), 0);
    assert_eq!(audit::sync(&trace, SDE).count(), 0);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

#[test]
fn lost_setup_writes_block_scanout() {
    for r in [
        regs::INTR2_EN,
        regs::INTR_EN,
        regs::TEAR_INTR_EN,
        regs::INTF_TEAR_TEAR_CHECK_EN,
        regs::INTF_TEAR_SYNC_CONFIG_VSYNC,
    ] {
        let s = Sim::new(Display::default(), DMA_BASE);
        let blocked = Faulty::new(s.mmio(), DropWrites { offset: r.offset });
        let mut c = bind(&blocked, CFG).unwrap();
        s.go(c.reset(&s)).unwrap();
        assert!(matches!(s.go(c.configure(&s)), Err(Error::Device(_))));
        assert!(c.submit(&s, &Frame::BLACK).is_err());
        assert_eq!(c.state(), State::Failed);
        s.go(c.stop(&s)).unwrap();
    }
}

/// A tear checker which cannot be stopped keeps the buffers.
#[test]
fn stuck_pacing_blocks_stop() {
    let s = Sim::new(Display::default(), DMA_BASE);
    s.with_device(|d, _| d.set(regs::INTF_TEAR_TEAR_CHECK_EN, 1));
    let blocked = Faulty::new(
        s.mmio(),
        DropWrites {
            offset: regs::INTF_TEAR_TEAR_CHECK_EN.offset,
        },
    );
    let mut c = bind(&blocked, CFG).unwrap();
    assert!(c.handoff(&s).unwrap());
    assert!(s.go(c.stop(&s)).is_err());
    assert_eq!(c.state(), State::Failed);
}

/// Every future ends within a minute of virtual time.
trait Bounded {
    fn go<F: Future>(&self, f: F) -> F::Output;
}
impl<D: sim::Device> Bounded for Sim<D> {
    fn go<F: Future>(&self, f: F) -> F::Output {
        self.run_within(core::time::Duration::from_secs(60), f)
            .expect("bounded")
    }
}
