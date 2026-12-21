//! Register ordering and surprise removal on every access boundary.
use arm_timer::{
    Error, Timer,
    control::{self, Interrupts},
    regs::control::{CNTCTLBASE, FRAMES},
};
use arm_timer_model::control::{Control, ModelConfig};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
const IRQ: Interrupts = Interrupts {
    physical: Some(43),
    virtual_timer: Some(46),
};
const SLOTS: [Option<Interrupts>; FRAMES] = [Some(IRQ); FRAMES];

fn run(plan: &Removal) -> (Sim<Control>, Result<(), Error>) {
    let s = Sim::new(
        Control::new(ModelConfig {
            virtual_frames: 0x80,
            writable: [0x3f; FRAMES],
        }),
        DMA_BASE,
    );
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let selection = control::select(&m, &SLOTS)?;
        assert_eq!(selection.index, 7);
        assert_eq!(selection.timer, Timer::Virt);
        assert_eq!(selection.irq, 46);
        Ok(())
    })();
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, CNTCTLBASE).count(), 0);
    assert_eq!(audit::sync(&trace, CNTCTLBASE).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
use arm_timer::{ArchTimer, Config, MemFrame, SysReg, Unsupported};
use arm_timer_model::{ModelConfig as FrameConfig, TimerModel};
use proptest::prelude::*;
#[test]
fn access_and_attach() {
    let s = Sim::new(
        Control::new(ModelConfig {
            virtual_frames: 0x70,
            writable: [0x3f; 8],
        }),
        DMA_BASE,
    );
    let mut slots = SLOTS;
    slots[4] = None;
    let sel = control::select(&s.mmio(), &slots).unwrap();
    assert_eq!(sel.index, 5);
    assert_eq!(
        s.with_device(|d, _| d.access()),
        [63, 63, 63, 63, 0, 63, 0, 0]
    );
    let frame = Sim::new(TimerModel::new(FrameConfig::default()), DMA_BASE);
    let timer = sel.attach(frame.mmio(), None).unwrap();
    assert_eq!(timer.timer(), Timer::Virt);
    timer.set_next_event_ns(1_000_000).unwrap();
    frame.advance(hw::time::ms(1));
    assert!(timer.take_irq());
    s.with_device(|d, _| d.inject(0x70));
    let p = control::select(&s.mmio(), &slots).unwrap();
    assert_eq!(p.timer, Timer::Phys);
    assert_eq!(p.index, 7);
    assert_eq!(p.irq, 43);
}
#[test]
fn errors() {
    let s = Sim::new(
        Control::new(ModelConfig {
            virtual_frames: 0,
            writable: [0x21; 8],
        }),
        DMA_BASE,
    );
    assert_eq!(
        control::select(&s.mmio(), &[None; 8]),
        Err(Unsupported::NoFrame.into())
    );
    let mut slots = SLOTS;
    slots[7] = Some(Interrupts {
        physical: None,
        ..IRQ
    });
    assert_eq!(
        control::select(&s.mmio(), &slots),
        Err(Unsupported::NoInterrupt.into())
    );
    s.with_device(|d, _| d.inject(u8::MAX));
    assert_eq!(
        control::select(&s.mmio(), &slots),
        Err(Unsupported::NoFrame.into())
    );
    s.with_device(|d, _| d.vanish());
    assert_eq!(control::select(&s.mmio(), &slots), Err(Error::Gone));
}
#[test]
fn suspend_and_abort() {
    let s = Sim::new(TimerModel::new(FrameConfig::default()), DMA_BASE);
    let t = ArchTimer::new(MemFrame::new(s.mmio()), Config::for_cpu(Timer::Virt, None)).unwrap();
    t.set_user_access();
    let plain = t.save_access().unwrap();
    t.configure_evtstream();
    let enabled = t.save_access().unwrap();
    assert!(!t.restore_access(plain));
    assert_eq!(t.regs().cntkctl().0, 2);
    assert!(t.restore_access(enabled));
    assert_eq!(t.save_access(), Ok(enabled));
    s.with_device(|d, _| d.vanish());
    assert_eq!(t.save_access(), Err(Error::Gone));
}
proptest! {
    #[test]
    fn selection(mask in any::<u8>(),virt in any::<u8>(),perms in any::<[u8;8]>()){
        let sim=Sim::new(Control::new(ModelConfig{virtual_frames:virt,writable:perms.map(u32::from)}),DMA_BASE);
        let slots=core::array::from_fn(|i|(mask&(1<<i)!=0).then_some(IRQ));
        let expected=(0..8).find(|&i|mask&virt&(1<<i)!=0&&perms[i]&0x12==0x12)
            .map(|i|(i,Timer::Virt))
            .or_else(||(0..8).rev().find(|&i|mask&(1<<i)!=0&&perms[i]&0x21==0x21).map(|i|(i,Timer::Phys)));
        prop_assert_eq!(control::select(&sim.mmio(),&slots).ok().map(|s|(s.index,s.timer)),expected);
    }
}
