//! Local capture, errata and PPI service with the CPU source on one port.
use arm_sysreg_model::{Port, TSB, WRITE};
use coresight_etm::{Config, Controller as Source, Scope, System};
use coresight_etm_model::{Instruction, Level};
use coresight_trbe::{
    Action, Caps, Controller, Errata, Fault, Invalid, Irq, Page, State, Status, Unsupported,
    Window,
    regs::{
        ABORT, ENABLE, FILLED, IRQ, PROG, STAGE1, STAGE2, STOP, TRBBASER_EL1, TRBLIMITR_EL1,
        TRBPTR_EL1, TRBSR_EL1, TRIGGER, WRAP,
    },
    wire::PAD,
};
use coresight_trbe_model::{Fault as Inject, Model, ModelConfig};
use hw::{DmaBuffer, Kind};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

const VA: u64 = 0xffff_8000_0040_0000;
const PAGE: usize = 4096;
type Sink = Controller<Port<SimMmio<Model>>, SimDma<Model>>;

fn sink(cfg: ModelConfig, pages: usize) -> (Sim<Model>, Sink) {
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let mut b = s.alloc(PAGE * pages, PAGE as u64);
    b.write_bytes(0, &vec![0xdd; PAGE * pages]);
    assert_ne!(VA, b.bus_addr().0);
    s.with_device(|m, _| m.map(VA, &b));
    let c = Controller::new(Port(s.mmio()), b, VA, Page::K4);
    (s, c)
}
fn inject(s: &Sim<Model>, e: Inject) {
    s.with_device(|m, _| m.inject(e));
}
fn raw(s: &Sim<Model>, data: &[u8]) -> usize {
    s.with_device(|m, cx| m.emit(cx, data))
}
fn trace(s: &Sim<Model>, level: Level, data: &[u8]) -> usize {
    s.with_device(|m, cx| {
        m.step(
            cx,
            Instruction {
                pc: 0x1234,
                level,
                context: 3,
                vmid: 1,
            },
            data,
        )
    })
}
fn clear(s: &Sim<Model>) {
    assert_eq!(s.with_device(|m, _| m.words()), [0; 4]);
}

#[test]
fn source_and_sink_share_filter_irq_and_power() {
    let (s, mut c) = sink(ModelConfig::default(), 2);
    let mut src = Source::new(System::new(Port(s.mmio())), Config::new(None, Scope::User));
    assert!(c.irq_handle().is_err());
    let layout = c.start(&s, Window::whole(PAGE)).unwrap();
    assert_eq!(layout.limit, VA + PAGE as u64);
    let irq = c.irq_handle().unwrap();
    assert_eq!(c.on_irq(&s), Ok(Irq::None));
    s.run(src.start(&s)).unwrap();
    assert_eq!(trace(&s, Level::Kernel, &[1; 16]), 0);
    assert_eq!(trace(&s, Level::User, &[2; 16]), 16);
    assert_eq!(c.read(0, &mut [0; 5]), Err(Invalid::State.into()));
    inject(&s, Inject::Spurious);
    assert!(irq.pending().unwrap());
    assert_eq!(c.on_irq(&s), Ok(Irq::Continued));
    assert!(!irq.pending().unwrap());
    assert_eq!(trace(&s, Level::User, &[0x6b; PAGE]), PAGE - 16);
    assert!(s.irq_asserted() && irq.pending().unwrap());
    let Irq::Full(snapshot) = c.on_irq(&s).unwrap() else {
        panic!()
    };
    assert!(!s.irq_asserted());
    assert_eq!(snapshot.bytes, PAGE);
    assert!(snapshot.full && snapshot.status.stopped());
    assert_eq!(trace(&s, Level::User, &[3; 16]), 0);
    assert_eq!(s.with_device(|m, _| m.source().filter()) & 3, 0);
    let mut capture = [0u8; PAGE];
    assert_eq!(c.read(0, &mut capture).unwrap(), PAGE);
    assert_eq!(&capture[..16], &[2; 16]);
    assert!(capture[16..].iter().all(|&b| b == 0x6b));
    assert_eq!(c.read(PAGE, &mut capture).unwrap(), 0);
    assert_eq!(c.read(PAGE + 1, &mut capture), Err(Invalid::Read.into()));
    assert_eq!(c.rearm(&s, Window::whole(16)), Err(Invalid::Window.into()));
    assert_eq!(c.snapshot(), Some(snapshot));
    c.rearm(
        &s,
        Window {
            offset: PAGE,
            bytes: PAGE,
        },
    )
    .unwrap();
    assert_eq!(c.snapshot(), None);
    assert_eq!(s.with_device(|m, _| m.source().filter()) & 3, 1);
    assert_eq!(trace(&s, Level::User, &[0x7c; 32]), 32);
    s.run(src.suspend(&s)).unwrap();
    let part = c.freeze(&s).unwrap();
    assert_eq!((part.offset, part.bytes, part.full), (PAGE, 32, false));
    assert_eq!(c.read(16, &mut capture).unwrap(), 16);
    assert_eq!(&capture[..16], &[0x7c; 16]);
    c.stop(&s).unwrap();
    clear(&s);
    inject(&s, Inject::Reset);
    c.start(&s, Window::whole(PAGE * 2)).unwrap();
    s.run(src.resume(&s)).unwrap();
    assert_eq!(trace(&s, Level::User, &[9; 64]), 64);
    s.run(src.stop(&s)).unwrap();
    assert_eq!(c.freeze(&s).unwrap().bytes, 64);
    c.stop(&s).unwrap();
    clear(&s);
    assert!(c.into_parts().is_ok());
}

#[test]
fn errata_overwrite_and_overrun_stay_in_bounds() {
    let (s, mut c) = sink(
        ModelConfig {
            midr: 0x410f_d470,
            ..ModelConfig::default()
        },
        4,
    );
    let layout = c
        .start(
            &s,
            Window {
                offset: 32,
                bytes: 3 * PAGE - 32,
            },
        )
        .unwrap();
    assert_eq!(layout.base, VA + PAGE as u64);
    assert_eq!(layout.write, layout.base + 256);
    assert_eq!(layout.limit, layout.base + PAGE as u64);
    assert_eq!(layout.capacity, PAGE - 256);
    assert_eq!(layout.padding, PAGE - 32 + 256);
    assert_eq!(layout.reserved, 3 * PAGE - 32);
    assert_eq!(raw(&s, &[0x32; PAGE]), layout.capacity);
    assert_eq!(s.with_device(|m, _| m.words()[1]), layout.base + 256);
    let Irq::Full(v) = c.on_irq(&s).unwrap() else {
        panic!()
    };
    assert_eq!((v.bytes, v.padding), (PAGE - 256, layout.padding));
    let mut prefix = [0; 32];
    assert_eq!(c.read(layout.padding - 16, &mut prefix).unwrap(), 32);
    assert_eq!(&prefix[..16], &[PAD; 16]);
    assert_eq!(&prefix[16..], &[0x32; 16]);
    c.stop(&s).unwrap();
    let Ok((_, backing)) = c.into_parts() else {
        panic!()
    };
    // Affected hardware touches the prefix and the scratch page.
    // The adjacent window still belongs entirely to its caller.
    assert_eq!(backing.read_u8(0), 0xdd);
    assert_eq!(backing.read_u8(PAGE), 0xa5);
    assert_eq!(backing.read_u8(PAGE + 256), 0x32);
    assert_eq!(backing.read_u8(2 * PAGE), 0x5a);
    assert_eq!(backing.read_u8(3 * PAGE), 0xdd);
}

#[test]
fn pending_wrap_during_freeze_and_alignment() {
    let (s, mut c) = sink(ModelConfig::default(), 1);
    let layout = c
        .start(
            &s,
            Window {
                offset: 17,
                bytes: PAGE - 17,
            },
        )
        .unwrap();
    assert_eq!((layout.write, layout.padding), (VA + 32, 15));
    assert_eq!(raw(&s, &[4; 64]), 64);
    let v = c.freeze(&s).unwrap();
    assert_eq!(v.bytes, 64);
    let mut out = [0; 80];
    assert_eq!(c.read(0, &mut out).unwrap(), 79);
    assert_eq!(&out[..15], &[PAD; 15]);
    assert_eq!(&out[15..79], &[4; 64]);
    assert_eq!(out[79], 0);
    c.rearm(&s, Window::whole(PAGE)).unwrap();
    inject(&s, Inject::WrapOnDrain);
    assert!(!s.irq_asserted());
    let full = c.freeze(&s).unwrap();
    assert!(full.full && full.status.pending());
    assert_eq!(full.bytes, PAGE);
    assert!(!s.irq_asserted());
    c.stop(&s).unwrap();
}

#[test]
fn full_status_and_fault_precedence() {
    for bits in [ABORT, TRIGGER, STAGE1 << 26, STAGE2 << 26] {
        let (s, mut c) = sink(ModelConfig::default(), 1);
        c.start(&s, Window::whole(PAGE)).unwrap();
        let word = bits | IRQ | STOP | WRAP | FILLED;
        inject(&s, Inject::Status(word));
        assert_eq!(c.on_irq(&s), Err(Fault::Abort(word).into()));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.snapshot(), None);
        assert!(!s.irq_asserted());
        c.stop(&s).unwrap();
        clear(&s);
    }
    let wrap = Status(WRAP | IRQ | FILLED);
    assert_eq!(wrap.action(VA, VA, Errata::NONE), Action::Full);
    assert_eq!(wrap.action(VA + 16, VA, Errata::NONE), Action::Spurious);
    assert_eq!(wrap.action(VA + 16, VA, Errata::OVERWRITE), Action::Full);
}
#[test]
fn readback_and_sync_failures_retain_storage() {
    for event in [
        Inject::Ignore(TRBBASER_EL1),
        Inject::Ignore(TRBPTR_EL1),
        Inject::Ignore(TRBLIMITR_EL1),
        Inject::EnableSync,
        Inject::Trap(TSB),
    ] {
        let (s, mut c) = sink(ModelConfig::default(), 1);
        inject(&s, event);
        let r = if event == Inject::Trap(TSB) {
            c.start(&s, Window::whole(PAGE)).unwrap();
            c.stop(&s)
        } else {
            c.start(&s, Window::whole(PAGE)).map(drop)
        };
        let expected = if let Inject::Ignore(reg) = event {
            Fault::Write(reg.encoding())
        } else {
            Fault::Bus(Kind::Device)
        };
        assert_eq!(r, Err(expected.into()));
        assert_eq!(c.state(), State::Failed);
        let Err(mut c) = c.into_parts() else { panic!() };
        c.stop(&s).unwrap();
        clear(&s);
    }
}

#[test]
fn reject_unowned_interrupt_before_start() {
    let (s, mut c) = sink(
        ModelConfig {
            status: IRQ,
            limit: VA | ENABLE,
            ..ModelConfig::default()
        },
        1,
    );
    assert_eq!(c.start(&s, Window::whole(PAGE)), Err(Fault::Busy.into()));
    c.stop(&s).unwrap();
    assert_eq!(s.with_device(|m, _| m.words()), [0, 0, VA | ENABLE, IRQ]);
}

#[test]
fn changed_mapping_and_cpu_cannot_be_silently_released() {
    for changed in [Inject::Base(VA + 4096), Inject::Migrate(0x410f_d490)] {
        let cfg = ModelConfig::default();
        let (s, mut c) = sink(cfg, 1);
        c.start(&s, Window::whole(PAGE)).unwrap();
        inject(&s, changed);
        assert_eq!(c.freeze(&s), Err(Fault::Changed.into()));
        assert_eq!(c.stop(&s), Err(Fault::Changed.into()));
        let Err(mut c) = c.into_parts() else { panic!() };
        assert_ne!(s.with_device(|m, _| m.words()[2]) & ENABLE, 0);
        inject(&s, Inject::Migrate(cfg.midr));
        inject(&s, Inject::Base(VA));
        c.stop(&s).unwrap();
        clear(&s);
    }
}

#[test]
fn malformed_pointer_or_mapping() {
    for p in [VA - 1, VA + PAGE as u64 + 1, u64::MAX] {
        let (s, mut c) = sink(ModelConfig::default(), 1);
        c.start(&s, Window::whole(PAGE)).unwrap();
        inject(&s, Inject::Pointer(p));
        assert_eq!(c.freeze(&s), Err(Fault::Pointer.into()));
        assert!(c.snapshot().is_none());
        c.stop(&s).unwrap();
    }
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(Port(s.mmio()), s.alloc(PAGE, 4096), VA, Page::K4);
    c.start(&s, Window::whole(PAGE)).unwrap();
    assert_eq!(raw(&s, &[0xaa; 64]), 0);
    assert_eq!(c.status().unwrap().ec(), STAGE1);
    assert!(c.on_irq(&s).is_err());
    c.stop(&s).unwrap();
}

#[test]
fn clear_pending_is_retryable() {
    let (s, mut c) = sink(ModelConfig::default(), 1);
    c.start(&s, Window::whole(PAGE)).unwrap();
    inject(&s, Inject::Spurious);
    inject(&s, Inject::Trap(WRITE | u32::from(TRBSR_EL1.encoding())));
    assert_eq!(c.on_irq(&s), Err(Fault::Bus(Kind::Device).into()));
    assert!(s.irq_asserted());
    c.stop(&s).unwrap();
    clear(&s);
}

#[test]
fn erratum_cpu_ranges() {
    for (midr, err) in [
        (0x410f_d462, Errata::SYNC | Errata::DRAIN),
        (0x410f_d463, Errata::NONE),
        (0x410f_d470, Errata::OVERWRITE | Errata::OVERRUN),
        (0x412f_d480, Errata::OVERWRITE | Errata::OVERRUN),
        (0x412f_d481, Errata::NONE),
        (0x6d0f_d490, Errata::OVERWRITE | Errata::OVERRUN),
    ] {
        assert_eq!(Errata::detect(midr), err);
    }
    let (s, mut c) = sink(
        ModelConfig {
            midr: 0x410f_d462,
            ..ModelConfig::default()
        },
        1,
    );
    c.start(&s, Window::whole(PAGE)).unwrap();
    c.stop(&s).unwrap();
    assert_eq!(s.with_device(|m, _| m.source().barriers().1), 2);
    clear(&s);
}

#[test]
fn ownership_architecture_and_geometry() {
    let dfr = 0x1100_0000_0000;
    for (cpu, dfr, id, cause) in [
        (0, 0, 0, Unsupported::Extension),
        (0, 1 << 44, 0, Unsupported::Filter),
        (0, dfr, PROG, Unsupported::Owned),
        (0, dfr, 12, Unsupported::Alignment),
        (0x410f_d461, dfr, 0, Unsupported::Broken),
    ] {
        assert_eq!(Caps::decode(cpu, dfr, id, Errata::NONE), Err(cause.into()));
    }
    let c = Caps::decode(0, dfr, 4, Errata::NONE).unwrap();
    let w = Window::whole(PAGE);
    assert_eq!(
        w.layout(c, VA + 32, PAGE, Page::K4),
        Err(Invalid::Alignment.into())
    );
    assert_eq!(
        w.layout(c, u64::MAX - 4095, PAGE, Page::K4),
        Err(Invalid::Overflow.into())
    );
    assert_eq!(w.layout(c, VA, 0, Page::K4), Err(Invalid::Window.into()));
    let range = Window {
        offset: usize::MAX - 5,
        bytes: 100,
    };
    assert_eq!(
        range.layout(c, VA, PAGE, Page::K4),
        Err(Invalid::Overflow.into())
    );
    let (s, mut c) = sink(ModelConfig::default(), 1);
    c.workarounds(Errata::OVERRUN).unwrap();
    assert_eq!(c.start(&s, w), Err(Invalid::Window.into()));
    clear(&s);
}
