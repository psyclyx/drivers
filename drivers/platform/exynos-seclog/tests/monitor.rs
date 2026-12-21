//! Per-CPU messages, SMCCC ownership and damaged firmware buffers.
use exynos_seclog::{
    Config, Controller, Entry, Error, Fault, Invalid, Loader, Report, State, Unsupported,
    wire::{self, BYTES, CPUS, HEADER, INFO, INITIAL, LIMIT, READ, RETURN, SLOT, START, WRITE},
};
use exynos_seclog_model::{Conduit, Injection, Model, ModelConfig};
use hw::{BusAddr, DmaBuffer, Kind, NopHal, dma::HostDma, testing::assert_send};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim, SimDma};
const IRQ: Config = Config { hwirq: 32 };
type Logs = Controller<SimDma<Model>>;
fn new(s: &Sim<Model>) -> Logs {
    let buf = s.alloc(BYTES, 4096);
    Controller::new(buf, IRQ).map_err(|e| e.0).unwrap()
}
fn ready(s: &Sim<Model>) -> Logs {
    let mut c = new(s);
    c.register(s, &mut Conduit::new(s, s.mmio())).unwrap();
    c
}
fn emit(s: &Sim<Model>, cpu: u8, b: &[u8]) {
    s.with_device(|d, cx| assert!(d.append(cx, cpu, 1, 2, b)));
}
fn expect(c: &mut Logs, s: &Sim<Model>, cpu: u8, b: &[u8]) {
    let mut out = [0x55; LIMIT + 1];
    assert_eq!(
        c.pop(s, cpu, &mut out).unwrap(),
        Some(Entry {
            seconds: 1,
            micros: 2,
            len: b.len()
        })
    );
    assert_eq!(&out[..b.len()], b);
    assert_eq!(out[b.len()], 0x55);
}
#[test]
fn constructors_and_ownership() {
    let h = NopHal::new();
    let base = BusAddr(0xfff8_0000);
    let mut conduit = smccc_model::Model::default();
    conduit.status(0x1234_5678_0000_0000);
    let buf = HostDma::new(vec![0; BYTES], base);
    let (e, buf) = Controller::new(buf, Config { hwirq: 0 }).err().unwrap();
    assert_eq!(e, Invalid::Interrupt.into());
    let mut c = Controller::new(buf, IRQ).map_err(|e| e.0).unwrap();
    assert_send(&c);
    assert_eq!(c.on_irq(&h), Err(Invalid::State.into()));
    assert_eq!(c.state(), State::Attached);
    let report = c.register(&h, &mut conduit).unwrap();
    assert!(!report.has_diagnostics());
    assert_eq!(report.loader(6), Some(Loader::Ready));
    assert_eq!(c.register(&h, &mut conduit), Err(Invalid::State.into()));
    assert_eq!(
        conduit.calls,
        [[0x8200_0610, base.0, 0x8_0000, 32, 0, 0, 0, 0]]
    );
    let mut c = c.into_buffer().err().unwrap();
    c.after_reset(&h);
    assert_eq!(c.into_buffer().ok().unwrap().bus_addr(), base);
    for bad in [0, 1, 0xfff8_1000, 0x1_0000_0000, u64::MAX] {
        assert_eq!(
            wire::frame(BusAddr(bad), BYTES, 32),
            Err(Invalid::Address.into())
        );
    }
    for size in [0, BYTES - 1, BYTES + 1, usize::MAX] {
        assert_eq!(wire::frame(base, size, 32), Err(Invalid::Size.into()));
    }
}
#[test]
fn loader_fields() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = new(&s);
    s.with_device(|d, _| d.inject(Injection::Reply(0xa65f_e210)));
    let r = c.register(&s, &mut Conduit::new(&s, s.mmio())).unwrap();
    assert!(r.has_diagnostics());
    assert_eq!(c.state(), State::Registered);
    for (i, x) in [
        Loader::Ready,
        Loader::Initialized,
        Loader::NonSecure,
        Loader::BadStatus,
        Loader::Unsupported,
        Loader::Other(5),
        Loader::Other(6),
    ]
    .into_iter()
    .enumerate()
    {
        assert_eq!(r.loader(i as u8), Some(x));
    }
    assert_eq!(r.loader(7), None);
    emit(&s, 0, b"ok");
    expect(&mut c, &s, 0, b"ok");
}
#[test]
fn negative_replies_and_retries() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = new(&s);
    let mut m = Conduit::new(&s, s.mmio());
    for (raw, e) in [
        (u64::MAX, Fault::Size.into()),
        (0xffff_fffe, Fault::Address.into()),
        (0xffff_fffd, Fault::Interrupt.into()),
        (0x8200_0610, Unsupported::Service.into()),
    ] {
        s.with_device(|d, _| d.inject(Injection::Reply(raw)));
        assert_eq!(c.register(&s, &mut m), Err(e));
        assert_eq!(c.state(), State::Attached);
    }
    c.register(&s, &mut m).unwrap();
    let mut another = new(&s);
    assert_eq!(another.register(&s, &mut m), Err(Fault::Duplicate.into()));
    assert_eq!(another.state(), State::Pending);
    s.with_device(|d, _| d.reset());
    another.after_reset(&s);
    s.with_device(|d, _| d.inject(Injection::Reply(17)));
    assert_eq!(another.register(&s, &mut m), Err(Fault::Status(17).into()));
    assert_eq!(another.state(), State::Pending);
    another.after_reset(&s);
    s.with_device(|d, _| d.vanish());
    assert_eq!(another.register(&s, &mut m), Err(Error::Gone));
    assert!(another.into_buffer().is_err());
}
#[test]
fn transport_class() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = new(&s);
    let mut m = smccc_model::Model::default();
    m.replies.push_back(Err(Kind::Timeout));
    assert_eq!(
        c.register(&s, &mut m),
        Err(Fault::Transport(Kind::Timeout).into())
    );
    assert_eq!(c.state(), State::Pending);
}
#[test]
fn short_output_is_retryable() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = ready(&s);
    assert!(c.enabled());
    emit(&s, 0, &[]);
    emit(&s, 0, &[0xff; LIMIT]);
    emit(&s, 7, b"a\0b");
    assert!(s.irq_asserted());
    assert_eq!(c.on_irq(&s), Ok(0x81));
    assert_eq!(c.pop(&s, 8, &mut []), Err(Invalid::Cpu(8).into()));
    expect(&mut c, &s, 0, &[]);
    assert_eq!(
        c.pop(&s, 0, &mut [0; 127]),
        Err(Invalid::Output(LIMIT).into())
    );
    expect(&mut c, &s, 7, b"a\0b");
    assert_eq!(c.on_irq(&s), Ok(1));
    expect(&mut c, &s, 0, &[0xff; LIMIT]);
    assert_eq!(c.pop(&s, 0, &mut []), Ok(None));
    s.with_device(|d, cx| {
        assert!(!d.append(cx, 0, 1, 2, &[0; LIMIT + 1]));
        assert!(!d.append(cx, 8, 1, 2, b"bad"));
    });
}
#[test]
fn rollover_and_return_marker() {
    let cfg = ModelConfig {
        count: u32::MAX - 1,
        first: SLOT - 20,
    };
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let mut c = ready(&s);
    emit(&s, 0, b"abc");
    emit(&s, 0, b"defg");
    emit(&s, 0, b"h");
    expect(&mut c, &s, 0, b"abc");
    s.with_device(|d, cx| {
        assert_eq!(d.config(), cfg);
        assert_eq!(cx.read_u32_le(DMA_BASE.offset(RETURN as u64)), u32::MAX);
        assert_eq!(cx.read_u32_le(DMA_BASE.offset(READ as u64)), u32::MAX);
    });
    assert_eq!(c.pop(&s, 0, &mut []), Err(Invalid::Output(4).into()));
    expect(&mut c, &s, 0, b"defg");
    s.with_device(|_, cx| {
        assert_eq!(cx.read_u32_le(DMA_BASE.offset(RETURN as u64)), 0);
        assert_eq!(cx.read_u32_le(DMA_BASE.offset(READ as u64)), 0);
    });
    emit(&s, 0, b"last");
    expect(&mut c, &s, 0, b"h");
    expect(&mut c, &s, 0, b"last");
}
#[test]
fn bad_pointers_and_lengths() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = ready(&s);
    emit(&s, 0, b"valid");
    let mut out = [0; LIMIT];
    for bad in [
        0,
        1,
        DMA_BASE.0,
        DMA_BASE.0 + 33,
        DMA_BASE.0 + (SLOT - HEADER) as u64,
        DMA_BASE.0 + (SLOT + INFO) as u64,
        u64::MAX,
    ] {
        s.with_device(|_, cx| cx.write_u64_le(DMA_BASE.offset(START as u64), bad));
        assert_eq!(c.pop(&s, 0, &mut out), Err(Fault::Position.into()));
    }
    s.with_device(|_, cx| {
        let edge = DMA_BASE.offset((SLOT - HEADER - 4) as u64);
        cx.write_u64_le(DMA_BASE.offset(START as u64), edge.0);
        cx.write_u32_le(edge, 4);
    });
    assert_eq!(c.pop(&s, 0, &mut out), Err(Fault::Length(4).into()));
    for n in [129, u32::MAX] {
        s.with_device(|_, cx| {
            cx.write_u64_le(
                DMA_BASE.offset(START as u64),
                DMA_BASE.offset(INFO as u64).0,
            );
            cx.write_u32_le(DMA_BASE.offset(INFO as u64), n);
        });
        assert_eq!(c.pop(&s, 0, &mut out), Err(Fault::Length(n).into()));
    }
    s.with_device(|_, cx| {
        assert_eq!(cx.read_u32_le(DMA_BASE.offset(READ as u64)), 0);
        cx.write_u32_le(DMA_BASE.offset(INFO as u64), 5);
        cx.write_u32_le(DMA_BASE.offset(WRITE as u64), u32::MAX);
    });
    assert_eq!(c.pop(&s, 0, &mut out), Err(Fault::Counts.into()));
    s.with_device(|_, cx| cx.write_u32_le(DMA_BASE.offset(WRITE as u64), 1));
    expect(&mut c, &s, 0, b"valid");
}
#[test]
fn disable_and_discard() {
    let s = Sim::new(
        Model::new(ModelConfig {
            first: SLOT - 20,
            count: 8,
        }),
        DMA_BASE,
    );
    let mut c = ready(&s);
    emit(&s, 0, b"a");
    emit(&s, 0, b"b");
    emit(&s, 1, b"c");
    expect(&mut c, &s, 0, b"a");
    s.with_device(|_, cx| cx.write_u64_le(DMA_BASE.offset(INITIAL as u64), 0));
    assert_eq!(c.pop(&s, 0, &mut [0; 1]), Err(Fault::Position.into()));
    c.discard(&s, 0).unwrap();
    assert_eq!(c.on_irq(&s), Ok(2));
    c.set_enabled(false);
    assert_eq!(c.pop(&s, 1, &mut [0; 1]), Err(Invalid::State.into()));
    assert_eq!(c.on_irq(&s), Ok(0));
    c.set_enabled(true);
    assert_eq!(c.pop(&s, 1, &mut [0; 1]), Ok(None));
    emit(&s, 0, b"after");
    expect(&mut c, &s, 0, b"after");
}
proptest! {
    #[test]
    fn queued_messages(cpu in 0..CPUS as u8,data in prop::collection::vec(prop::collection::vec(any::<u8>(),0..=LIMIT),1..16)){
        let s=Sim::new(Model::new(ModelConfig{first:SLOT-64,count:25}),DMA_BASE);
        let mut c=ready(&s);
        for msg in &data{emit(&s,cpu,msg);}
        for msg in &data{expect(&mut c,&s,cpu,msg);}
        prop_assert_eq!(c.on_irq(&s),Ok(0));
    }
    #[test]
    fn upper_bits_ignored(w0 in any::<u32>(),high in any::<u32>()){
        prop_assert_eq!(Report::parse(u64::from(w0)),Report::parse(u64::from(high)<<32|u64::from(w0)));
    }
}
