//! T1 filter encodings and T2 routes, conflicts and partial teardown.
use coresight::TraceId;
use exynos_bdu::{
    Config, Controller, Error, Fault, Filter, Format, Invalid, Selector, State,
    regs::{BDU_AMATCH0, BDU_ENABLE, STOP},
    wire::ADDRESS,
};
use exynos_bdu_model::{DEBUG, Fault as Inject, Model, ModelConfig, Transfer};
use probe::query;
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
use syscon::Direct;

fn config() -> Config {
    Config {
        selector: Selector {
            base: 0x50,
            point: 3,
            offset: DEBUG.offset,
            mux: 0x23,
        },
        filter: Filter {
            path: 0xa0,
            ignore_path: 0xf,
            rdwr: Some(true),
            format: Format::Address {
                value: 0x8_0380_0000,
                ignore: 0x1fff,
            },
        },
        id: TraceId::new(71).unwrap(),
    }
}
const HIT: Transfer = Transfer {
    path: 0xa5,
    address: 0x8_0380_00f8,
    rdwr: true,
};
#[test]
fn limits() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut cfg = config();
    cfg.filter.format = Format::Address {
        value: 0,
        ignore: 1 << 36,
    };
    assert_eq!(
        Controller::new(h.mmio(), cfg).err(),
        Some(Invalid::Address.into())
    );
    cfg.filter.format = Format::Path;
    cfg.selector.point = 0;
    assert_eq!(cfg.image(), Err(Invalid::Point(0).into()));
    cfg.selector.point = 7;
    assert_eq!(cfg.image(), Err(Invalid::Point(7).into()));
    cfg.selector.point = 1;
    cfg.selector.base = 0xffff;
    assert_eq!(cfg.image(), Err(Invalid::Index.into()));
    cfg.selector.base = 0xfffe;
    assert_eq!(cfg.image().unwrap().control, 0xffff_0101);
    cfg.selector.offset = usize::MAX;
    assert_eq!(cfg.image(), Err(Invalid::Register.into()));
    assert_eq!(h.trace().len(), 0);
}
#[test]
fn matching() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut sys = Direct::new(h.mmio(), 0x44);
    let mut c = Controller::new(h.mmio(), config()).unwrap();
    c.start(&h, &mut sys).unwrap();
    assert_eq!(c.configure(config()), Err(Invalid::State.into()));
    let s = c.status().unwrap();
    assert!(s.enabled);
    assert_eq!(s.matches, [0x600e_0000, 0x0140_0000]);
    h.with_device(|d, _| {
        assert_eq!(d.offer(HIT).unwrap().mux, 0x23);
        for t in [
            Transfer {
                address: HIT.address + (1 << 13),
                ..HIT
            },
            Transfer {
                address: 1 << 36,
                ..HIT
            },
            Transfer { path: 0x25, ..HIT },
            Transfer { rdwr: false, ..HIT },
        ] {
            assert_eq!(d.offer(t), None);
        }
    });
    c.stop(&h, &mut sys).unwrap();
    let trace = h.trace();
    assert_eq!(
        query::writes(&trace, BDU_ENABLE.offset)
            .map(|x| x.1)
            .collect::<Vec<_>>(),
        [1, u64::from(STOP), 0]
    );
    assert!(
        query::rfind(&trace, |r| r.is_write_to(BDU_ENABLE.offset)).unwrap()
            < query::rfind(&trace, |r| r.is_write_to(DEBUG.offset)).unwrap()
    );
    let mut next = config();
    next.filter.format = Format::Path;
    next.filter.rdwr = None;
    c.configure(next).unwrap();
    c.start(&h, &mut sys).unwrap();
    h.with_device(|d, _| {
        assert!(
            d.offer(Transfer {
                address: 0,
                rdwr: false,
                ..HIT
            })
            .is_some()
        );
    });
    c.stop(&h, &mut sys).unwrap();
}
#[test]
fn busy() {
    for (active, selector) in [(true, 0), (false, 1)] {
        let h = Sim::new(Model::new(ModelConfig { active, selector }), DMA_BASE);
        let mut sys = Direct::new(h.mmio(), 0x44);
        let mut c = Controller::new(h.mmio(), config()).unwrap();
        assert_eq!(c.start(&h, &mut sys), Err(Fault::Busy.into()));
        c.stop(&h, &mut sys).unwrap();
        assert_eq!(query::count_writes(&h.trace(), DEBUG.offset), 0);
        assert_eq!(query::count_writes(&h.trace(), BDU_ENABLE.offset), 0);
    }
}
#[test]
fn contention() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut sys = Direct::new(h.mmio(), 0x44);
    let mut c = Controller::new(h.mmio(), config()).unwrap();
    c.start(&h, &mut sys).unwrap();
    h.with_device(|d, _| d.inject(Inject::Select(0x101)));
    assert_eq!(c.stop(&h, &mut sys), Err(Fault::Conflict.into()));
    h.with_device(|d, _| {
        assert_eq!(d.word(DEBUG), 0x101);
        assert_eq!(d.word(BDU_ENABLE), 0);
        d.inject(Inject::Select(0));
    });
    c.stop(&h, &mut sys).unwrap();
}
#[test]
fn partial() {
    for failure in [DEBUG, BDU_AMATCH0, BDU_ENABLE] {
        let h = Sim::new(Model::default(), DMA_BASE);
        let mut sys = Direct::new(h.mmio(), 0x44);
        let mut c = Controller::new(h.mmio(), config()).unwrap();
        h.with_device(|d, _| d.inject(Inject::Ignore(failure.offset)));
        assert_eq!(
            c.start(&h, &mut sys),
            Err(Fault::Write(failure.offset).into())
        );
        assert_eq!(c.state(), State::Failed);
        c.stop(&h, &mut sys).unwrap();
        assert_eq!(h.with_device(|d, _| d.word(DEBUG)), 0);
        c.start(&h, &mut sys).unwrap();
        h.with_device(|d, _| d.inject(Inject::Ignore(DEBUG.offset)));
        assert_eq!(c.stop(&h, &mut sys), Err(Fault::Write(DEBUG.offset).into()));
        c.stop(&h, &mut sys).unwrap();
        h.with_device(|d, _| d.vanish());
        assert_eq!(c.status(), Err(Error::Gone));
    }
}
#[test]
fn through_fifo() {
    use coresight_tmc::{Config as Capture, Controller as Sink, Kind, Storage};
    use coresight_tmc_model::{Fault as Event, Model as Tmc, ModelConfig as Hardware};
    let h = Sim::new(Model::default(), DMA_BASE);
    let fifo = Sim::new(Tmc::new(Hardware::new(Kind::Etf)), DMA_BASE);
    let sink = Sim::new(Tmc::new(Hardware::new(Kind::Etr)), DMA_BASE);
    let mut etr =
        Sink::external(sink.mmio(), Capture::BDU, Storage::Flat(sink.alloc(64, 64))).unwrap();
    let mut etf = Sink::new(fifo.mmio(), Capture::BDU_FIFO);
    let mut sys = Direct::new(h.mmio(), 0x44);
    let mut c = Controller::new(h.mmio(), config()).unwrap();
    sink.run(etr.start(&sink)).unwrap();
    fifo.run(etf.start(&fifo)).unwrap();
    c.start(&h, &mut sys).unwrap();
    let sample = h.with_device(|d, _| d.offer(HIT)).unwrap();
    // Logical payload for this fixture. No assumptions about wire framing.
    let frame = [
        u32::from(sample.id),
        sample.mux,
        sample.words[0],
        sample.words[1],
    ];
    fifo.with_device(|link, cx| {
        assert_eq!(link.offer(cx, &frame), 4);
        sink.with_device(|dst, context| assert_eq!(dst.offer(context, link.forwarded()), 4));
    });
    c.stop(&h, &mut sys).unwrap();
    fifo.run(etf.stop(&fifo)).unwrap();
    sink.with_device(|d, _| d.inject(Event::Stopped));
    sink.run(etr.freeze(&sink)).unwrap();
    let mut out = [0; 16];
    assert_eq!(etr.drain(&sink, &mut out), Ok(16));
    for (chunk, v) in out.as_chunks::<4>().0.iter().zip(frame) {
        assert_eq!(*chunk, v.to_le_bytes());
    }
    sink.run(etr.stop(&sink)).unwrap();
}
proptest! {
    #[test]
    fn fields(value in 0u64..=ADDRESS,ignore in 0u64..=ADDRESS,path in any::<u8>(),ignore_path in any::<u8>(),
    rdwr in prop::option::of(any::<bool>()),no_address in any::<bool>()){
        let mut cfg=config();
        cfg.filter=Filter{format:if no_address{Format::Path}else{Format::Address{value,ignore}},path,ignore_path,rdwr};
        let h=Sim::new(Model::default(),DMA_BASE);let mut sys=Direct::new(h.mmio(),0x44);
        let mut c=Controller::new(h.mmio(),cfg).unwrap();c.start(&h,&mut sys).unwrap();
        let first=Transfer{address:value^ignore,path:path^ignore_path,rdwr:rdwr.unwrap_or(false)};
        prop_assert!(h.with_device(|d,_|d.offer(first)).is_some());
        let flip=Transfer{path:first.path^1,..first};
        prop_assert_eq!(h.with_device(|d,_|d.offer(flip)).is_some(),ignore_path&1==1);
        let high=Transfer{address:first.address^(1<<35),..first};
        prop_assert_eq!(h.with_device(|d,_|d.offer(high)).is_some(),no_address || ignore&(1<<35)!=0);
        c.stop(&h,&mut sys).unwrap();
    }
}
