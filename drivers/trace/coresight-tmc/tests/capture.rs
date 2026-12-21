//! T1 ring math and T2 stateful captures.
use core::task::{Context, Waker};
use coresight_tmc::{
    Caps, Config, Controller, Error, Fault, Invalid, Kind, State, Storage, Unsupported, Wait,
    regs::{TMC_AXICTL, TMC_BUFWM, TMC_CTL, TMC_DBAHI, TMC_FFCR, TMC_MODE, TMC_TRG},
    wire::{self, Entry, PAGE},
};
use coresight_tmc_model::{Fault as Event, Model, ModelConfig};
use hw::{AmbaId, BusAddr, DmaBuffer, NopHal, dma::HostDma, testing::ZeroMmio};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

fn sim(cfg: ModelConfig) -> Sim<Model> {
    Sim::new(Model::new(cfg), DMA_BASE)
}
fn inject(s: &Sim<Model>, event: Event) {
    s.with_device(|m, _| m.inject(event));
}
fn source(s: &Sim<Model>, words: &[u32]) {
    assert_eq!(s.with_device(|m, cx| m.offer(cx, words)), words.len());
}
fn closed(s: &Sim<Model>) {
    s.with_device(|m, _| {
        assert!(m.block.locked());
        assert_eq!(m.block.tags(), 0);
        assert_eq!(m.word(TMC_CTL), 0);
    });
}
fn bytes(data: &[u32]) -> Vec<u8> {
    data.iter().copied().flat_map(u32::to_le_bytes).collect()
}

proptest! {
    #[test]
    fn descriptor(p in 0u64..1<<28,kind in prop_oneof![Just(Entry::Normal),Just(Entry::Link),Just(Entry::Last)]){
        let e=wire::entry(p<<12,kind).unwrap();
        prop_assert_eq!(e&15,kind as u32);
        prop_assert_eq!(u64::from(e>>4),p);
        prop_assert!(wire::entry((p<<12)+1,kind).is_err());
    }
    #[test]
    fn geometry(pages in 1usize..1_000_000){
        let tables=wire::table_size(pages).unwrap()/PAGE;
        prop_assert!(tables*1023+1>=pages);
        prop_assert!(tables==1||(tables-1)*1023+1<pages);
    }
    #[test]
    fn partial_reads(words in prop::collection::vec(any::<u32>(),0..81),chunk in 1usize..25){
        let s=sim(ModelConfig::new(Kind::Etr));
        let buf=s.alloc(64,16);
        let mut c=Controller::external(s.mmio(),Config::CIRCULAR,Storage::Flat(buf)).unwrap();
        s.run(c.start(&s)).unwrap();
        source(&s,&words);
        let capture=s.run(c.freeze(&s)).unwrap();
        prop_assert_eq!(capture.lost,words.len()>=16);
        let expected=bytes(&words[words.len().saturating_sub(16)..]);
        prop_assert_eq!(capture.bytes,Some(expected.len()));
        let mut got=vec![];
        let mut output=vec![0;chunk*4];
        loop{
            let n=c.drain(&s,&mut output).unwrap();
            if n==0{break}
            got.extend_from_slice(&output[..n]);
            prop_assert!(got.len()<=expected.len());
        }
        prop_assert_eq!(got,expected);
        s.run(c.stop(&s)).unwrap();
        closed(&s);
    }
}
#[test]
fn capabilities() {
    for (id, v, kind) in [
        (0x000b_b9e8, 1, Kind::Etr),
        (0x000b_b9e9, 0, Kind::Etb),
        (0x000b_b9ea, 2, Kind::Etf),
    ] {
        for w in 2..=5 {
            let caps = Caps::decode(AmbaId(id), v << 6 | w << 8).unwrap();
            assert_eq!(caps.kind, kind);
            assert_eq!(caps.width, 1 << w);
            assert_eq!(caps.alignment(), if w == 5 { 32 } else { 16 });
            assert_eq!(caps.restore, kind == Kind::Etr);
        }
    }
    for aw in 0..128 {
        let caps = Caps::decode(AmbaId(0x001b_b961), (aw << 17) | (1 << 16) | 0x440).unwrap();
        assert_eq!(
            caps.address_bits,
            match aw {
                32 | 40 | 44 | 48 | 52 => aw as u8,
                _ => 40,
            }
        );
    }
    assert_eq!(
        Caps::decode(AmbaId(0x000b_b908), 0x440),
        Err(Unsupported::Identity.into())
    );
    assert_eq!(
        Caps::decode(AmbaId(0x000b_b961), 0x640),
        Err(Unsupported::Width.into())
    );
    assert!(wire::entry(1 << 40, Entry::Last).is_err());
    assert!(wire::table_size(0).is_err());
    for (n, bytes) in [
        (1, 4096),
        (1024, 4096),
        (1025, 8192),
        (2047, 8192),
        (2048, 12288),
    ] {
        assert_eq!(wire::table_size(n), Ok(bytes));
    }
}
#[test]
fn on_chip() {
    for kind in [Kind::Etf, Kind::Etb] {
        let mut cfg = ModelConfig::new(kind);
        cfg.words = 8;
        let s = sim(cfg);
        let mut c = Controller::new(s.mmio(), Config::CIRCULAR);
        let mut out = [0xcc; 48];
        assert!(c.drain(&s, &mut out).is_err());
        for count in [0usize, 4, 8, 11] {
            s.run(c.start(&s)).unwrap();
            source(&s, &(0..count as u32).collect::<Vec<_>>());
            inject(&s, Event::Triggered);
            let capture = s.run(c.freeze(&s)).unwrap();
            assert!(capture.triggered);
            assert_eq!(capture.lost, count >= 8);
            assert_eq!(capture.bytes, None);
            assert_eq!(c.snapshot(), Some(capture));
            assert_eq!(c.drain(&s, &mut out[..3]), Err(Invalid::Output.into()));
            let a = c.drain(&s, &mut out[..8]).unwrap();
            let n = a + c.drain(&s, &mut out[a..]).unwrap();
            assert_eq!(n, count.min(8) * 4);
            assert_eq!(
                &out[..n],
                &bytes(&(count.saturating_sub(8) as u32..count as u32).collect::<Vec<_>>())
            );
            assert_eq!(c.drain(&s, &mut out), Ok(0));
            s.run(c.stop(&s)).unwrap();
            closed(&s);
        }
    }
}
#[test]
fn fifo() {
    let s = sim(ModelConfig::new(Kind::Etf));
    for cfg in [Config::FIFO, Config::ZUMA_FIFO, Config::BDU_FIFO] {
        let mut c = Controller::new(s.mmio(), cfg);
        s.run(c.start(&s)).unwrap();
        source(&s, &[1, 2, u32::MAX, 4]);
        s.with_device(|m, _| {
            assert_eq!(m.forwarded(), [1, 2, u32::MAX, 4]);
            assert_eq!(m.word(TMC_MODE), 2);
            assert_eq!(
                m.word(TMC_BUFWM),
                if cfg == Config::BDU_FIFO { 256 } else { 0 }
            );
            assert_eq!(m.word(TMC_FFCR), cfg.formatter());
        });
        assert_eq!(s.run(c.freeze(&s)), Err(Invalid::Mode.into()));
        s.run(c.stop(&s)).unwrap();
        closed(&s);
    }
}
#[test]
fn high_addresses() {
    for (model, conf, addr, expected) in [
        (ModelConfig::new(Kind::Etr), Config::ZUMA, 0x38_0000_0000, 0),
        (
            ModelConfig::new(Kind::Etr),
            Config::BDU,
            0x19_0000_0000,
            0x108,
        ),
        (
            ModelConfig::etr600(),
            Config::CIRCULAR,
            0x1280_0000_0000,
            0xf_0f3e,
        ),
    ] {
        let s = Sim::new(Model::new(model), BusAddr(addr));
        let buf = s.alloc(64, 64);
        let mut c = Controller::external(s.mmio(), conf, Storage::Flat(buf)).unwrap();
        s.run(c.start(&s)).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.word(TMC_DBAHI), (addr >> 32) as u32);
            assert_eq!(m.word(TMC_AXICTL), expected);
            assert_eq!(m.word(TMC_TRG), conf.trigger_words);
            assert_eq!(m.word(TMC_FFCR), conf.formatter());
        });
        source(&s, &[u32::MAX, 2, 3, 4]);
        inject(&s, Event::Stopped);
        let snapshot = s.run(c.freeze(&s)).unwrap();
        assert_eq!(snapshot.bytes, Some(16));
        let mut out = [0; 16];
        assert_eq!(c.drain(&s, &mut out), Ok(16));
        assert_eq!(out[..4], [0xff; 4]);
        s.run(c.stop(&s)).unwrap();
        closed(&s);
    }
}
#[test]
fn scattered_wrap() {
    let s = Sim::new(
        Model::new(ModelConfig::new(Kind::Etr)),
        BusAddr(0x22_0000_0000),
    );
    let mut pages = [s.alloc(PAGE, 4096), s.alloc(PAGE, 4096)];
    pages.swap(0, 1);
    let table = s.alloc(PAGE, 4096);
    let targets = pages.each_ref().map(|p| p.bus_addr().0);
    let mut c = Controller::external(
        s.mmio(),
        Config::CIRCULAR,
        Storage::Scatter {
            table,
            pages: &mut pages,
        },
    )
    .unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.pages(), targets);
        assert_eq!(m.word(TMC_AXICTL), 0xfbe);
    });
    let words: Vec<_> = (0..3052u32).collect();
    source(&s, &words);
    assert!(s.run(c.freeze(&s)).unwrap().lost);
    let mut out = [0; 8192];
    assert_eq!(c.drain(&s, &mut out[..100]), Ok(100));
    assert_eq!(c.drain(&s, &mut out[100..]), Ok(8092));
    assert_eq!(&out[..], bytes(&words[1004..]));
    s.run(c.stop(&s)).unwrap();
    let Ok(Storage::Scatter { table, .. }) = c.into_buffers() else {
        panic!("storage not returned")
    };
    assert_eq!(table.read_u32_le(0) & 15, 2);
    assert_eq!(table.read_u32_le(4) & 15, 1);
    assert_eq!(table.read_u32_le(8), 0);
}
#[test]
fn binding_checks() {
    let mut cfg = ModelConfig::new(Kind::Etr);
    cfg.management.auth = 0;
    let s = sim(cfg);
    let mut c =
        Controller::external(s.mmio(), Config::CIRCULAR, Storage::Flat(s.alloc(64, 16))).unwrap();
    assert_eq!(s.run(c.start(&s)), Err(Unsupported::Access.into()));
    s.run(c.stop(&s)).unwrap();
    closed(&s);
    for (address, len, cause) in [
        (1, 64, Invalid::Address),
        ((1u64 << 40) - 16, 64, Invalid::Address),
        (16, 60, Invalid::Size),
        (32, 0, Invalid::Size),
    ] {
        let s = sim(ModelConfig::new(Kind::Etr));
        let buf = HostDma::new(vec![0; len], BusAddr(address));
        let mut c = Controller::external(s.mmio(), Config::CIRCULAR, Storage::Flat(buf)).unwrap();
        assert_eq!(s.run(c.start(&s)), Err(cause.into()));
        s.run(c.stop(&s)).unwrap();
        closed(&s);
    }
    let s = sim(ModelConfig::new(Kind::Etb));
    let mut c = Controller::new(s.mmio(), Config::FIFO);
    assert_eq!(s.run(c.start(&s)), Err(Invalid::Mode.into()));
    closed(&s);
}
#[test]
fn overlapping_pages() {
    for ptr in [4096, 8192] {
        let s = sim(ModelConfig::new(Kind::Etr));
        let page = |n| HostDma::new(vec![0; PAGE], BusAddr(n));
        let mut pages = [page(8192), page(ptr)];
        let mut c = Controller::external(
            s.mmio(),
            Config::CIRCULAR,
            Storage::Scatter {
                table: page(4096),
                pages: &mut pages,
            },
        )
        .unwrap();
        assert_eq!(s.run(c.start(&s)), Err(Invalid::Overlap.into()));
        closed(&s);
    }
}
#[test]
fn stale_and_memory() {
    for (event, expected) in [
        (Event::Pointer(0x100), Fault::Pointer),
        (Event::Memory, Fault::Memory),
    ] {
        let s = sim(ModelConfig::new(Kind::Etr));
        let mut c =
            Controller::external(s.mmio(), Config::CIRCULAR, Storage::Flat(s.alloc(64, 16)))
                .unwrap();
        s.run(c.start(&s)).unwrap();
        source(&s, &[1, 2, 3, 4]);
        inject(&s, event);
        assert_eq!(s.run(c.freeze(&s)), Err(expected.into()));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.drain(&s, &mut [0; 4]), Err(Invalid::State.into()));
        s.run(c.stop(&s)).unwrap();
        closed(&s);
    }
}
fn pending(f: impl Future) {
    let mut f = core::pin::pin!(f);
    assert!(
        f.as_mut()
            .poll(&mut Context::from_waker(Waker::noop()))
            .is_pending()
    );
}
#[test]
fn cancelled() {
    let s = sim(ModelConfig::new(Kind::Etr));
    let mut c =
        Controller::external(s.mmio(), Config::CIRCULAR, Storage::Flat(s.alloc(64, 16))).unwrap();
    inject(&s, Event::StuckReady(true));
    pending(c.start(&s));
    assert_eq!(c.state(), State::Starting);
    inject(&s, Event::StuckReady(false));
    s.run(c.stop(&s)).unwrap();
    closed(&s);
    s.run(c.start(&s)).unwrap();
    source(&s, &[1, 2, 3, 4]);
    inject(&s, Event::StuckFlush(true));
    pending(c.freeze(&s));
    assert_eq!(c.state(), State::Flushing);
    assert!(s.with_device(|m, _| m.block.locked()));
    let Err(mut c) = c.into_buffers() else {
        panic!("premature DMA release")
    };
    pending(c.stop(&s));
    inject(&s, Event::StuckFlush(false));
    s.run(c.stop(&s)).unwrap();
    assert!(c.into_buffers().is_ok());
    closed(&s);
}
#[test]
fn deadlines() {
    let s = sim(ModelConfig::new(Kind::Etb));
    let mut c = Controller::new(s.mmio(), Config::CIRCULAR);
    inject(&s, Event::StuckReady(true));
    assert!(matches!(
        s.run(c.start(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Ready,
            ..
        })
    ));
    inject(&s, Event::StuckReady(false));
    s.run(c.stop(&s)).unwrap();
    s.run(c.start(&s)).unwrap();
    inject(&s, Event::StuckFlush(true));
    assert!(matches!(
        s.run(c.freeze(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Flush,
            ..
        })
    ));
    assert_eq!(s.with_device(|m, _| m.word(TMC_CTL)), 1);
    inject(&s, Event::StuckFlush(false));
    s.run(c.stop(&s)).unwrap();
    closed(&s);
}
#[test]
fn busy() {
    let s = sim(ModelConfig::new(Kind::Etb));
    inject(&s, Event::Busy);
    let mut c = Controller::new(s.mmio(), Config::CIRCULAR);
    assert_eq!(s.run(c.start(&s)), Err(Fault::Busy.into()));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(s.with_device(|m, _| m.word(TMC_CTL)), 1);
}
#[test]
fn send() {
    let h = NopHal::new();
    let mut c = Controller::external(
        ZeroMmio,
        Config::CIRCULAR,
        Storage::Flat(HostDma::new([0; 64], BusAddr(0))),
    )
    .unwrap();
    {
        let f = c.start(&h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.freeze(&h);
        hw::testing::assert_send(&f);
        println!("freeze {}", size_of_val(&f));
    }
    {
        let f = c.stop(&h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}

#[test]
fn external_flush() {
    for conf in [Config::CIRCULAR, Config::QDSS] {
        let s = sim(ModelConfig::new(Kind::Etr));
        let mut c = Controller::external(s.mmio(), conf, Storage::Flat(s.alloc(64, 16))).unwrap();
        s.run(c.start(&s)).unwrap();
        source(&s, &[1, 2, 3, 4]);
        assert!(s.with_device(|m, _| m.flush_in()));
        let stops = conf == Config::QDSS;
        assert_eq!(c.status().unwrap().ready, stops);
        assert_eq!(
            s.with_device(|m, cx| m.offer(cx, &[5, 6, 7, 8])),
            if stops { 0 } else { 4 }
        );
        assert_eq!(
            s.run(c.freeze(&s)).unwrap().bytes,
            Some(if stops { 16 } else { 32 })
        );
        s.run(c.stop(&s)).unwrap();
        closed(&s);
    }
}

#[test]
fn device_destination() {
    let s = sim(ModelConfig::new(Kind::Etr));
    let mut buf = s.alloc(128, 128);
    buf.write_bytes(0, &[0xa5; 128]);
    let seg = hw::Segment::new(buf.bus_addr(), buf.len() as u32);
    let mut peer = Controller::peer(s.mmio(), Config::ZUMA, seg).unwrap();
    s.run(peer.start(&s)).unwrap();
    let mut peer = peer.into_buffers().err().unwrap();
    assert_eq!(s.run(peer.freeze(&s)), Err(Invalid::Mode.into()));
    source(&s, &[3, 2, 1, 0]);
    s.run(peer.stop(&s)).unwrap();
    assert_eq!(buf.read_u32_le(4), 2);
    assert_eq!(buf.read_u32_le(16), 0xa5a5_a5a5);
    assert!(matches!(peer.into_buffers(),Ok(Storage::Peer(x)) if x==seg));
    closed(&s);
}
#[test]
fn reject_invalid_peer() {
    let s = sim(ModelConfig::new(Kind::Etr));
    for (addr, n) in [
        (1, 32),
        (0x4000_0000, 0),
        (0x4000_0000, 7),
        (u64::MAX - 15, 32),
        (1u64 << 63, 64),
    ] {
        let mut peer =
            Controller::peer(s.mmio(), Config::ZUMA, hw::Segment::new(BusAddr(addr), n)).unwrap();
        assert!(matches!(
            s.run(peer.start(&s)),
            Err(Error::Invalid(Invalid::Size | Invalid::Address))
        ));
        s.run(peer.stop(&s)).unwrap();
        closed(&s);
    }
}

#[test]
fn live_pointer_crossing_and_ownership() {
    use coresight::Position;
    let base = 0xffff_ffe0;
    let s = Sim::new(Model::new(ModelConfig::etr600()), BusAddr(base));
    let buf = s.alloc(64, 16);
    let mut c = Controller::external(s.mmio(), Config::QDSS, Storage::Flat(buf)).unwrap();
    let mut out = [0x55; 32];
    let start = Position {
        offset: 0,
        capacity: 64,
    };
    assert_eq!(c.position(), Err(Invalid::State.into()));
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.position(), Ok(start));
    inject(&s, Event::Advance(base + 32));
    assert_eq!(c.position(), Err(Fault::Moving.into()));
    assert_eq!(
        c.position(),
        Ok(Position {
            offset: 32,
            ..start
        })
    );
    for addr in [base - 16, base + 64, base + 1] {
        inject(&s, Event::Pointer(addr));
        assert_eq!(c.position(), Err(Fault::Pointer.into()));
    }
    for pos in [
        Position {
            offset: 64,
            ..start
        },
        Position { offset: 1, ..start },
        Position {
            capacity: 68,
            ..start
        },
    ] {
        assert_eq!(c.read_live(&s, pos, &mut out), Err(Invalid::Output.into()));
    }
    assert_eq!(
        c.read_live(&s, start, &mut out[..3]),
        Err(Invalid::Output.into())
    );
    assert_eq!(out, [0x55; 32]);
    let data = (0..20).collect::<Vec<u32>>();
    source(&s, &data);
    c.read_live(
        &s,
        Position {
            offset: 48,
            ..start
        },
        &mut out,
    )
    .unwrap();
    assert_eq!(out.as_slice(), bytes(&data[12..]));
    let capture = s.run(c.freeze(&s)).unwrap();
    assert_eq!(capture.bytes, Some(64));
    assert_eq!(c.read_live(&s, start, &mut out), Err(Invalid::State.into()));
    assert_eq!(c.drain(&s, &mut out), Ok(32));
    assert_eq!(out.as_slice(), bytes(&data[4..12]));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn live_only_on_running_memory() {
    for kind in [Kind::Etb, Kind::Etf, Kind::Etr] {
        let s = sim(ModelConfig::new(kind));
        let mut c = if kind == Kind::Etr {
            Controller::peer(s.mmio(), Config::ZUMA, hw::Segment::new(DMA_BASE, 4096)).unwrap()
        } else {
            Controller::new(s.mmio(), Config::CIRCULAR)
        };
        s.run(c.start(&s)).unwrap();
        assert_eq!(c.position(), Err(Invalid::Mode.into()));
        s.run(c.stop(&s)).unwrap();
    }
    for (event, fault) in [
        (Event::Memory, Fault::Memory),
        (Event::Stopped, Fault::Context),
    ] {
        let s = sim(ModelConfig::etr600());
        let mut c =
            Controller::external(s.mmio(), Config::CIRCULAR, Storage::Flat(s.alloc(64, 16)))
                .unwrap();
        s.run(c.start(&s)).unwrap();
        let pos = c.position().unwrap();
        inject(&s, event);
        assert_eq!(c.position(), Err(fault.into()));
        assert_eq!(c.read_live(&s, pos, &mut [0; 4]), Err(fault.into()));
        s.run(c.stop(&s)).unwrap();
    }
}
