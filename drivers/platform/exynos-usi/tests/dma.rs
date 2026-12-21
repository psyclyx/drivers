//! PL330 instruction execution and serial targets on one DMA bus.
mod common;
use common::{SPI, fast};
use dma::Payloads;
use exynos_usi::{Controller, DmaConfig, DmaController, Error, Invalid, State, Wait, wire};
use exynos_usi_model::{Fault, SPI_CONFIG, link};
use hw::{
    BusAddr,
    time::{ms, us},
};
use pl330::Token;
use pl330_model::windows;

use spi::{Select, Spi, Transfer, Word, Words};

use link::fixture::{self, Bus, LINES, World, config, data, finish};
fn world() -> World {
    fixture::world(
        SPI_CONFIG,
        spi_model::TargetBus::default().with(0, spi_model::Loopback),
    )
}
fn start(s: &World, capacity: usize) -> (Bus<'_>, [Token; 2]) {
    fixture::start(s, fast(SPI_CONFIG), capacity)
}
#[test]
fn duplex() {
    let s = world();
    let (mut c, tokens) = start(&s, 128);
    let tx = [0xa5; 96];
    let mut rx = [0; 96];
    s.run_within(
        ms(50),
        c.transfer(&s, SPI, &mut [Transfer::Duplex(&tx, &mut rx)]),
    )
    .unwrap()
    .unwrap();
    assert_eq!(tx, rx);
    s.with_device(|m, _| {
        assert_eq!(m.port.spi.messages[0].1, tx);
        assert_eq!(
            m.packets,
            [link::Packet {
                tx: true,
                rx: true,
                width: 1,
                burst: 4,
                words: 96
            }]
        );
    });
    finish(&s, c, tokens);
}

#[test]
fn mixed_message() {
    let s = world();
    let (mut c, tokens) = start(&s, 96);
    let tx = [91; 96 + 85];
    let mut read = [0; 100];
    let mut zeros = [2; 128];
    let mut answer = [0; 65];
    let mut ops = [
        Transfer::Write(&[1, 2, 3]),
        Transfer::Write(&tx),
        Transfer::Read(&mut read, 0xff),
        Transfer::Read(&mut zeros, 0),
        Transfer::Duplex(&[42; 65], &mut answer),
        Transfer::Write(&[10]),
    ];
    s.run(c.transfer(&s, SPI, &mut ops)).unwrap();
    assert_eq!(read, [0xff; 100]);
    assert_eq!(zeros, [0; 128]);
    assert_eq!(answer, [42; 65]);
    s.with_device(|m, _| {
        assert_eq!(m.port.spi.messages.len(), 1);
        let wire = &m.port.spi.messages[0].1;
        assert_eq!(wire.len(), 3 + tx.len() + 100 + 128 + 65 + 1);
        assert_eq!(&wire[..3], &[1, 2, 3]);
        assert_eq!(&wire[3..3 + tx.len()], tx);
        assert_eq!(wire.last(), Some(&10));
        let packets = m
            .packets
            .iter()
            .map(|p| (p.tx, p.rx, p.words, p.burst))
            .collect::<Vec<_>>();
        assert_eq!(
            packets,
            [
                (true, false, 0, 4),
                (true, false, 0, 1),
                (true, true, 96, 4),
                (false, true, 96, 4),
                (true, true, 65, 1)
            ]
        );
    });
    finish(&s, c, tokens);
}
#[test]
fn swapped_dma() {
    let s = world();
    let (mut c, tokens) = start(&s, 97);
    for word in [Word::Be16, Word::Le16, Word::Be32, Word::Le32] {
        let src = [0x12, 0x34, 0x56, 0x78].repeat(50);
        let mut dst = [0; 200];
        s.run(c.transfer_words(&s, SPI, word, &mut [Transfer::Duplex(&src, &mut dst)]))
            .unwrap();
        assert_eq!(dst[..], src);
        let mut expected = src.clone();
        if matches!(word, Word::Le16 | Word::Le32) {
            for chunk in expected.chunks_exact_mut(word.bytes()) {
                chunk.reverse();
            }
        }
        s.with_device(|m, _| {
            assert_eq!(m.port.spi.messages.last().unwrap().1, expected);
            assert_eq!(m.packets.last().unwrap().width as usize, word.bytes());
        });
    }
    finish(&s, c, tokens);
}
#[test]
fn failed_transfer_recovers() {
    let s = world();
    let (mut c, tokens) = start(&s, 128);
    for fault in [Fault::Stall, Fault::Overrun, Fault::Trailing] {
        s.with_device(|m, _| m.inject(fault));
        let e = s
            .run_within(ms(120), SPI.write(&mut c, &s, &[1; 100]))
            .unwrap()
            .unwrap_err();
        match fault {
            Fault::Stall => assert!(matches!(
                e,
                Error::Timeout {
                    waiting_for: Wait::Dma,
                    ..
                }
            )),
            Fault::Overrun => assert_eq!(e, exynos_usi::Fault::Fifo(32).into()),
            Fault::Trailing => assert!(matches!(
                e,
                Error::Timeout {
                    waiting_for: Wait::TxDone,
                    ..
                }
            )),
        }
        assert!(!c.active());
        assert_eq!(c.state(), State::Running);
        assert!(s.with_device(|m, _| m.port.spi.active().is_none()));
        s.run(SPI.write(&mut c, &s, &[2; 100])).unwrap();
    }
    finish(&s, c, tokens);
}
#[test]
fn changed_request_is_validated_first() {
    let s = world();
    let (mut c, tokens) = start(&s, 128);
    let mut read = [0; 65];
    assert_eq!(
        s.run(c.transfer_words(
            &s,
            SPI,
            Word::Be16,
            &mut [Transfer::Write(&[0; 100]), Transfer::Read(&mut read, 0)]
        )),
        Err(Invalid::Length.into())
    );
    assert!(s.with_device(|m, _| m.port.spi.messages.is_empty()));
    c.set_cs(&s, SPI, true).unwrap();
    assert_eq!(
        s.run(SPI.write(&mut c, &s, &[1; 100])),
        Err(Invalid::State.into())
    );
    c.set_cs(&s, SPI, false).unwrap();
    s.run(SPI.write(&mut c, &s, &[1; 64])).unwrap();
    assert!(s.with_device(|m, _| m.packets.is_empty()));
    finish(&s, c, tokens);
}
#[test]
fn cancel_submission() {
    for elapsed in [3, 5, 12] {
        let s = world();
        let (mut c, tokens) = start(&s, 128);
        s.with_device(|m, _| m.inject(Fault::Stall));
        let mut dst = [7; 96];
        assert!(
            s.run_within(us(elapsed), SPI.read(&mut c, &s, &mut dst, 255))
                .is_none()
        );
        assert!(c.active());
        assert_eq!(c.state(), State::Busy);
        assert_eq!(dst, [7; 96]);
        assert_eq!(s.run(c.start(&s)), Err(Invalid::State.into()));
        finish(&s, c, tokens);
    }
}
proptest::proptest! {
    #[test]
    fn packet_bounds(index in 0..=4usize,remaining:usize,capacity:usize){
        let word=[Word::Byte,Word::Be16,Word::Le16,Word::Be32,Word::Le32][index];
        let n=remaining.min(capacity/word.bytes()).min(65535);
        match wire::packet(word,remaining,capacity){
            None=>proptest::prop_assert_eq!(n,0),
            Some(p)=>{
                proptest::prop_assert_eq!(p.bytes as usize,n*word.bytes());
                proptest::prop_assert_eq!(p.words as usize,n);
                proptest::prop_assert_eq!(p.burst,if n*word.bytes()<=64{0}else if n.is_multiple_of(4){4}else{1});
            }
        }
    }
}

#[test]
fn retained_after_failed_stop() {
    let s = world();
    let (mut c, tokens) = start(&s, 128);
    s.with_device(|m, _| m.inject(Fault::Stall));
    let mut buf = [0xcc; 90];
    assert!(
        s.run_within(us(12), SPI.read(&mut c, &s, &mut buf, 255))
            .is_none()
    );
    s.with_device(|m, _| m.dma.inject(pl330_model::Fault::KillStuck));
    assert!(s.run(c.stop(&s)).is_err());
    assert!(c.active());
    assert_eq!(c.state(), State::Failed);
    assert_eq!(buf, [0xcc; 90]);
    s.with_device(|m, _| m.dma.clear_faults());
    s.run(c.stop(&s)).unwrap();
    s.run(c.start(&s)).unwrap();
    s.run(SPI.read(&mut c, &s, &mut buf, 255)).unwrap();
    assert_eq!(buf, [255; 90]);
    finish(&s, c, tokens);
}
fn measure(name: &str, f: impl Future + Send) {
    hw::testing::assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn send_and_mapping() {
    use hw::{NopHal, dma::HostDma, testing::ZeroMmio};
    let build = |addr, rx| {
        let payloads = Payloads {
            tx: HostDma::new([0; 128], BusAddr(0x1000)),
            rx: HostDma::new([0; 128], BusAddr(addr)),
        };
        let bank = dma_model::Bank::<2>::default();
        DmaController::new(
            Controller::new(ZeroMmio, SPI_CONFIG).unwrap(),
            bank,
            &NopHal,
            payloads,
            DmaConfig::new(LINES.base, 0, rx),
        )
    };
    for (addr, rx) in [
        (0x1004, 1),
        (0x2001, 1),
        (LINES.base.0, 1),
        (0x2000, 0),
        (u64::MAX - 31, 1),
    ] {
        assert!(matches!(
            build(addr, rx),
            Err(Error::Invalid(Invalid::Mapping))
        ));
    }
    let mut c = build(0x2000, 1).unwrap();
    measure("dma_start", c.start(&NopHal));
    measure(
        "dma_word",
        c.transfer_words(&NopHal, SPI, Word::Be32, &mut [Transfer::Write(&[0; 96])]),
    );
    measure("dma_stop", c.stop(&NopHal));

    // The PL330 generates a bounded program for each packet. Include that
    // provider in the Send and placement check as well as the small bank.
    let regs = hw::testing::PresetMmio(&[
        (0xfe0, 0x30),
        (0xfe4, 0x13),
        (0xfe8, 4),
        (0xff0, 0x0d),
        (0xff4, 0xf0),
        (0xff8, 5),
        (0xffc, 0xb1),
        (0xe00, 1 | (1 << 4) | (7 << 12) | (1 << 17)),
        (0xe14, 3 | (127 << 20)),
    ]);
    let code = HostDma::new([0; 1024], BusAddr(0x5000));
    let mut engine = pl330::Controller::new(regs, None, code, pl330::Config::new(512)).unwrap();
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    s.run(engine.start(&NopHal)).unwrap();
    let tx = engine.allocate(Some(LINES.tx)).unwrap();
    let rx = engine.allocate(Some(LINES.rx)).unwrap();
    let (buffers, _, port) = c.into_buffers();
    let mut port = DmaController::new(
        port,
        engine,
        &NopHal,
        buffers,
        DmaConfig::new(BusAddr(0x6000), tx, rx),
    )
    .unwrap();
    measure(
        "pl330_word",
        port.transfer_words(&NopHal, SPI, Word::Be32, &mut [Transfer::Write(&[0; 96])]),
    );
    measure("pl330_stop", port.stop(&NopHal));
}

use exynos_usi::regs as usi;
use hw::{Kind, Mmio, regmap::RegInfo};
use pl330::regs as engine;
use probe::{Faulty, Removal, audit};
const ROWS: usize = engine::PL330.len() + 1 + usi::SPI.len() + usi::USI.len();
static MAP: [RegInfo; ROWS] = {
    let mut out = [engine::EXTENSION[0]; ROWS];
    let mut i = 0;
    while i < engine::PL330.len() {
        out[i] = engine::PL330[i];
        i += 1;
    }
    out[i].offset = pl330_model::INSTRUCTION;
    out[i] = out[i].array(17, 4);
    i += 1;
    let mut m = 0;
    while m < 2 {
        let map = if m == 0 { usi::SPI } else { usi::USI };
        let mut j = 0;
        while j < map.len() {
            out[i] = map[j];
            out[i].offset += link::SPI;
            i += 1;
            j += 1;
        }
        m += 1;
    }
    out
};
async fn exercise(s: &World, mmio: &impl Mmio) -> Result<(), Kind> {
    let (core, ext) = windows(mmio);
    let mut engine = pl330::Controller::new(core, Some(ext), s.alloc(1024, 64), config())
        .map_err(|e| e.kind())?;
    engine.start(s).await.map_err(|e| e.kind())?;
    let tx = engine.allocate(Some(LINES.tx)).map_err(|e| e.kind())?;
    let rx = engine.allocate(Some(LINES.rx)).map_err(|e| e.kind())?;
    let port = Controller::new(mmio.window(link::SPI), fast(SPI_CONFIG)).unwrap();
    let mut c = DmaController::new(
        port,
        &mut engine,
        s,
        data(s, 80),
        DmaConfig::new(LINES.base, tx, rx),
    )
    .unwrap();
    c.start(s).await.map_err(|e| e.kind())?;
    let mut dst = [0; 80];
    let mut ops = [
        Transfer::Write(&[1, 2, 3, 4]),
        Transfer::Duplex(&[0xa7; 80], &mut dst),
    ];
    c.transfer_words(s, SPI, Word::Be32, &mut ops)
        .await
        .map_err(|e| e.kind())?;
    assert_eq!(dst, [0xa7; 80]);
    c.stop(s).await.map_err(|e| e.kind())?;
    let (_buffers, engine, _port) = c.into_buffers();
    engine.stop(s).await.map_err(|e| e.kind())
}
fn audit_run(removal: &Removal) -> (World, Result<(), Kind>) {
    let s = world();
    let m = Faulty::new(s.mmio(), removal);
    let r = s.run_within(ms(100), exercise(&s, &m)).expect("bounded");
    (s, r)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = audit_run(&plan);
    r.unwrap();
    let trace = s.records();
    let fences = audit::fences(&trace, &MAP).collect::<Vec<_>>();
    let sync = audit::sync(&trace, &MAP).collect::<Vec<_>>();
    assert!(fences.is_empty(), "{fences:?}");
    assert!(sync.is_empty(), "{sync:?}");
    assert!(plan.accesses() > 40);
    println!("DMA audit {} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match audit_run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "index {k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "index {k}"),
        }
    }
}
