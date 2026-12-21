//! A GPIO-selected SPI client and a native client on one USI.
mod common;
use common::{SPI, fast, up, world};
use exynos_usi::{Controller, State, regs};
use exynos_usi_model::{Fault, SPI_CONFIG, link::fixture};
use hw::{
    Kind,
    time::{ms, us},
};
use probe::{Faulty, Removal, audit};
use spi::{
    Client, Mode, Transfer, Word, Words,
    external::{Config, Select},
};
use spi_model::{Loopback, TargetBus};

const OTHER: Client = Client {
    cs: 3,
    mode: Mode::Mode3,
    ..SPI
};
const CS: Config = Config {
    cs: OTHER.cs,
    setup: us(9),
    hold: us(3),
};
fn targets() -> TargetBus {
    TargetBus::default()
        .with(SPI.cs, Loopback)
        .with(OTHER.cs, Loopback)
}
fn run(plan: &Removal) -> Result<(), Kind> {
    let s = world(SPI_CONFIG);
    s.with_device(|m, _| {
        m.spi = targets();
        m.external_cs(OTHER.cs);
    });
    let mut c =
        Controller::new(Faulty::new(s.mmio(), plan), fast(SPI_CONFIG)).map_err(|e| e.kind())?;
    let result = s
        .run_within(ms(10), async {
            c.start(&s).await.map_err(|e| e.kind())?;
            SPI.write(&mut c, &s, &[0x55]).await.map_err(|e| e.kind())?;
            let mut secondary = c.secondary(OTHER.cs).map_err(|e| e.kind())?;
            let mut sel = Select::new(CS);
            let mut edges = vec![];
            let mut port = sel.port(&mut secondary, |on| {
                edges.push((on, s.now(), s.with_device(|m, _| m.spi.active())));
                Ok::<(), Kind>(())
            });
            let tx = [0x54; 128];
            let mut rx = [0; 128];
            port.transfer_words(&s, OTHER, Word::Be16, &mut [Transfer::Duplex(&tx, &mut rx)])
                .await?;
            assert_eq!(rx, tx);
            assert_eq!(edges.len(), 2);
            assert!(edges[0].0 && !edges[1].0);
            assert_eq!((edges[0].2, edges[1].2), (None, None));
            assert_eq!(edges[1].1 - edges[0].1, CS.setup + CS.hold);
            SPI.write(&mut c, &s, &[0xaa]).await.map_err(|e| e.kind())?;
            spi::Select::set_cs(&mut c, &s, SPI, false).map_err(|e| e.kind())?;
            s.with_device(|m, _| {
                assert_eq!(
                    m.spi.messages,
                    [
                        (SPI.cs, vec![0x55]),
                        (OTHER.cs, tx.to_vec()),
                        (SPI.cs, vec![0xaa])
                    ]
                );
                assert_eq!(m.selection(), 1);
            });
            c.stop(&s);
            Ok(())
        })
        .expect("bounded transfer");
    let records = s.records();
    assert_eq!(audit::fences(&records, regs::SPI).count(), 0);
    assert_eq!(audit::sync(&records, regs::SPI).count(), 0);
    if result.is_ok() && plan.lost_reads() == 0 {
        let writes = probe::query::writes(&s.trace(), regs::S3C64XX_SPI_SLAVE_SEL.offset)
            .map(|(_, v)| v)
            .collect::<Vec<_>>();
        assert_eq!(&writes[..7], &[1, 0, 1, 0x23, 1, 0, 1]);
    }
    result
}

#[test]
fn external_removal() {
    let clean = Removal::after(u64::MAX);
    run(&clean).unwrap();
    println!("external SPI {} accesses", clean.accesses());
    for i in 0..=clean.accesses() {
        let plan = Removal::after(i);
        let result = run(&plan);
        if plan.lost_reads() != 0 {
            assert_eq!(result, Err(Kind::Gone), "i={i}");
        } else {
            result.unwrap();
        }
    }
}

#[test]
fn rejected_settings_and_failed_transfer_keep_port_reusable() {
    let (s, mut c) = up(SPI_CONFIG);
    s.with_device(|m, _| {
        m.spi = targets();
        m.external_cs(OTHER.cs);
    });
    assert!(c.secondary(SPI.cs).is_err());
    let mut sel = Select::new(CS);
    let mut seq = vec![];
    let mut secondary = c.secondary(OTHER.cs).unwrap();
    let mut port = sel.port(&mut secondary, |on| {
        seq.push(on);
        Ok::<(), Kind>(())
    });
    assert_eq!(
        s.run(SPI.write(&mut port, &s, &[1])),
        Err(Kind::Unsupported)
    );
    let slow = Client { max_hz: 1, ..OTHER };
    assert_eq!(s.run(slow.write(&mut port, &s, &[1])), Err(Kind::Invalid));
    s.with_device(|m, _| m.inject(Fault::Overrun));
    assert_eq!(s.run(OTHER.write(&mut port, &s, &[2])), Err(Kind::Device));
    assert_eq!(seq, [true, false]);
    assert_eq!(c.state(), State::Running);
    s.run(SPI.write(&mut c, &s, &[3])).unwrap();
    c.stop(&s);
    assert!(c.secondary(OTHER.cs).is_err());
}

#[test]
fn dma_routing_and_cancel() {
    let s = fixture::world(SPI_CONFIG, targets());
    s.with_device(|m, _| m.port.external_cs(OTHER.cs));
    let (mut c, tokens) = fixture::start(&s, fast(SPI_CONFIG), 128);
    let mut sel = Select::new(CS);
    let mut edges = vec![];
    let tx = [0x36; 288];
    let mut rx = [0; 288];
    let mut secondary = c.secondary(OTHER.cs).unwrap();
    let mut port = sel.port(&mut secondary, |on| {
        edges.push(on);
        Ok::<(), Kind>(())
    });
    s.run(port.transfer_words(&s, OTHER, Word::Be32, &mut [Transfer::Duplex(&tx, &mut rx)]))
        .unwrap();
    assert_eq!(tx, rx);
    assert_eq!(edges, [true, false]);
    s.run(SPI.write(&mut c, &s, &[0xfe])).unwrap();
    s.with_device(|m, _| {
        assert_eq!(
            m.port.spi.messages,
            [(OTHER.cs, tx.to_vec()), (SPI.cs, vec![0xfe])]
        );
        assert!(m.packets.len() >= 2);
        assert_eq!(m.port.selection(), 1);
        m.port.inject(Fault::Stall);
    });
    let mut secondary = c.secondary(OTHER.cs).unwrap();
    let mut port = sel.port(&mut secondary, |on| {
        edges.push(on);
        Ok::<(), Kind>(())
    });
    assert_eq!(s.run_within(us(15), OTHER.write(&mut port, &s, &[1])), None);
    assert_eq!(c.state(), State::Busy);
    assert_eq!(s.with_device(|m, _| m.port.selection()), 0x23);
    assert_eq!(sel.state(), spi::external::State::Busy);
    s.run(c.stop(&s)).unwrap();
    s.run(sel.release(&s, |on| {
        edges.push(on);
        Ok::<(), Kind>(())
    }))
    .unwrap();
    assert_eq!(edges, [true, false, true, false]);
    assert_eq!(s.with_device(|m, _| m.port.selection()), 1);
    s.run(c.start(&s)).unwrap();
    s.run(SPI.write(&mut c, &s, &[9])).unwrap();
    fixture::finish(&s, c, tokens);
}
