//! Program split root-port banks independently from conventional MSI.
mod common;
use common::{config, deliver, up, up_with, world};
use cpif::{Flags, pktproc::End};
use exynos_pcie::{Aperture, Config, Controller, Msi, Port};
use exynos_pcie_model::{ModelConfig, PortModel, resources, windows};
use exynos_pktproc::{Error, Invalid};
use exynos_pktproc_model::Model;
use hw::{BusAddr, MsiMsg, time::us};
use sim::{DMA_BASE, Sim};

const WORDS: [MsiMsg; 2] = [
    MsiMsg {
        address: 4096,
        data: 7,
    },
    MsiMsg {
        address: 4096,
        data: 15,
    },
];

#[test]
fn independent_root_banks_per_queue() {
    let root = Sim::new(
        PortModel::new(ModelConfig {
            port: Port::Dual,
            separate: true,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let cfg = Config {
        msi: Some(Msi {
            address: BusAddr(0x9_0020_0000),
            banks: 5,
            separate: true,
            address64: true,
        }),
        ..Config::new(
            Port::Dual,
            Aperture {
                base: 0x2_0010_0000,
                size: 65536,
            },
            &[],
            us(25),
        )
    };
    let mut host = Controller::new(windows(root.mmio()), cfg).unwrap();
    root.run(host.start(&root, &mut resources(&root))).unwrap();
    let lines = host.irq_handle();
    let ordinary = host.allocate_msi(0, 4).unwrap();
    host.mask_msi(&ordinary, 0).unwrap();
    let queue = [1, 2, 3, 4].map(|i| host.reserve_msi(32 * i, 1).unwrap());
    let words = queue.each_ref().map(|r| r.message(0).unwrap());
    for r in &queue {
        host.mask_msi(r, 0).unwrap();
    }
    let mut params = config();
    params.rx.as_mut().unwrap().queues = 4;
    let (s, mut worker) = up_with(params, End::Host(4.try_into().unwrap()));
    let route = worker.irq_handle(&words).unwrap();
    assert_eq!(route.shared(Flags::SEND_RAW), None);
    let control = ordinary.message(1).unwrap();
    assert_eq!(route.take_irq(control), None);
    deliver(&s, 0, b"first");
    deliver(&s, 3, b"second");
    assert_eq!(s.asserted_vectors(), [0, 3]);
    root.with_device(|m, _| {
        for msg in [control, words[0], words[3]] {
            assert!(m.message(msg));
        }
    });
    assert_eq!(root.asserted_vectors(), [1, 2, 5]);
    for i in [3usize, 0] {
        let msg = words[i];
        let pending = lines.take_bank(i as u8 + 1).unwrap();
        assert_eq!(pending.vectors().collect::<Vec<_>>(), [msg.data as u8]);
        host.mask_msi(&queue[i], 1).unwrap();
        s.with_device(|m, _| m.ack(i as u8));
        let irq = route.take_irq(msg).unwrap();
        assert_eq!(irq.queues(), 1 << i);
        assert_eq!(worker.on_irq(&s, irq), Ok(1 << i));
        assert!(worker.discard(&s, i as u8).unwrap());
        assert_eq!(worker.on_irq(&s, irq), Ok(0));
        // A cursor moves between the last poll and unmask.
        deliver(&s, i as u8, b"raced");
        host.mask_msi(&queue[i], 0).unwrap();
        assert_eq!(worker.on_irq(&s, irq), Ok(1 << i));
        assert!(worker.discard(&s, i as u8).unwrap());
        s.with_device(|m, _| m.ack(i as u8));
    }
    assert!(!s.irq_asserted());
    assert_eq!(root.asserted_vectors(), [1]);
    assert!(lines.take_bank(0).unwrap().contains(ordinary.first() + 1));
    worker.stop(&s);
    for r in queue {
        host.release_msi(r).unwrap();
    }
    host.release_msi(ordinary).unwrap();
    root.run(host.stop(&root, &mut resources(&root))).unwrap();
}

#[test]
fn armed_and_stale_events() {
    let (s, mut c) = world(config(), End::Host(4.try_into().unwrap()));
    assert_eq!(c.irq_handle(&WORDS), Err(Invalid::State.into()));
    c.prepare(&s).unwrap();
    c.arm(&s).unwrap();
    let route = c.irq_handle(&WORDS).unwrap();
    let irq = route.take_irq(WORDS[0]).unwrap();
    assert_eq!(c.on_irq(&s, irq), Err(Invalid::State.into()));
    s.with_device(Model::negotiate).unwrap();
    deliver(&s, 0, b"during startup");
    c.start(&s).unwrap();
    assert_eq!(c.on_irq(&s, irq), Ok(1));
    c.stop(&s);
    assert_eq!(c.on_irq(&s, irq), Err(Invalid::State.into()));
    c.prepare(&s).unwrap();
    s.with_device(Model::negotiate).unwrap();
    c.start(&s).unwrap();
    deliver(&s, 1, b"new generation");
    assert_eq!(c.on_irq(&s, irq), Err(Invalid::State.into()));
    let live = c.irq_handle(&WORDS).unwrap().take_irq(WORDS[1]).unwrap();
    assert_eq!(c.on_irq(&s, live), Ok(2));
}

#[test]
fn reject_ambiguous_or_partial_routes() {
    let (_, c) = up();
    for words in [
        &[][..],
        &WORDS[..1],
        &[WORDS[0]; 2],
        &[
            MsiMsg {
                address: 1,
                ..WORDS[0]
            },
            WORDS[1],
        ],
    ] {
        assert_eq!(c.irq_handle(words), Err(Error::Invalid(Invalid::Route)));
    }
    let route = c.irq_handle(&WORDS).unwrap();
    assert_eq!(
        route.take_irq(MsiMsg {
            address: 8192,
            ..WORDS[0]
        }),
        None
    );
}

#[test]
fn shared_send_raw_leaves_legacy_lane_to_cpif() {
    let mut params = config();
    params.rx.as_mut().unwrap().exclusive = false;
    let (s, mut c) = up_with(params, End::Host(4.try_into().unwrap()));
    assert_eq!(c.irq_handle(&WORDS), Err(Invalid::Route.into()));
    let route = c.irq_handle(&[]).unwrap();
    assert_eq!(route.take_irq(WORDS[1]), None);
    assert_eq!(route.shared(Flags::NONE), None);
    let irq = route.shared(Flags::SEND_RAW).unwrap();
    assert_eq!(irq.queues(), 3);
    assert_eq!(c.on_irq(&s, irq), Ok(0));
    deliver(&s, 1, b"raw");
    assert_eq!(s.asserted_vectors(), [0]);
    assert_eq!(c.on_irq(&s, irq), Ok(2));
    deliver(&s, 0, b"batch");
    assert_eq!(c.on_irq(&s, irq), Ok(3));
}
