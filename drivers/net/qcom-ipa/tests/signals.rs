//! Control-channel fault injection, real SMP2P and AP-authenticated firmware.
mod common;
use common::stop;
use hw::{DmaBuffer, Kind, Window, time::ms};
use mdt::Segment;
use probe::{Faulty, Removal, audit};
use qcom_gsi::{self as gsi, Slot};
use qcom_ipa::{
    Buffer, Controller, Fault, Invalid,
    modem::signals::{Clock, Events, Lines},
    uc,
};
use qcom_ipa_model::{GSI, Model, SRAM, fixture as f, modem::Signals};
use qcom_ipcc::{Config as Protocol, Controller as Ipcc, Route, regs::IPCC};
use qcom_pas as pas;
use qcom_pas_model::{Firmware, Model as Monitor, Power};
use qcom_qrtr_model::fixture::kind;
use qcom_smem::{Config as MemoryConfig, Controller as Smem, Target};
use qcom_smp2p::{Config as Pair, Controller as Endpoint, Edges, Entry, Name};
use qcom_smp2p_model::{Model as Transport, Peer, firmware};
use scm::service::Pas;
use sim::{DMA_BASE, Sim};
const SIGNALS: Lines = Lines {
    query: 4,
    ready: 8,
    enabled: 1,
    valid: 32,
};
#[test]
fn validate_masks_and_retain_edges_through_partial_replies() {
    let s = f::system(&f::pipes());
    for bad in [
        Lines {
            query: 0,
            ..SIGNALS
        },
        Lines {
            ready: 4,
            ..SIGNALS
        },
        Lines {
            valid: 1,
            ..SIGNALS
        },
        Lines {
            enabled: 34,
            ..SIGNALS
        },
    ] {
        assert!(Clock::new(bad).is_err());
    }
    for at in 1..=2 {
        let mut c = Clock::new(SIGNALS).unwrap();
        let mut port = Signals {
            edges: 0x8c,
            local: 0x80,
            fail_at: Some(at),
            ..Signals::default()
        };
        assert_eq!(
            s.run(c.poll(&s, &mut port, true)),
            Err(Fault::Transport.into())
        );
        assert!(c.held());
        assert_eq!(c.published(), None);
        assert_eq!(port.local & 32, 0);
        assert_eq!(
            s.run(c.poll(&s, &mut port, false)),
            Ok(Events {
                query: true,
                ready: true,
                other: 0x80
            })
        );
        assert_eq!(c.published(), Some(true));
        assert_eq!(port.local, 0xa1);
        assert_eq!(port.writes[port.writes.len() - 2..], [(1, 1), (32, 32)]);
        let before = port.writes.len();
        c.notify(&s, &mut port, false).unwrap();
        assert_eq!(port.writes.len(), before);
        port.fail_at = Some(before + at);
        c.latch(0x44);
        assert_eq!(c.reset(&s, &mut port), Err(Fault::Transport.into()));
        assert_eq!(c.notify(&s, &mut port, true), Err(Invalid::Busy.into()));
        assert!(c.held());
        assert_eq!(c.reset(&s, &mut port), Ok(0x40));
        assert!(!c.held());
        assert_eq!(port.local, 0x80);
        assert_eq!(port.writes[before], (32, 0));
        c.notify(&s, &mut port, false).unwrap();
        assert_eq!(port.local, 0xa0);
        assert_eq!(c.published(), Some(false));
    }
}
fn signaling(removal: &Removal) -> (Sim<Transport>, Result<(), Kind>) {
    let s = Sim::new(Transport::default(), DMA_BASE);
    let map = Faulty::new(s.mmio(), removal);
    let r = s
        .run_within(ms(1000), async {
            let mut memory = Smem::new(&map, s.alloc(16384, 4096), MemoryConfig::APPS).unwrap();
            s.with_bus(|b| firmware::partitioned(b.region_mut(DMA_BASE), &[2], 512));
            memory.start(&s).await.map_err(kind)?;
            let route = Route::new(3, 2);
            let mut ipc = Ipcc::new(&map, Protocol::MPROC).unwrap();
            ipc.start(&s).map_err(kind)?;
            ipc.enable(route, true).map_err(kind)?;
            let mut endpoint =
                Endpoint::new(ipc.doorbell(route).unwrap(), Pair::new(0, 2, 40, 41)).unwrap();
            let watch = SIGNALS.mask() | 128;
            let input = endpoint
                .watch(
                    Name::new(b"status").unwrap(),
                    Edges {
                        rising: watch,
                        falling: 0,
                        enabled: watch,
                    },
                )
                .unwrap();
            endpoint
                .start(&s, &mut memory, &[Entry::new(b"control", 0x10).unwrap()])
                .await
                .map_err(kind)?;
            let remote = memory
                .ensure(&s, Target::Remote(2), 40, 340)
                .await
                .map_err(kind)?;
            let mut peer = Peer::new(remote, 2, 0);
            peer.set("status", watch);
            s.with_device(|model, cx| {
                peer.publish(cx.bus());
                model.raise(route);
            });
            assert_eq!(
                ipc.irq_handle().unwrap().take_irq().map_err(kind)?,
                Some(route)
            );
            let output = endpoint.items().0.unwrap();
            let mut port = endpoint.port(&mut memory, input, 0).unwrap();
            let mut c = Clock::new(SIGNALS).unwrap();
            let e = c.poll(&s, &mut port, true).await.map_err(kind)?;
            assert_eq!(
                e,
                Events {
                    query: true,
                    ready: true,
                    other: 128
                }
            );
            assert_eq!(s.with_bus(|b| Peer::output(b, output, 0)), 0x31);
            assert_eq!(c.reset(&s, &mut port).map_err(kind)?, 0);
            assert_eq!(s.with_bus(|b| Peer::output(b, output, 0)), 0x10);
            endpoint.stop(&s, memory.memory().unwrap()).map_err(kind)?;
            ipc.stop(&s).map_err(kind)?;
            Ok(())
        })
        .expect("SMP2P hung");
    (s, r)
}
#[test]
fn power_and_ready_over_smp2p_smem_and_ipcc() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = signaling(&plan);
    r.unwrap();
    let records = s.records();
    assert_eq!(audit::fences(&records, IPCC).count(), 0);
    assert_eq!(audit::sync(&records, IPCC).count(), 0);
    assert!(plan.accesses() > 20);
    println!("IPA SMP2P {} accesses", plan.accesses());
    for i in 0..=plan.accesses() {
        let fault = Removal::after(i);
        match signaling(&fault).1 {
            Ok(()) => assert_eq!(fault.lost_reads(), 0, "at {i}"),
            Err(e) => assert_eq!(e, Kind::Gone, "at {i}"),
        }
    }
}
#[test]
fn firmware_authentication_precedes_engine_and_microcontroller_handoff() {
    let pipes = f::pipes();
    let s = Sim::new(Model::new(&pipes), DMA_BASE);
    let mut c = Controller::new(s.mmio(), Window::new(s.mmio(), SRAM), f::config(&pipes)).unwrap();
    let mut g = gsi::Controller::new(Window::new(s.mmio(), GSI), gsi::Config::LINUX);
    c.configure(&s).unwrap();
    assert!(!c.uc_ready());
    let mut bytes = [0; qcom_ipa::modem::INIT_BYTES];
    let cold = c.modem(3, None).unwrap().write(&mut bytes, 1).unwrap();
    assert_eq!(
        qmi::Message::parse(&bytes[..cold]).unwrap().get(0x18),
        Ok(None)
    );
    let cfg = pas::Config::firmware(Pas(77));
    let mem = pas::Buffers {
        image: s.alloc(4096, 4096),
        metadata: s.alloc(4096, 4096),
        assignment: None,
        extra: &mut [],
    };
    let fw = Firmware::new(0, true, b"simulated", 60);
    let mut slots = [Segment::EMPTY];
    let plan = fw.plan(mem.image.bus_addr().0, &mut slots);
    let mut loader = pas::Controller::new(mem, cfg).unwrap();
    let mut ports = pas::Ports {
        secure: &mut Monitor::new(&s, cfg.pas, plan),
        power: &mut Power::default(),
        sideband: &mut pas::Signals::default(),
    };
    assert!(s.run(loader.supported(ports.secure, &s)).unwrap());
    s.run(loader.boot(&mut ports, &s, plan)).unwrap();
    assert_eq!(loader.state(), pas::State::Running);
    s.with_device(|m, _| m.boot(uc::VERSION));
    s.run(g.handoff(&s)).unwrap();
    s.run(c.wait_uc(&s)).unwrap();
    c.handoff(&s, &g).unwrap();
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let warm = c.modem(3, None).unwrap().write(&mut bytes, 2).unwrap();
    assert_eq!(warm, cold + 4);
    assert_eq!(
        qmi::Message::parse(&bytes[..warm])
            .unwrap()
            .optional_u8(0x18),
        Ok(Some(1))
    );
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
    s.run(loader.shutdown(&mut ports, &s, pas::Stop::Immediate))
        .unwrap();
    let image = loader.into_buffers().ok().unwrap().image;
    assert_eq!(image.read_u32_le(0), u32::from_le_bytes(*b"simu"));
}
