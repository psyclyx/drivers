//! Protected MFC firmware, DMA sessions, power gating and failures.
mod common;
use exynos_mfc::{
    Buffers, Command, Config, Controller, Error, Fault, Features, Format, Instance, Invalid, Pixel,
    Request, Result, Setup, State, Storage, Unsupported, Wait, regs as r,
    security::{Core, Security},
    wire,
};
use exynos_mfc_model::{Fault as Injection, MONITOR, MfcModel, ModelConfig};
use hw::{
    BusAddr, DmaBuffer, Mmio, Segment, Window,
    time::{ms, us},
};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use smccc::{
    Monitor,
    exynos::media::{Error as ProtectionError, State as Ownership},
};
use smccc_model::{Conduit, media::Fault as Refusal};
use video::{Arena, Codec, Port, Protected, Session, Span, Tag};

#[path = "security/audit.rs"]
mod audit;
#[path = "security/trusty.rs"]
mod trusty;

type World = Sim<MfcModel>;
type Map = SimDma<MfcModel>;
type Driver = Controller<'static, SimMmio<MfcModel>, Protected<Map>, 1, 4>;
const IMAGE: u32 = 0x6000_0000;
const SECURITY: Security = Security {
    core: Core::First,
    firmware_iova: IMAGE,
};

fn cfg() -> Config<'static> {
    let mut cfg = Config::new(
        Features::MEM_CLEAR | Features::WAIT_READY | Features::METADATA | Features::NAL_QUEUE,
    );
    cfg.timeouts = common::fast();
    cfg
}

fn world() -> World {
    Sim::new(
        MfcModel::new(ModelConfig {
            security: Some(exynos_mfc_model::Security {
                engine: 0,
                firmware: IMAGE,
                metadata: true,
            }),
            ..ModelConfig::default()
        }),
        DMA_BASE,
    )
}

fn monitor(s: &World) -> impl Monitor<Error = hw::Kind> + use<'_> {
    Conduit::new(s, Window::new(s.mmio(), MONITOR))
}

fn allocate(s: &World, address: u32, bytes: u32) -> Protected<Map> {
    let d = s.alloc(bytes as usize, 4096);
    let area = Arena::new(Segment::new(BusAddr(u64::from(address)), bytes)).unwrap();
    s.with_device(|m, _| m.map_iova(area, Segment::new(d.bus_addr(), bytes)));
    Protected::new(d, area)
}

fn buffers(s: &World) -> Buffers<Protected<Map>> {
    Buffers::direct(
        allocate(s, IMAGE, wire::FIRMWARE_BYTES),
        allocate(s, IMAGE + wire::FIRMWARE_BYTES, wire::SYSTEM_BYTES),
    )
}

fn fixture() -> (World, Driver) {
    let s = world();
    let driver = Controller::new_protected(s.mmio(), buffers(&s), cfg(), SECURITY).unwrap();
    (s, driver)
}

fn fault(s: &World, fault: Injection) {
    s.with_device(|m, _| m.inject(fault));
}

fn assert_held(c: &Driver, active: bool) {
    let status = c.protection().unwrap();
    assert_eq!(status.engine, Ownership::Held);
    assert_eq!(status.firmware, Ownership::Held);
    assert_eq!(status.active, active);
    assert!(!status.released());
}

#[test]
fn secure_image_then_ip_survive_suspend_and_full_stop() {
    let (s, mut c) = fixture();
    let mut t = monitor(&s);
    s.run(c.start_protected(&s, &mut t)).unwrap();
    assert_held(&c, true);
    assert!(matches!(
        s.run(c.start_queue(&s)),
        Err(Error::Unsupported(Unsupported::Direct))
    ));
    let mut c = c.into_protected_buffers().err().unwrap();
    s.run(c.suspend_protected(&s, &mut t)).unwrap();
    assert_eq!(c.state(), State::Sleeping);
    let asleep = c.protection().unwrap();
    assert_eq!(asleep.firmware, Ownership::Held);
    assert_eq!(asleep.engine, Ownership::Free);
    assert!(!asleep.active);
    s.run(c.resume_protected(&s, &mut t)).unwrap();
    assert_held(&c, true);
    s.run(c.stop_protected(&s, &mut t)).unwrap();
    assert!(c.protection().unwrap().released());
    s.run(c.stop_protected(&s, &mut t)).unwrap();
    let returned = c.into_protected_buffers().ok().unwrap();
    assert!(returned.buffers.queue.is_none());
    s.with_device(|m, _| {
        assert_eq!(m.failure(), None);
        assert_eq!(
            m.commands(),
            [
                Command::SysInit,
                Command::Sleep,
                Command::Wakeup,
                Command::FlushCache
            ]
        );
        assert_eq!(
            m.monitor().calls(),
            [
                [0x8200_2112, u64::from(IMAGE), 0, 0, 0, 0, 0, 0],
                [0x8200_2010, 0, 0, 1, 0, 0, 0, 0],
                [0x8200_2010, 0, 0, 0, 0, 0, 0, 0],
                [0x8200_2010, 0, 0, 1, 0, 0, 0, 0],
                [0x8200_2010, 0, 0, 0, 0, 0, 0, 0],
                [0x8200_2113, u64::from(IMAGE), 0, 0, 0, 0, 0, 0],
            ]
        );
        assert!(!m.monitor().engine() && !m.monitor().firmware());
        assert_eq!(m.image(), Some(0));
    });
}

#[test]
fn reject_wrong_base_policy_or_context_clearing_before_mmio() {
    for i in 0..3 {
        let s = world();
        let mut cfg = cfg();
        let mut security = SECURITY;
        if i == 0 {
            security.firmware_iova += 4096;
        }
        if i == 1 {
            cfg.nonsecure_base = false;
        }
        if i == 2 {
            cfg.features = Features::METADATA;
        }
        let err = Driver::new_protected(s.mmio(), buffers(&s), cfg, security)
            .err()
            .unwrap();
        if i < 2 {
            assert_eq!(err, Invalid::Security.into());
        } else {
            assert_eq!(err, Unsupported::Features(Features::MEM_CLEAR.0).into());
        }
        s.with_device(|m, _| assert_eq!(m.monitor().calls().len(), 0));
    }
}

#[test]
fn firmware_and_engine_denials_commit_no_active_dma() {
    for wrong_core in [false, true] {
        let s = world();
        let core = if wrong_core {
            Core::Second
        } else {
            Core::First
        };
        let mut c =
            Driver::new_protected(s.mmio(), buffers(&s), cfg(), Security { core, ..SECURITY })
                .unwrap();
        let mut t = monitor(&s);
        if !wrong_core {
            fault(&s, Injection::Protection(Refusal::Deny(0x8003)));
        }
        let status = if wrong_core { u32::MAX } else { 0x8003 };
        let expected = Fault::Protection(ProtectionError::Status(status));
        assert_eq!(s.run(c.start_protected(&s, &mut t)), Err(expected.into()));
        assert_eq!(c.state(), State::Failed);
        let stale = c.protection().unwrap();
        assert!(!stale.active);
        assert_eq!(stale.firmware == Ownership::Held, wrong_core);
        assert_eq!(stale.engine, Ownership::Free);
        s.run(c.stop_protected(&s, &mut t)).unwrap();
        assert!(c.protection().unwrap().released());
        s.with_device(|m, _| {
            assert_eq!(m.image(), None);
            assert!(!m.monitor().firmware());
            if wrong_core {
                assert_eq!(m.monitor().calls()[1][2], 23);
            }
        });
    }
}

#[test]
fn reverse_release_retries_only_live_ownership() {
    for asleep in [false, true] {
        let (s, mut c) = fixture();
        let mut t = monitor(&s);
        s.run(c.start_protected(&s, &mut t)).unwrap();
        if asleep {
            s.run(c.suspend_protected(&s, &mut t)).unwrap();
        }
        fault(&s, Injection::Protection(Refusal::Deny(7)));
        assert_eq!(
            s.run(c.stop_protected(&s, &mut t)),
            Err(Fault::Protection(ProtectionError::Status(7)).into())
        );
        assert_eq!(c.state(), State::Failed);
        let mut c = c.into_protected_buffers().err().unwrap();
        let status = c.protection().unwrap();
        assert!(!status.active);
        assert_eq!(status.firmware, Ownership::Held);
        assert_eq!(status.engine == Ownership::Free, asleep);
        s.run(c.stop_protected(&s, &mut t)).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.monitor().calls().len(), 5);
            let calls = m.monitor().calls();
            let retry = if asleep { 3 } else { 2 };
            assert_eq!(calls[retry], calls[retry + 1]);
            assert!(!m.monitor().firmware() && !m.monitor().engine());
        });
    }
}

#[test]
fn lost_ack_keeps_resources_until_isolation_and_positive_release() {
    let (s, mut c) = fixture();
    let mut t = monitor(&s);
    fault(&s, Injection::Protection(Refusal::LostAck));
    assert_eq!(s.run(c.start_protected(&s, &mut t)), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
    assert_eq!(c.protection().unwrap().firmware, Ownership::Uncertain);
    let mut c = c.into_protected_buffers().err().unwrap();
    assert_eq!(s.run(c.stop_protected(&s, &mut t)), Err(Error::Gone));
    s.with_device(|m, _| assert!(m.monitor().firmware()));
    fault(&s, Injection::Protection(Refusal::Deny(9)));
    assert!(c.release_isolated(&s, &mut t).is_err());
    assert_eq!(c.protection().unwrap().firmware, Ownership::Uncertain);
    c.release_isolated(&s, &mut t).unwrap();
    assert_eq!(c.state(), State::Gone);
    assert_eq!(s.run(c.start_protected(&s, &mut t)), Err(Error::Gone));
    assert!(c.into_protected_buffers().is_ok());
    s.with_device(|m, _| assert!(!m.monitor().firmware()));
}

#[test]
fn cancelled_start_and_failed_bus_drain_keep_both_leases() {
    let (s, mut c) = fixture();
    let mut t = monitor(&s);
    assert!(s.run_within(us(5), c.start_protected(&s, &mut t)).is_none());
    assert_held(&c, true);
    fault(&s, Injection::BusStuck);
    assert!(matches!(
        s.run(c.stop_protected(&s, &mut t)),
        Err(Error::Timeout {
            waiting_for: Wait::BusReset,
            ..
        })
    ));
    assert_held(&c, true);
    s.with_device(|m, _| assert_eq!(m.monitor().calls().len(), 2));
    fault(&s, Injection::Clear);
    s.run(c.stop_protected(&s, &mut t)).unwrap();
    s.run(c.start_protected(&s, &mut t)).unwrap();
    assert!(
        s.run_within(us(5), c.suspend_protected(&s, &mut t))
            .is_none()
    );
    assert_held(&c, true);
    s.run(c.stop_protected(&s, &mut t)).unwrap();
    assert!(c.protection().unwrap().released());
}

#[test]
fn mixed_instance_storage_is_rejected_before_publication() {
    use video::Allocation;
    let s = world();
    let context = Allocation::Protected(allocate(&s, IMAGE, 65536));
    let private = Allocation::Protected(allocate(&s, IMAGE + 65536, 65536));
    let input = Allocation::Mapped(s.alloc(65536, 4096));
    let output = Allocation::Protected(allocate(&s, IMAGE + 131_072, 65536));
    let store = Storage::new(context, private, input, output);
    let setup = Setup::decoder(Codec::Vp8, Format::new(Pixel::Nv12, 64));
    assert_eq!(
        Instance::<_, 4>::new(store, setup, 64).err(),
        Some(Invalid::Security.into())
    );
}
