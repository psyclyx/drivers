//! Bridge lifecycle and failure semantics.
mod common;
use common::{PAGE, attached, complete, running};
use core::pin::pin;
use hw::{BusAddr, DmaBuffer, Kind, NopHal, dma::HostDma, exec::step, time::ms};
use qtee_shmbridge::{
    Config, Controller, Entry, Error, Fault, Invalid, Operation, Owner, Slot, State, Unsupported,
};
use qtee_shmbridge_model::{Failure, Model};
use scm::{
    bridge::{Access, Policy},
    memory::{HLOS, READ, RW, Region},
    service::{BRIDGE_CREATE, BRIDGE_DELETE, BRIDGE_ENABLE},
};
const EXT: Region = Region {
    base: 0x180_0000,
    size: 0x4000,
};
const VM: &[Access] = &[
    Access {
        vmid: 7,
        permissions: READ,
    },
    Access {
        vmid: 34,
        permissions: RW,
    },
];
#[test]
fn default_host_registers_scrubs_and_stops() {
    let mut slots = [Slot::EMPTY; 3];
    let mut entries = [Entry::EMPTY];
    let mut c = attached(&mut slots, &mut entries, 4, Config::LINUX);
    let mut f = Model::default();
    assert_eq!(c.state(), State::Attached);
    assert_eq!(c.allocate(&NopHal, 8), Err(Error::Invalid(Invalid::State)));
    assert_eq!(c.config(), Config::LINUX);
    f.next = 0;
    complete(c.start(&mut f, &NopHal)).unwrap();
    let base = BusAddr(c.region().base);
    let default = c.query(base).unwrap();
    assert_eq!(default.handle(), 0);
    assert_eq!(default.region(), c.region());
    assert_eq!(f.records[0].access, Policy::HOST.access);
    assert_eq!(f.records[0].access[0].vmid, u16::from(HLOS));
    assert!(f.permits(c.region(), RW));
    assert!(complete(c.start(&mut f, &NopHal)).is_err());
    assert!(complete(c.deregister(&mut f, &NopHal, default)).is_err());
    let t = c.allocate(&NopHal, PAGE + 1).unwrap();
    assert_eq!(t.size(), PAGE * 2);
    assert_eq!(t.bus_addr(), base);
    assert_eq!(c.allocations(), 1);
    let mut data = [9; 32];
    c.view(t).unwrap().read_bytes(0, &mut data);
    assert_eq!(data, [0; 32]);
    c.view(t).unwrap().write_u32_le(0, u32::MAX);
    assert_eq!(
        complete(c.stop(&mut f, &NopHal)),
        Err(Error::Invalid(Invalid::Active))
    );
    c.free(&NopHal, t).unwrap();
    assert!(c.view(t).is_err());
    complete(c.stop(&mut f, &NopHal)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(f.records.len(), 0);
    complete(c.start(&mut f, &NopHal)).unwrap();
    assert_eq!(
        f.calls
            .iter()
            .filter(|m| m.command == BRIDGE_ENABLE)
            .count(),
        1
    );
    complete(c.stop(&mut f, &NopHal)).unwrap();
    assert!(c.into_buffers().bytes().iter().all(|b| *b == 0));
}
#[test]
fn hypervisor_and_larger_host_pages() {
    let mut slots = [Slot::EMPTY];
    let mut entries = [Entry::EMPTY];
    let cfg = Config {
        owner: Owner::Hypervisor,
        page: 8192,
    };
    let mut c = attached(&mut slots, &mut entries, 4, cfg);
    let mut f = Model::default();
    complete(c.start(&mut f, &NopHal)).unwrap();
    assert!(f.records[0].hypervisor && f.records[0].access.is_empty());
    let l = c.allocate(&NopHal, 1).unwrap();
    assert_eq!(l.size(), 8192);
    let m = complete(c.register(&mut f, &NopHal, EXT, VM, READ)).unwrap();
    assert_eq!(m.handle(), (1 << 36) + 1);
    assert!(f.records[1].hypervisor);
    assert_eq!(f.records[1].access, VM);
    assert!(f.permits(EXT, READ));
    assert!(!f.permits(EXT, RW));
    assert!(!f.permits(
        Region {
            size: EXT.size + 1,
            ..EXT
        },
        READ
    ));
    complete(c.deregister(&mut f, &NopHal, m)).unwrap();
    c.free(&NopHal, l).unwrap();
    complete(c.stop(&mut f, &NopHal)).unwrap();
}
/// linux: qcom_tzmem_shm_bridge_create_with_vmid. Naming a VM and claiming
/// self-ownership exclude each other.
#[test]
fn canoe_owner_flag_only_without_vms() {
    let mut slots = [Slot::EMPTY];
    let mut entries = [Entry::EMPTY];
    let mut c = attached(&mut slots, &mut entries, 4, Config::SM8850);
    let mut f = Model::default();
    complete(c.start(&mut f, &NopHal)).unwrap();
    assert!(f.records[0].hypervisor && f.records[0].access.is_empty());
    let m = complete(c.register(&mut f, &NopHal, EXT, VM, READ)).unwrap();
    assert!(!f.records[1].hypervisor);
    assert_eq!(f.records[1].access, VM);
    complete(c.deregister(&mut f, &NopHal, m)).unwrap();
    let m = complete(c.register(&mut f, &NopHal, EXT, &[], RW)).unwrap();
    assert!(f.records[1].hypervisor && f.records[1].access.is_empty());
    complete(c.deregister(&mut f, &NopHal, m)).unwrap();
    complete(c.stop(&mut f, &NopHal)).unwrap();
}
#[test]
fn validate_pool_before_access() {
    for (addr, size, page) in [
        (0, 0, 4096),
        (7, 4096, 4096),
        (0, 8192, 512),
        (0, 4096, 5000),
        (0, 6144, 4096),
        (u64::MAX - 4095, 4096, 4096),
    ] {
        let mem = HostDma::new(vec![0; size], BusAddr(addr));
        assert!(matches!(
            Controller::new(
                mem,
                &mut [],
                &mut [],
                Config {
                    page,
                    ..Config::LINUX
                }
            ),
            Err(Error::Invalid(Invalid::Pool))
        ));
    }
}
#[test]
fn registry_checks_all_extents_before_publication() {
    let mut entries = [Entry::EMPTY; 2];
    let (mut c, mut f) = running(&mut [], &mut entries, 2);
    let m = complete(c.register(&mut f, &NopHal, EXT, VM, READ)).unwrap();
    assert_eq!(c.mappings().count(), 2);
    assert_eq!(c.query(BusAddr(EXT.base)), Some(m));
    assert_eq!(
        complete(c.stop(&mut f, &NopHal)),
        Err(Error::Invalid(Invalid::Active))
    );
    for r in [
        c.region(),
        EXT,
        Region {
            base: EXT.base - 4096,
            size: 8192,
        },
        Region {
            base: EXT.base + 4096,
            size: 4096,
        },
    ] {
        assert_eq!(
            complete(c.register(&mut f, &NopHal, r, VM, READ)),
            Err(Error::Invalid(Invalid::Overlap))
        );
    }
    assert!(complete(c.register(&mut f, &NopHal, Region { base: 4, size: 1 }, VM, READ)).is_err());
    assert_eq!(f.calls.len(), 3);
    let ext2 = Region {
        base: EXT.base + EXT.size,
        ..EXT
    };
    let other = complete(c.register(&mut f, &NopHal, ext2, VM, RW)).unwrap();
    assert_eq!(
        complete(c.register(
            &mut f,
            &NopHal,
            Region {
                base: 0x4000_0000,
                ..EXT
            },
            VM,
            READ
        )),
        Err(Error::Invalid(Invalid::Space))
    );
    complete(c.deregister(&mut f, &NopHal, m)).unwrap();
    f.next = m.handle();
    let replacement = complete(c.register(&mut f, &NopHal, EXT, VM, READ)).unwrap();
    assert_ne!(m, replacement);
    assert_eq!(
        complete(c.deregister(&mut f, &NopHal, m)),
        Err(Error::Invalid(Invalid::Stale))
    );
    complete(c.deregister(&mut f, &NopHal, other)).unwrap();
    complete(c.deregister(&mut f, &NopHal, replacement)).unwrap();
    complete(c.stop(&mut f, &NopHal)).unwrap();
}
#[test]
fn rejections_preserve_the_prior_registration_set() {
    let mut entries = [Entry::EMPTY; 1];
    let mut f = Model::default();
    let mut c = attached(&mut [], &mut entries, 2, Config::LINUX);
    f.fail(BRIDGE_ENABLE, Failure::Status(4));
    assert_eq!(
        complete(c.start(&mut f, &NopHal)),
        Err(Error::Unsupported(Unsupported::Bridge))
    );
    assert_eq!(f.records.len(), 0);
    assert_eq!(c.state(), State::Attached);
    f.fail(BRIDGE_CREATE, Failure::Status(17));
    assert_eq!(
        complete(c.start(&mut f, &NopHal)),
        Err(Error::Device(Fault::Service(17)))
    );
    assert_eq!(c.state(), State::Enabled);
    complete(c.start(&mut f, &NopHal)).unwrap();
    f.fail(BRIDGE_CREATE, Failure::Status(4));
    assert_eq!(
        complete(c.register(&mut f, &NopHal, EXT, VM, READ)),
        Err(Error::Device(Fault::Service(4)))
    );
    assert_eq!(c.state(), State::Running);
    assert_eq!(
        f.calls
            .iter()
            .filter(|r| r.command == BRIDGE_ENABLE)
            .count(),
        2
    );
    assert_eq!(c.mappings().count(), 1);
    complete(c.stop(&mut f, &NopHal)).unwrap();
}
#[test]
fn unknown_registration_then_deletion_resolve_without_replay() {
    let mut entries = [Entry::EMPTY; 1];
    let (mut c, mut f) = running(&mut [], &mut entries, 2);
    f.fail(BRIDGE_CREATE, Failure::Lost(Kind::Gone));
    assert_eq!(
        complete(c.register(&mut f, &NopHal, EXT, VM, READ)),
        Err(Error::Gone)
    );
    assert_eq!(f.records.len(), 2);
    assert_eq!(c.state(), State::Pending);
    assert_eq!(c.pending(), Some(Operation::Create(EXT)));
    assert!(complete(c.stop(&mut f, &NopHal)).is_err());
    c.resolve(&NopHal, f.last).unwrap();
    let m = c.query(BusAddr(EXT.base)).unwrap();
    assert_eq!(m.handle(), f.records[1].handle);
    f.fail(BRIDGE_DELETE, Failure::Lost(Kind::Device));
    assert_eq!(
        complete(c.deregister(&mut f, &NopHal, m)),
        Err(Error::Device(Fault::Transport(Kind::Device)))
    );
    assert_eq!(c.pending(), Some(Operation::Delete(m)));
    assert!(complete(c.deregister(&mut f, &NopHal, m)).is_err());
    c.resolve(&NopHal, f.last).unwrap();
    assert!(c.query(BusAddr(EXT.base)).is_none());
    assert!(c.resolve(&NopHal, None).is_err());
    complete(c.stop(&mut f, &NopHal)).unwrap();
    assert_eq!(f.calls.len(), 5);
}
#[test]
fn drop_while_busy_and_rejected_delete() {
    use sim::{DMA_BASE, FlatRegs, Sim};
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut c = attached(&mut [], &mut [], 1, Config::LINUX);
    let mut f = Model::default();
    f.delay = ms(20);
    {
        let pending = pin!(c.start(&mut f, &s));
        assert!(step(pending).is_pending());
    }
    assert_eq!(c.pending(), Some(Operation::Enable));
    assert!(!f.enabled);
    c.resolve(&s, None).unwrap();
    complete(c.start(&mut f, &s)).unwrap();
    f.fail(BRIDGE_DELETE, Failure::Rejected(Kind::Gone));
    assert_eq!(complete(c.stop(&mut f, &s)), Err(Error::Gone));
    assert!(matches!(c.pending(), Some(Operation::Delete(_))));
    assert!(c.allocate(&s, 8).is_err());
    c.resolve(&s, None).unwrap();
    complete(c.stop(&mut f, &s)).unwrap();
}
#[test]
fn duplicate_handle_requires_secure_reset() {
    let mut entries = [Entry::EMPTY];
    let mut slots = [Slot::EMPTY; 1];
    let (mut c, mut f) = running(&mut slots, &mut entries, 1);
    let l = c.allocate(&NopHal, 16).unwrap();
    f.next = f.records[0].handle;
    assert_eq!(
        complete(c.register(&mut f, &NopHal, EXT, VM, READ)),
        Err(Error::Device(Fault::Handle(f.next - 1)))
    );
    assert_eq!(c.state(), State::Failed);
    assert!(c.resolve(&NopHal, None).is_err());
    assert!(c.view(l).is_err());
    assert_eq!(c.pending(), Some(Operation::Create(EXT)));
    f = Model::default();
    c.after_reset(&NopHal);
    complete(c.start(&mut f, &NopHal)).unwrap();
    let t = c.allocate(&NopHal, 16).unwrap();
    assert_ne!(t, l);
    assert!(c.free(&NopHal, l).is_err());
    c.free(&NopHal, t).unwrap();
    complete(c.stop(&mut f, &NopHal)).unwrap();
}
#[test]
fn futures_are_send() {
    let mut entries = [Entry::EMPTY];
    let (mut c, mut f) = running(&mut [], &mut entries, 1);
    let m = complete(c.register(&mut f, &NopHal, EXT, VM, READ)).unwrap();
    {
        let f = c.start(&mut f, &NopHal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.register(&mut f, &NopHal, EXT, VM, READ);
        hw::testing::assert_send(&f);
        println!("register {}", size_of_val(&f));
    }
    {
        let f = c.deregister(&mut f, &NopHal, m);
        hw::testing::assert_send(&f);
        println!("deregister {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut f, &NopHal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
