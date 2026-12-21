//! Assignment, permission visibility and recovery from partial grants.
use core::{pin::pin, time::Duration};
use hw::{BusAddr, Kind, NopHal, dma::HostDma, exec::step, hal::block_on};
use qcom_secure_buffer::{Config, Controller, Error, Fault, Invalid, Outcome, State, Vm};
use qcom_secure_buffer_model::{Failure, Model};
use scm::memory::{Grant, HLOS, READ, RW, Region};
use sim::{DMA_BASE, FlatRegs, Sim, SimDma};
const CFG: Config = Config {
    sections: 2,
    ..Config::LINUX
};
const HOST: &[Grant] = &[CFG.grant(Vm::Host)];
const PRIVATE: &[Grant] = &[CFG.grant(Vm::Modem)];
const SHARE: &[Grant] = &[
    CFG.grant(Vm::AdspHeap),
    Grant {
        vmid: HLOS,
        permissions: READ,
    },
];
const REGS: &[Region] = &[
    Region {
        base: 0x1000,
        size: 4096,
    },
    Region {
        base: 0x4000,
        size: 8192,
    },
    Region {
        base: 0x8000,
        size: 4096,
    },
    Region {
        base: 0x10_0000,
        size: 4096,
    },
    Region {
        base: 0x2_0000,
        size: 4096,
    },
];
type Host = Sim<FlatRegs>;
fn world() -> Host {
    Sim::new(FlatRegs::new(8), DMA_BASE)
}
fn pair(s: &Host) -> (Controller<'static, SimDma<FlatRegs>>, Model<'_, FlatRegs>) {
    let c = Controller::new(s.alloc(512, 64), REGS, HOST, CFG).unwrap();
    let f = Model::new(s, REGS, HOST);
    (c, f)
}
fn complete<F: Future>(f: F) -> F::Output {
    block_on(f, || panic!("unexpected wait"))
}
#[test]
fn transitions_expose_only_confirmed_access() {
    let s = world();
    let (mut c, mut f) = pair(&s);
    assert_eq!(c.state(), State::Attached);
    assert_eq!(c.regions(), REGS);
    assert_eq!(c.config(), CFG);
    assert_eq!(c.host_permissions(0x5fff), RW);
    assert!(!c.page_accessible(0x6000));
    assert_eq!(c.grants(REGS.len()), None);
    c.begin(&s, PRIVATE).unwrap();
    assert!(c.begin(&s, SHARE).is_err());
    assert_eq!(c.next_batch().unwrap().end, 2);
    assert!(!complete(c.step(&mut f, &s)).unwrap());
    assert_eq!(c.confirmed_prefix(), Some(2));
    assert!(!c.page_accessible(0x4000));
    assert!(c.page_accessible(0x8000));
    assert_eq!(c.grants(0), Some(PRIVATE));
    assert_eq!(c.grants(2), Some(HOST));
    assert!(complete(c.stop(&mut f, &s)).is_err());
    complete(c.resume(&mut f, &s)).unwrap();
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.confirmed_prefix(), None);
    assert_eq!(c.next_batch(), None);
    assert_eq!(f.firmware.batches.len(), 3);
    complete(c.assign(&mut f, &s, SHARE)).unwrap();
    assert_eq!(c.host_permissions(0x4000), READ);
    for (i, r) in REGS.iter().enumerate() {
        assert!(c.page_accessible(r.base));
        assert_eq!(f.firmware.grants(i), SHARE);
        assert_eq!(c.grants(i), Some(SHARE));
    }
    complete(c.stop(&mut f, &s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert!(REGS.iter().all(|r| c.host_permissions(r.base) == RW));
    assert_eq!(f.firmware.batches.len(), 9);
    assert!(complete(c.step(&mut f, &s)).is_err());
    assert!(c.resolve(&s, Outcome::Applied).is_err());
    let _buffer = c.into_buffers();
}
#[test]
fn logically_identical_vm_sets_do_not_republish() {
    let s = world();
    let rev = &[SHARE[1], SHARE[0]];
    let (mut c, mut f) = pair(&s);
    complete(c.assign(&mut f, &s, HOST)).unwrap();
    assert_eq!(c.state(), State::Running);
    assert_eq!(f.firmware.batches.len(), 0);
    complete(c.assign(&mut f, &s, SHARE)).unwrap();
    complete(c.assign(&mut f, &s, rev)).unwrap();
    assert_eq!(f.firmware.batches.len(), 3);
    complete(c.stop(&mut f, &s)).unwrap();
    complete(c.stop(&mut f, &s)).unwrap();
    assert_eq!(f.firmware.batches.len(), 6);
}
#[test]
fn lost_reply_keeps_whole_batch_pinned() {
    let s = world();
    let (mut c, mut f) = pair(&s);
    c.begin(&s, PRIVATE).unwrap();
    complete(c.step(&mut f, &s)).unwrap();
    f.failure = Some(Failure::Lost(Kind::Gone));
    assert_eq!(complete(c.resume(&mut f, &s)), Err(Error::Gone));
    assert_eq!(c.state(), State::Pending);
    let b = c.pending().unwrap();
    assert_eq!((b.start, b.end, b.reverse), (2, 4, false));
    assert_eq!(c.confirmed_prefix(), Some(2));
    assert_eq!(c.grants(2), None);
    assert_eq!(c.grants(3), None);
    assert_eq!(c.grants(4), Some(HOST));
    assert_eq!(f.firmware.grants(2), PRIVATE);
    assert!(!c.page_accessible(REGS[3].base));
    assert!(complete(c.rollback(&mut f, &s)).is_err());
    assert!(complete(c.resume(&mut f, &s)).is_err());
    assert!(!c.resolve(&s, Outcome::Applied).unwrap());
    complete(c.resume(&mut f, &s)).unwrap();
    assert_eq!(f.firmware.batches.len(), 3);
    complete(c.stop(&mut f, &s)).unwrap();
}
#[test]
fn rollback_runs_backwards_and_preserves_replaced_policy() {
    let s = world();
    let (mut c, mut f) = pair(&s);
    complete(c.assign(&mut f, &s, SHARE)).unwrap();
    c.begin(&s, PRIVATE).unwrap();
    complete(c.step(&mut f, &s)).unwrap();
    complete(c.step(&mut f, &s)).unwrap();
    f.failure = Some(Failure::Before(Kind::Timeout));
    assert_eq!(
        complete(c.step(&mut f, &s)),
        Err(Error::Device(Fault::Transport(Kind::Timeout)))
    );
    assert!(!c.resolve(&s, Outcome::Unchanged).unwrap());
    f.failure = Some(Failure::Lost(Kind::Gone));
    assert_eq!(complete(c.rollback(&mut f, &s)), Err(Error::Gone));
    let b = c.pending().unwrap();
    assert_eq!((b.start, b.end, b.reverse), (2, 4, true));
    assert_eq!(c.confirmed_prefix(), Some(2));
    assert_eq!(c.grants(1), Some(PRIVATE));
    assert_eq!(c.grants(2), None);
    assert_eq!(c.grants(4), Some(SHARE));
    c.resolve(&s, Outcome::Applied).unwrap();
    assert_eq!(c.state(), State::Returning);
    complete(c.resume(&mut f, &s)).unwrap();
    assert_eq!(c.state(), State::Running);
    assert!((0..REGS.len()).all(|i| c.grants(i) == Some(SHARE) && f.firmware.grants(i) == SHARE));
    complete(c.stop(&mut f, &s)).unwrap();
}
#[test]
fn nonzero_firmware_status_can_hide_partial_changes() {
    let s = world();
    let (mut c, mut f) = pair(&s);
    f.failure = Some(Failure::Partial(1, 17));
    assert_eq!(
        complete(c.assign(&mut f, &s, PRIVATE)),
        Err(Error::Device(Fault::Service(17)))
    );
    assert_eq!(f.firmware.grants(0), PRIVATE);
    assert_eq!(f.firmware.grants(1), HOST);
    for r in &REGS[..2] {
        assert!(!c.page_accessible(r.base));
    }
    assert!(complete(c.resume(&mut f, &s)).is_err());
    assert!(complete(c.rollback(&mut f, &s)).is_err());
    f = Model::new(&s, REGS, HOST);
    c.after_restore(&s);
    assert!(c.page_accessible(REGS[0].base));
    complete(c.assign(&mut f, &s, PRIVATE)).unwrap();
    complete(c.stop(&mut f, &s)).unwrap();
}
#[test]
fn dropped_future_is_never_treated_as_success() {
    let s = world();
    let (mut c, mut f) = pair(&s);
    f.delay = Duration::from_millis(1);
    {
        let task = pin!(c.assign(&mut f, &s, PRIVATE));
        assert!(step(task).is_pending());
    }
    assert_eq!(c.state(), State::Pending);
    assert!(c.grants(0).is_none());
    assert_eq!(f.firmware.batches.len(), 0);
    c.resolve(&s, Outcome::Unchanged).unwrap();
    complete(c.rollback(&mut f, &s)).unwrap();
    assert_eq!(c.state(), State::Attached);
    assert_eq!(f.firmware.batches.len(), 0);
}
#[test]
fn validate_retained_storage_and_permissions() {
    for (base, n) in [
        (64, 0),
        (1, 192),
        (0x1000, 192),
        (0x8000 - 64, 128),
        (u64::MAX - 63, 64),
    ] {
        assert!(matches!(
            Controller::new(HostDma::new(vec![0; n], BusAddr(base)), REGS, HOST, CFG),
            Err(Error::Invalid(Invalid::Scratch))
        ));
    }
    let s = world();
    let mut f = Model::new(&s, REGS, HOST);
    let mut c = Controller::new(s.alloc(128, 64), REGS, HOST, CFG).unwrap();
    assert_eq!(
        complete(c.assign(&mut f, &s, PRIVATE)),
        Err(Error::Invalid(Invalid::Scratch))
    );
    let invalid = &[Grant {
        vmid: 64,
        permissions: RW,
    }];
    for target in [&[][..], &[HOST[0], HOST[0]], invalid] {
        let mut other = Controller::new(s.alloc(512, 64), REGS, HOST, CFG).unwrap();
        assert_eq!(
            complete(other.assign(&mut f, &s, target)),
            Err(Error::Invalid(Invalid::Access))
        );
    }
    assert_eq!(f.firmware.batches.len(), 0);
}
#[test]
fn one_region_supports_high_vm_ids_and_permission_only_changes() {
    let s = world();
    let high = &[Grant {
        vmid: 63,
        permissions: RW,
    }];
    let read = &[Grant {
        vmid: HLOS,
        permissions: READ,
    }];
    let single = &REGS[..1];
    let mut f = Model::new(&s, single, HOST);
    let mut c = Controller::new(s.alloc(192, 64), single, HOST, CFG).unwrap();
    complete(c.assign(&mut f, &s, read)).unwrap();
    assert_eq!(c.host_permissions(REGS[0].base), READ);
    complete(c.assign(&mut f, &s, high)).unwrap();
    complete(c.stop(&mut f, &s)).unwrap();
    assert_eq!(f.firmware.batches[2][0].owners, 1 << 63);
}
#[test]
fn send_sizes() {
    let mut c = Controller::new(HostDma::new([0; 512], BusAddr(0)), REGS, HOST, CFG).unwrap();
    let mut f = scm_model::Model::default();
    {
        let f = c.assign(&mut f, &NopHal, PRIVATE);
        hw::testing::assert_send(&f);
        println!("assign {}", size_of_val(&f));
    }
    {
        let f = c.step(&mut f, &NopHal);
        hw::testing::assert_send(&f);
        println!("step {}", size_of_val(&f));
    }
    {
        let f = c.resume(&mut f, &NopHal);
        hw::testing::assert_send(&f);
        println!("resume {}", size_of_val(&f));
    }
    {
        let f = c.rollback(&mut f, &NopHal);
        hw::testing::assert_send(&f);
        println!("rollback {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut f, &NopHal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
