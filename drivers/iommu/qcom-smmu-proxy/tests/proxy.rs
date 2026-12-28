//! Requests, responses that come late, and removal of the queue.
use hw::{Bound, Kind, time::ms, time::us};
use proptest::prelude::*;
use qcom_smmu_proxy::{
    Access, Bank, Direction, Error, Fault, Invalid, Mapping, Proxy, Request, Result, Timeouts,
    Wait, wire,
};
use qcom_smmu_proxy_model::{Fault as Inject, Model, response};
use sim::{DMA_BASE, FlatRegs, Sim};

const FAST: Timeouts = Timeouts {
    send: Bound::new(us(100), us(10)),
    response: Bound::new(us(200), us(10)),
};
const ONE: &[Access] = Access::for_camera(0);
fn world() -> (Sim<FlatRegs>, Model, Proxy) {
    (
        Sim::new(FlatRegs::new(4), DMA_BASE),
        Model::default(),
        Proxy::new(FAST),
    )
}
#[test]
fn map_and_unmap() {
    let (s, mut vm, mut p) = world();
    let both = Access::for_camera(1);
    let m = s.run(p.map(&mut vm, &s, 7, Bank::DISPLAY, both)).unwrap();
    assert_eq!(
        m,
        Mapping {
            address: 0x1_0070_0000,
            len: Model::LEN
        }
    );
    assert_eq!(vm.access, [(0x2d, 6), (0x31, 6)]);
    assert_eq!(
        vm.received[0],
        [
            0, 0, 0, 0, 28, 0, 0, 0, 7, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 0x2d, 0, 6, 0, 0x31, 0, 6,
            0
        ]
    );
    s.run(p.unmap(&mut vm, &s, 7)).unwrap();
    assert_eq!(vm.mapped.len(), 0);
    assert_eq!(
        s.run(p.unmap(&mut vm, &s, 7)),
        Err(Error::Device(Fault::Refused(-22)))
    );
    // The queue goes on after a refusal.
    s.run(p.map(&mut vm, &s, 8, Bank::CAMERA, ONE)).unwrap();
}
#[test]
fn stream_ids() {
    let (s, mut vm, mut p) = world();
    s.run(p.switch(&mut vm, &s, Bank::DISPLAY, Direction::Acquire))
        .unwrap();
    assert_eq!(vm.acquired, [false, true, false, false]);
    s.run(p.switch(&mut vm, &s, Bank::DISPLAY, Direction::Release))
        .unwrap();
    assert_eq!(vm.acquired, [false; 4]);
    assert_eq!(
        s.run(p.switch(&mut vm, &s, Bank(9), Direction::Acquire)),
        Err(Error::Device(Fault::Refused(-34)))
    );
}
/// The response to a cancelled map must not answer the next one.
#[test]
fn late_response() {
    let (s, mut vm, mut p) = world();
    vm.inject(Inject::Hold);
    assert!(matches!(
        s.run(p.map(&mut vm, &s, 1, Bank::DISPLAY, ONE)),
        Err(Error::Timeout {
            waiting_for: Wait::Response,
            ..
        })
    ));
    assert!(p.owed());
    assert_eq!(
        s.run(p.map(&mut vm, &s, 2, Bank::DISPLAY, ONE)),
        Err(Error::Invalid(Invalid::Owed))
    );
    assert_eq!(vm.received.len(), 1);
    vm.release();
    let late = s.run(p.settle(&mut vm, &s)).unwrap();
    assert_eq!(late.unwrap().address, 0x1_0010_0000);
    assert!(!p.owed());
    s.run(p.unmap(&mut vm, &s, 1)).unwrap();
    let m = s.run(p.map(&mut vm, &s, 2, Bank::DISPLAY, ONE)).unwrap();
    assert_eq!(m.address, 0x1_0020_0000);
    assert_eq!(s.run(p.settle(&mut vm, &s)), Ok(None));
}
#[test]
fn cancelled_request() {
    let (s, mut vm, mut p) = world();
    vm.inject(Inject::Hold);
    assert!(
        s.run_within(us(50), p.map(&mut vm, &s, 1, Bank::DISPLAY, ONE))
            .is_none()
    );
    assert!(p.owed());
    vm.release();
    assert!(s.run(p.settle(&mut vm, &s)).unwrap().is_some());
}
#[test]
fn faults() {
    let (s, mut vm, mut p) = world();
    vm.inject(Inject::Generic(-12));
    assert_eq!(
        s.run(p.map(&mut vm, &s, 1, Bank::DISPLAY, ONE)),
        Err(Error::Device(Fault::Refused(-12)))
    );
    vm.inject(Inject::Short);
    assert_eq!(
        s.run(p.map(&mut vm, &s, 1, Bank::DISPLAY, ONE)),
        Err(Error::Device(Fault::Wire))
    );
    vm.inject(Inject::Stale);
    s.run(p.map(&mut vm, &s, 2, Bank::DISPLAY, ONE)).unwrap();
    vm.inject(Inject::Queue(Kind::Device));
    assert_eq!(
        s.run(p.unmap(&mut vm, &s, 2)),
        Err(Error::Device(Fault::Transport(Kind::Device)))
    );
    vm.busy = 3;
    s.run(p.unmap(&mut vm, &s, 2)).unwrap();
    vm.busy = usize::MAX;
    assert!(matches!(
        s.run(p.unmap(&mut vm, &s, 1)),
        Err(Error::Timeout {
            waiting_for: Wait::Send,
            ..
        })
    ));
    assert!(!p.owed());
    for access in [&[][..], &[Access::OEM; 5]] {
        assert_eq!(
            s.run(p.map(&mut vm, &s, 1, Bank::DISPLAY, access)),
            Err(Error::Invalid(Invalid::Access))
        );
    }
}
fn session(k: usize) -> (usize, Result<()>) {
    let (s, mut vm, mut p) = world();
    vm.vanish_at(k);
    let r = s
        .run_within(ms(5), async {
            p.map(&mut vm, &s, 1, Bank::DISPLAY, ONE).await?;
            p.switch(&mut vm, &s, Bank::DISPLAY, Direction::Release)
                .await?;
            p.unmap(&mut vm, &s, 1).await
        })
        .expect("queue hung");
    (vm.accesses, r)
}
#[test]
fn removal() {
    let (n, r) = session(usize::MAX);
    r.unwrap();
    println!("{n} operations");
    assert!(n >= 6);
    for k in 1..=n {
        assert_eq!(session(k).1, Err(Error::Gone), "operation {k}");
    }
}
#[test]
fn futures_are_send() {
    fn send<T: Send>(t: T) -> T {
        t
    }
    let (_, mut vm, mut p) = world();
    let s = hw::NopHal::new();
    let f = send(p.map(&mut vm, &s, 1, Bank::DISPLAY, ONE));
    println!("map {}", size_of_val(&f));
    drop(f);
    let f = send(p.unmap(&mut vm, &s, 1));
    println!("unmap {}", size_of_val(&f));
    drop(f);
    let f = send(p.settle(&mut vm, &s));
    println!("settle {}", size_of_val(&f));
    drop(f);
}
proptest! {
    #[test]
    fn responses(id in 0u32..8, status in -40i32..2, rest in prop::collection::vec(any::<u64>(), 0..4)) {
        let raw = response(id, status, &rest);
        if let Ok(r) = wire::Response::parse(&raw) {
            prop_assert_eq!((r.id, r.status), (id, status));
            prop_assert_eq!(r.mapping.is_some(), id == 1 && status == 0);
        } else {
            prop_assert!(id == 1 && status == 0);
        }
        prop_assert!(wire::Response::parse(&raw[..raw.len() - 1]).is_err());
    }
    #[test]
    fn requests(handle: u32, bank: u32) {
        let mut raw = [0; wire::REQUEST];
        let r = Request::Unmap { handle };
        prop_assert_eq!(r.write(&mut raw).unwrap(), 12);
        prop_assert_eq!(raw[8..12].to_vec(), handle.to_le_bytes().to_vec());
        let r = Request::Switch { bank: Bank(bank), direction: Direction::Release };
        prop_assert_eq!(r.write(&mut raw).unwrap(), 16);
        prop_assert_eq!(raw[12], 1);
    }
}
