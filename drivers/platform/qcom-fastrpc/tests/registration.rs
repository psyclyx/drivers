//! Caller-owned DMA, authentication and admission control.
mod common;
use common::{config, identity};
use hw::{BusAddr, NopHal, dma::HostDma};
use ipc_model::Queue;
use proptest::prelude::*;
use qcom_fastrpc::{
    Access, Attributes, Buffers, Config, Controller, Domain, Error, Identity, Invalid, Operation,
    Record, Region, Session, Slot, Space, State,
};
fn valid(cfg: Config, id: Identity, owner: usize, start: u64, alias: u64, fd: i32) -> bool {
    let mut records = [Record::EMPTY; 8];
    let mut slots = [Slot::new(
        0,
        HostDma::new([0; 4096], BusAddr(8192)),
        &mut records,
    )];
    let mut sessions = [Session::new(id)];
    let mut regions = [
        Region::new(owner, HostDma::new([0; 4096], BusAddr(start)), Some(fd)).with_alias(alias),
        Region::new(0, HostDma::new([0; 4096], BusAddr(16384)), Some(7)),
    ];
    Controller::new(
        Buffers {
            sessions: &mut sessions,
            slots: &mut slots,
            regions: &mut regions,
        },
        cfg,
    )
    .is_ok()
}
#[test]
fn registration_is_checked_before_start() {
    let id = identity(Space::Direct);
    let cfg = config();
    assert!(valid(cfg, id, 0, 0, 0, 8));
    for (owner, start, alias, fd) in [
        (0, 4097, 0, 8),
        (0, 8192, 0, 8),
        (0, 16384, 0, 8),
        (1, 0, 0, 8),
        (0, 0, 0, 7),
        (0, 0, 0, 0),
        (0, 0, 0, -2),
        (0, 0, 1, 4),
        (0, 0, u64::MAX - 4095, 1),
    ] {
        assert!(!valid(cfg, id, owner, start, alias, fd));
    }
    for bad in [
        Identity { client: 0, ..id },
        identity(Space::Bank(16)),
        Identity {
            access: Access::dynamic(Attributes(0x80)),
            ..id
        },
    ] {
        assert!(!valid(cfg, bad, 0, 0, 0, 8));
    }
    for bad in [
        Config {
            polling: true,
            ..cfg
        },
        Config {
            first_slot: 1024,
            ..cfg
        },
        Config { pending: 0, ..cfg },
    ] {
        assert!(!valid(bad, id, 0, 0, 0, 8));
    }
    assert!(!valid(
        Config::MAINLINE,
        Identity {
            secondary: true,
            ..id
        },
        0,
        0,
        0,
        8
    ));
}
#[test]
fn reject_duplicate_sessions() {
    let id = identity(Space::Direct);
    let mut rec1 = [Record::EMPTY; 1];
    let mut rec2 = [Record::EMPTY; 1];
    let mut slots = [
        Slot::new(0, HostDma::new([0; 4096], BusAddr(8192)), &mut rec1),
        Slot::new(1, HostDma::new([0; 4096], BusAddr(16384)), &mut rec2),
    ];
    let mut sessions = [Session::new(id), Session::new(id)];
    assert!(matches!(
        Controller::new(
            Buffers {
                sessions: &mut sessions,
                slots: &mut slots,
                regions: &mut []
            },
            config()
        ),
        Err(Error::Invalid(Invalid::Session))
    ));
}
#[test]
fn constrained_session_and_buffer_handback() {
    let h = NopHal;
    let mut records = [Record::EMPTY; 1];
    let mut slots = [Slot::new(
        0,
        HostDma::new([0; 4096], BusAddr(8192)),
        &mut records,
    )];
    let mut sessions = [Session::new(Identity {
        access: Access::dynamic(Attributes::CRC),
        ..identity(Space::Direct)
    })];
    let mut regions = [Region::new(
        0,
        HostDma::new([0; 4096], BusAddr(4096)),
        Some(1),
    )];
    let mut c = Controller::new(
        Buffers {
            sessions: &mut sessions,
            regions: &mut regions,
            slots: &mut slots,
        },
        config(),
    )
    .unwrap();
    assert_eq!(c.state(), State::Attached);
    c.start(&h).unwrap();
    let mut c = c.into_buffers().err().unwrap();
    for op in [
        Operation::Attach(Domain::Root),
        Operation::Static {
            name: b"root",
            heap: None,
        },
    ] {
        assert_eq!(c.begin(0, 7, op), Err(Error::Invalid(Invalid::Authority)));
    }
    c.stop(&h).unwrap();
    let pool = c.into_buffers().ok().unwrap();
    assert_eq!(pool.slots[0].state(), None);
    let [slot] = slots;
    assert!(slot.into_buffers().is_ok());
    let [region] = regions;
    assert!(region.into_buffer().is_ok());
}
#[test]
fn future_sizes_and_send() {
    let h = NopHal;
    let mut records = [Record::EMPTY; 2];
    let mut slots = [Slot::new(
        0,
        HostDma::new([0; 4096], BusAddr(8192)),
        &mut records,
    )];
    let mut sessions = [Session::new(identity(Space::Direct))];
    let mut c = Controller::new(
        Buffers {
            sessions: &mut sessions,
            slots: &mut slots,
            regions: &mut [],
        },
        config(),
    )
    .unwrap();
    c.start(&h).unwrap();
    let mut port = Queue::new(1, 256);
    let t = c.begin(0, 0, Operation::Attach(Domain::Root)).unwrap();
    {
        let f = c.wait(&mut port, &h, t);
        hw::testing::assert_send(&f);
        println!("wait {}", size_of_val(&f));
    }
    {
        let f = c.wait_with(&mut port, &h, t, |_| {});
        hw::testing::assert_send(&f);
        println!("wait_with {}", size_of_val(&f));
    }
    c.cancel(t).unwrap();
    c.stop(&h).unwrap();
}
proptest! {
 #[test]
 fn page_exclusion(addr in 0u64..10, fd in -20i32..20){
 let start=addr*4096;
 prop_assert_eq!(valid(config(),identity(Space::Direct),0,start,0,fd), !matches!(addr,2|4)&&fd>0&&fd!=7);
 }
}
