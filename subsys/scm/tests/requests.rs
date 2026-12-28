//! Dynamic arguments, memory ownership transactions and service calls.
use hw::{BusAddr, DmaBuffer, NopHal, dma::HostDma, hal::block_on};
use proptest::prelude::*;
use scm::{
    Arg, Command, Error, Fault, Invalid, Mode, Request, available,
    memory::{Grant, HLOS, MSS_MSA, READ, RW, Region, WLAN, WLAN_CE, assign, scratch_bytes},
    service::{self, Pas},
};
use scm_model::Model;
const AREA: Region = Region {
    base: 0x4000_0000,
    size: 0x10_0000,
};
const GRANTS: [Grant; 2] = [
    Grant {
        vmid: WLAN,
        permissions: RW,
    },
    Grant {
        vmid: WLAN_CE,
        permissions: READ,
    },
];
#[test]
fn descriptor_layout() {
    let p = Pas(12);
    let r = p.init(BusAddr(0x1000));
    assert_eq!(r.arginfo(), 0x82);
    assert_eq!(r.command.id(), 0x0200_0201);
    assert_eq!(&r.words()[..2], &[12, 0x1000]);
    assert_eq!(service::TSENS_REINIT.id(), 0x1e05);
    // Vendor qcom_scm-smc.c and crypto-qti-tz.c. One read-write
    // pointer, XTS-256, 4096-byte data units, UFS or SDCC engine.
    for engine in [10, 20] {
        let set = service::ice_config(1, BusAddr(0x1_0234_5000), 100, 3, 8, engine);
        assert_eq!(set.mode, Mode::Once);
        assert_eq!(set.command.id(), 0x0200_1005);
        assert_eq!(set.arginfo(), 0x86);
        assert_eq!(
            &set.words()[..6],
            &[1, 0x1_0234_5000, 100, 3, 8, u64::from(engine)]
        );
        let clear = service::ice_clear(1, engine);
        assert_eq!(clear.mode, Mode::Once);
        assert_eq!(clear.command.id(), 0x0200_1006);
        assert_eq!(clear.arginfo(), 2);
        assert_eq!(&clear.words()[..2], &[1, u64::from(engine)]);
    }
    let derive = service::ice_secret(BusAddr(0x1000), 100, BusAddr(0x2000), 32);
    assert_eq!(derive.mode, Mode::Once);
    assert_eq!(derive.command.id(), 0x0200_1007);
    assert_eq!(derive.arginfo(), 0x224);
    assert_eq!(&derive.words()[..4], &[0x1000, 100, 0x2000, 32]);
    assert_eq!(
        service::available(p.start().command).words()[0],
        0x0200_0205
    );
    assert_eq!(service::INFO_VERSION.id(), 0x0200_0603);
    assert!(Command::new(64, 0, 0).is_none());
    assert_eq!(
        Request::from_slice(r.command, &[Arg::Value(0); 11]),
        Err(Error::Invalid(Invalid::Args))
    );
}
#[test]
fn discovery_and_transport() {
    let h = NopHal::new();
    let mut m = Model::default();
    m.status(1);
    assert_eq!(
        block_on(available(&mut m, &h, service::PAS_SUPPORTED), || {}),
        Ok(true)
    );
    assert_eq!(m.calls[0].mode, Mode::Standard);
    assert_eq!(m.calls[0].command, service::INFO_AVAILABLE);
    m.vanish();
    assert_eq!(
        block_on(available(&mut m, &h, service::PAS_SUPPORTED), || {}),
        Err(Error::Gone)
    );
}
#[test]
fn padded_lists_commit_on_ack() {
    let mut m = Model::default();
    let h = NopHal::new();
    let mut scratch = HostDma::new([0xff; 192], BusAddr(0x4000));
    let mut owners = 1 << HLOS | 1 << MSS_MSA;
    let old = owners;
    let regions = [
        AREA,
        Region {
            base: 0x9000_0000,
            size: 0x6000,
        },
    ];
    assert_eq!(scratch_bytes(owners, 2, 2), Some(192));
    m.status(9);
    for expected in [Err(Error::Device(Fault::Service(9))), Ok(())] {
        let f = assign(&mut m, &h, &mut scratch, &regions, &mut owners, &GRANTS);
        hw::testing::assert_send(&f);
        println!("assign {}", size_of_val(&f));
        assert_eq!(block_on(f, || {}), expected);
        assert_eq!(
            owners,
            if expected.is_ok() {
                1 << WLAN | 1 << WLAN_CE
            } else {
                old
            }
        );
    }
    assert_eq!(m.calls.len(), 2);
    let r = m.calls[0];
    assert_eq!(r.command, service::ASSIGN);
    assert_eq!(r.arginfo(), 0x1117);
    assert_eq!(&r.words()[..7], &[0x4040, 32, 0x4000, 8, 0x4080, 48, 0]);
    assert_eq!(scratch.read_u32_le(0), u32::from(HLOS));
    assert_eq!(scratch.read_u32_le(4), u32::from(MSS_MSA));
    assert_eq!(scratch.read_u64_le(64), AREA.base);
    assert_eq!(scratch.read_u64_le(88), 0x6000);
    assert_eq!(scratch.read_u32_le(128), u32::from(WLAN));
    assert_eq!(scratch.read_u32_le(132), u32::from(RW));
    assert_eq!(scratch.read_u64_le(136), 0);
    assert_eq!(scratch.read_u32_le(152), u32::from(WLAN_CE));
    assert_eq!(scratch.read_u64_le(184), 0);
}
#[test]
fn validate_before_touching_output() {
    let mut m = Model::default();
    let h = NopHal::new();
    let mut scratch = HostDma::new([0xa5; 192], BusAddr(0x4000));
    let mut owners = 1 << HLOS;
    let duplicate = [GRANTS[0]; 2];
    let invalid = [Grant {
        vmid: 64,
        permissions: 1,
    }];
    let alias = Region {
        base: 0x4000,
        size: 1,
    };
    let wrap = Region {
        base: u64::MAX,
        size: 2,
    };
    for (areas, grants, error) in [
        (&[AREA, AREA][..], &GRANTS[..], Invalid::Region),
        (&[AREA][..], &duplicate[..], Invalid::Owners),
        (&[AREA][..], &invalid[..], Invalid::Owners),
        (&[wrap][..], &GRANTS[..], Invalid::Region),
        (&[alias][..], &GRANTS[..], Invalid::Scratch),
    ] {
        assert_eq!(
            block_on(
                assign(&mut m, &h, &mut scratch, areas, &mut owners, grants),
                || {}
            ),
            Err(Error::Invalid(error))
        );
    }
    assert_eq!(owners, 1 << HLOS);
    assert_eq!(m.calls, []);
    assert_eq!(scratch.read_u8(0), 0xa5);
}
proptest! {
 #[test]
 fn arg_info(args in proptest::collection::vec((0u8..4,any::<u64>()),0..11)){
    let words:Vec<_>=args.iter().map(|&(k,v)|match k{0=>Arg::Value(v),1=>Arg::ReadOnly(BusAddr(v)),2=>Arg::ReadWrite(BusAddr(v)),_=>Arg::BufferValue(v)}).collect();
    let r=Request::from_slice(service::ASSIGN,&words).unwrap();
    prop_assert_eq!(r.count(),words.len());
    for(i,&(k,v)) in args.iter().enumerate(){prop_assert_eq!((r.arginfo()>>(4+2*i))&3,u32::from(k));prop_assert_eq!(r.words()[i],v);}
    prop_assert!(r.words()[words.len()..].iter().all(|v|*v==0));
 }
 #[test]
 fn scratch_is_minimal(mask in 1..u64::MAX,regions in 1..200usize,dest in 1..65usize){
    let size=scratch_bytes(mask,regions,dest).unwrap();
    let minimum=mask.count_ones() as usize *4+regions*16+dest*24;
    prop_assert_eq!(size%64,0);
    prop_assert!(size>=minimum&&size-minimum<192);
 }
}

#[test]
fn owner_mask_checks_order_and_duplicates() {
    use scm::memory::owner_mask;
    let first = Grant {
        vmid: 0,
        permissions: READ,
    };
    let last = Grant {
        vmid: 63,
        permissions: RW,
    };
    assert_eq!(owner_mask(&[last, first]), Ok((1 << 63) | 1));
    assert!(
        owner_mask(&[
            first,
            last,
            Grant {
                permissions: RW,
                ..first
            }
        ])
        .is_err()
    );
    assert!(owner_mask(&[]).is_err());
    assert!(owner_mask(&[Grant { vmid: 64, ..last }]).is_err());
    assert!(
        owner_mask(&[Grant {
            permissions: 0,
            ..first
        }])
        .is_err()
    );
}

#[test]
fn gic_classes() {
    use scm::invoke;
    use scm_model::{
        endpoint::{Endpoint, Failure},
        gic::Classes,
    };
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let firmware = Classes::new([0x100, 0x1_0100]);
    let mut e = Endpoint::with_service(&s, firmware).with_mode(Mode::Fast);
    s.run(invoke(&mut e, &s, &service::gic_cpu_class(0x1_0100, 1)))
        .unwrap();
    let classes: Vec<_> = e.firmware.cpus.clone().into_iter().collect();
    assert_eq!(classes, [(0x100, 0), (0x1_0100, 1)]);
    e.failures.push_back(Failure::Before(hw::Kind::Gone));
    let r = s.run(invoke(&mut e, &s, &service::gic_cpu_class(0x100, 1)));
    assert_eq!(r, Err(Error::Gone));
}
