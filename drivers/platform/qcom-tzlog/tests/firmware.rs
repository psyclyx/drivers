//! Firmware versions, validated sections, overrun and memory lifetime.
use core::pin::pin;
use hw::{BusAddr, Kind, NopHal, dma::HostDma, exec::step, testing::assert_send};
use proptest::prelude::*;
use qcom_tzlog::{
    Controller, Cursor, Error, Fault, Features, Invalid, Ownership, Ring, Shared, Snapshot, Source,
    Target, Unsupported, Width, features::STATUS,
};
use qcom_tzlog_model::{Fault as Inject, Model, ModelConfig, RING, SIZE};
use sim::{DMA_BASE, FlatRegs, Sim};

fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(4), DMA_BASE)
}
fn features() -> Features {
    ModelConfig::default().features
}
#[test]
fn versioned_statistics() {
    for version in [0x7f_ffff, 0x80_0000, 0xff_ffff, 0x100_0000] {
        for diag in [0, (9 << 22) | (2 << 12)] {
            let fw = Features {
                version,
                diag,
                sealed: false,
            };
            let cfg = ModelConfig {
                features: fw,
                source: Source::Monitor,
            };
            let model = Model::new(cfg);
            let page = Snapshot::parse(model.image(), cfg.source, fw).unwrap();
            let cpu = page.cpu(1).unwrap();
            assert_eq!((cpu.warm.entry, cpu.warm.exit), (21, 19));
            assert_eq!(cpu.collapse.unwrap().entry, 9);
            assert_eq!(
                cpu.psci.map(|p| p.exit),
                (version >= 0x80_0000).then_some(1)
            );
            assert_eq!(cpu.wake, Some((5, 6)));
            assert_eq!(cpu.reset, Some((2, 14)));
            assert_eq!(page.cpu(2), Err(Invalid::Index.into()));
            let irq = page.interrupt(0).unwrap();
            assert_eq!((irq.number, irq.info, irq.available), (35, 2, 1));
            assert_eq!(
                irq.counts[1],
                if version < 0x100_0000 {
                    0x1_0000_0009
                } else {
                    9
                }
            );
            assert_eq!(page.interrupt(1), Err(Invalid::Index.into()));
            assert_eq!(page.vms().count(), 1);
            assert_eq!(page.vms().next().unwrap().name, *b"host   ");
            let mut pos = Cursor::default();
            let mut out = [0; 5];
            let r = page.ring().unwrap();
            assert_eq!(r.read(&mut pos, &mut out[..3]).unwrap().remaining, 2);
            assert_eq!(r.read(&mut pos, &mut out[3..]).unwrap().copied, 2);
            assert_eq!(r.read(&mut pos, &mut out).unwrap().copied, 0);
            assert_eq!(&out, b"ready");
        }
    }
}

#[test]
fn hypervisor_with_protection() {
    let cfg = ModelConfig {
        source: Source::Hypervisor,
        features: Features {
            sealed: true,
            ..features()
        },
    };
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let mut ctl = Controller::new(s.mmio(), cfg.host()).unwrap();
    let mut b = [0; SIZE];
    s.with_device(|m, _| m.inject(Inject::Race));
    ctl.start(&s).unwrap();
    assert!(matches!(
        ctl.snapshot(&s, &mut b),
        Err(Error::Device(Fault::Changed))
    ));
    let page = ctl.snapshot(&s, &mut b).unwrap();
    assert_eq!(page.cpu(1).unwrap().warm.entry, 3);
    assert_eq!(page.header().faults, Some(23));
    assert_eq!(page.ring().unwrap().end().offset, 5);
    assert!(matches!(
        Controller::new(
            s.mmio(),
            qcom_tzlog::Config {
                source: Source::Monitor,
                ..cfg.host()
            }
        ),
        Err(Error::Unsupported(Unsupported::Sealed))
    ));
    s.with_device(|m, _| m.vanish());
    assert!(matches!(ctl.snapshot(&s, &mut b), Err(Error::Gone)));
}

#[test]
fn stale_or_corrupt_image() {
    for (f, fault) in [
        (Inject::Race, Fault::Changed),
        (Inject::Cpus(9), Fault::Layout),
        (Inject::Ring(u32::MAX), Fault::Layout),
    ] {
        let s = Sim::new(Model::default(), DMA_BASE);
        let mut ctl = Controller::new(s.mmio(), ModelConfig::default().host()).unwrap();
        let mut scratch = [0; SIZE];
        assert!(matches!(
            ctl.snapshot(&s, &mut scratch),
            Err(Error::Invalid(Invalid::State))
        ));
        ctl.start(&s).unwrap();
        s.with_device(|m, _| m.inject(f));
        assert_eq!(ctl.snapshot(&s, &mut scratch).err(), Some(fault.into()));
    }
    let mut b = *Model::default().image();
    b[4..8].copy_from_slice(&(2u32 << 16).to_le_bytes());
    let old = Snapshot::parse(&b, Source::Monitor, features()).unwrap();
    assert_eq!(old.legacy(), Some(b"ready".as_slice()));
    assert!(matches!(
        old.ring(),
        Err(Error::Unsupported(Unsupported::Legacy))
    ));
    b[32..36].fill(0);
    let old = Snapshot::parse(&b, Source::Monitor, features()).unwrap();
    assert_eq!(old.legacy(), Some(b"ready".as_slice()));
    b[4..8].copy_from_slice(&(3u32 << 16).to_le_bytes());
    assert!(Snapshot::parse(&b, Source::Monitor, features()).is_err());
    b[4..8].copy_from_slice(&(2u32 << 16).to_le_bytes());
    b[RING..].fill(b'A');
    assert_eq!(
        Snapshot::parse(&b, Source::Monitor, features())
            .unwrap()
            .legacy()
            .unwrap()
            .len(),
        SIZE - RING
    );
}
#[test]
fn wrap_rollover_and_overrun() {
    for (w, previous) in [(Width::Short, 65535), (Width::Long, u32::MAX)] {
        let ring = Ring::new(w, Cursor { wrap: 0, offset: 2 }, b"ab123456").unwrap();
        let mut p = Cursor {
            wrap: previous,
            offset: 5,
        };
        let mut b = [0; 8];
        let status = ring.read(&mut p, &mut b).unwrap();
        assert_eq!(status.lost, 0);
        assert_eq!(&b[..status.copied], b"456ab");
        assert_eq!(p, ring.end());
        p.wrap = previous;
        assert_eq!(ring.read(&mut p, &mut b).unwrap().copied, 8);
        assert_eq!(&b, b"123456ab");
        p.wrap = previous - 1;
        let over = ring.read(&mut p, &mut b).unwrap();
        assert_eq!(over.lost, 9);
        assert_eq!(&b[..over.copied], b"23456ab");
        assert_eq!(p, ring.end());
    }
}
fn area(n: usize) -> HostDma<Vec<u8>> {
    HostDma::new(vec![0; n], BusAddr(0x1000))
}
#[test]
fn enforce_policy_and_pending_state() {
    let s = world();
    let mut monitor = scm_model::Model::default();
    monitor.status(1);
    monitor.status(2);
    monitor.status(3);
    assert_eq!(
        s.run(Features::query(&mut monitor, &s)),
        Err(Fault::Policy(3).into())
    );
    let profile = features();
    let mut ch = Shared::new(area(profile.application_bytes()), profile)
        .ok()
        .unwrap();
    assert_eq!(
        s.run(ch.export(&mut monitor, &s, Target::Monitor)),
        Err(Unsupported::Plain.into())
    );
    monitor.status(2);
    assert!(s.run(ch.register(&mut monitor, &s)).is_err());
    assert_eq!(ch.state(), Ownership::Free);
    monitor.vanish();
    assert_eq!(s.run(ch.register(&mut monitor, &s)), Err(Error::Gone));
    assert_eq!(ch.state(), Ownership::Pending);
    let mut ch = ch.into_buffer().err().unwrap();
    ch.after_reset(&s);
    assert!(ch.into_buffer().is_ok());
    let protected = Features {
        sealed: true,
        ..profile
    };
    let mut sealed = Shared::new(area(4096), protected).ok().unwrap();
    assert!(matches!(
        sealed.applications(&s, &mut [0; 5]),
        Err(Error::Unsupported(Unsupported::Sealed))
    ));
    let mut monitor = scm_model::Model::default();
    assert_eq!(
        s.run(sealed.export(&mut monitor, &s, Target::Monitor)),
        Err(Fault::Layout.into())
    );
    assert_eq!(sealed.envelope(&mut [0; 512]), Err(Fault::Layout.into()));
    assert_eq!(
        s.run(sealed.export(&mut monitor, &s, Target::Applications)),
        Err(Invalid::Size.into())
    );
}

struct Stall;
impl scm::Scm for Stall {
    type Error = Kind;
    async fn call<H: hw::Hal + ?Sized>(
        &mut self,
        _: &H,
        _: &scm::Request,
    ) -> Result<scm::Reply, Kind> {
        core::future::pending().await
    }
}
#[test]
fn cancellation_pins_area() {
    let s = world();
    let mut endpoint = Stall;
    let mut ch = Shared::new(area(features().application_bytes()), features())
        .ok()
        .unwrap();
    {
        let mut f = pin!(ch.register(&mut endpoint, &s));
        assert!(step(f.as_mut()).is_pending());
    }
    assert_eq!(ch.state(), Ownership::Pending);
    assert!(ch.into_buffer().is_err());
}
#[test]
fn send() {
    let h = NopHal::new();
    let mut m = scm_model::Model::default();
    let mut ch = Shared::new(area(features().application_bytes()), features())
        .ok()
        .unwrap();
    let f = Features::query(&mut m, &h);
    assert_send(&f);
    println!("query {}", size_of_val(&f));
    drop(f);
    let f = ch.register(&mut m, &h);
    assert_send(&f);
    println!("register {}", size_of_val(&f));
    drop(f);
    let f = ch.export(&mut m, &h, Target::Applications);
    assert_send(&f);
    println!("export {}", size_of_val(&f));
}

/// SM4350's own layout: 64 records of 56 bytes from 0x22c to 0x102c.
#[test]
fn many_interrupts() {
    let mut page = [0; 0x3000];
    let header = [
        0x747a_6461,
        0x9_0001,
        8,
        0x28,
        0xa8,
        0x1e8,
        0x22c,
        0x118c,
        0x1e70,
        0x102c,
    ];
    for (i, v) in header.into_iter().enumerate() {
        page[4 * i..4 * i + 4].copy_from_slice(&u32::to_le_bytes(v));
    }
    let features = Features {
        version: 0x140_2000,
        diag: 0x240_1000,
        sealed: false,
    };
    for (count, fits) in [(33u32, true), (64, true), (65, false), (u32::MAX, false)] {
        page[0x228..0x22c].copy_from_slice(&count.to_le_bytes());
        let parsed = Snapshot::parse(&page, Source::Monitor, features);
        assert_eq!(parsed.is_ok(), fits, "{count}");
        if let Ok(p) = parsed {
            p.interrupt(count as u8 - 1).unwrap();
        }
    }
}

/// Firmware that answers the status query can deny direct access without
/// encryption. That must never read as open.
#[test]
fn status_policy() {
    for (status, sealed) in [
        (0, Some(true)),
        (1, Some(true)),
        (2, Some(false)),
        (3, None),
    ] {
        let s = world();
        let mut monitor = scm_model::Model::default();
        for word in [0x140_2000, (9 << 22) | (4 << 12), status] {
            monitor.status(word);
        }
        let found = s.run(Features::query_status(&mut monitor, &s));
        assert_eq!(found.ok().map(|f| f.sealed), sealed, "{status}");
        assert_eq!(monitor.calls[2].command, STATUS);
    }
}

proptest! {
    #[test]
    fn damaged_tables(off in (0usize..10),v in any::<u32>(),len in 0usize..=SIZE) {
        let mut b = *Model::default().image();
        b[4*off..4*off+4].copy_from_slice(&v.to_le_bytes());
        for source in [Source::Monitor,Source::Hypervisor] {
            if let Ok(p)=Snapshot::parse(&b[..len],source,features()){
                let info=p.header();
                prop_assert!(info.cpus<=8);
                for i in 0..info.cpus {p.cpu(i).unwrap();}
                for i in 0..info.interrupts {p.interrupt(i).unwrap();}
                prop_assert!(p.vms().count()<=16);
            }
        }
    }
    #[test]
    fn byte_stream(cap in 1usize..100, count in 0usize..512, limit in 1usize..128){
        let mut ring=vec![0;cap];
        let bytes:Vec<u8>=(0..count).map(|i|i as u8).collect();
        for (i,b) in bytes.iter().enumerate(){ring[i%cap] = *b;}
        let log=Ring::new(Width::Long,Cursor{wrap:(count/cap) as u32,offset:(count%cap) as u32},&ring).unwrap();
        let mut pos=Cursor::default();
        let mut out=vec![0;limit];
        let mut stream=vec![];
        let mut lost=0;
        loop{
            let p=log.read(&mut pos,&mut out).unwrap();
            stream.extend_from_slice(&out[..p.copied]);
            lost+=p.lost;
            if p.remaining==0{break;}
        }
        let expected=if count>cap {count-cap+1}else{0};
        prop_assert_eq!(lost as usize,expected);
        prop_assert_eq!(&stream,&bytes[expected..]);
        prop_assert_eq!(pos,log.end());
    }
}
