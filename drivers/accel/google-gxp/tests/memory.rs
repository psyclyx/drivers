//! Independent grants and authenticated core placement.
mod common;
use common::{Core, cfg, close, ports, setup, stop, world};
use gcip::image::{Generation, Region, Target};
use gcip_runtime::{Access, Domain, Grant, Lease};
use google_gxp::{
    Boot, Context, Error, Invalid, State, Unsupported,
    wire::{self, Level, SLICE, Shared},
};
use google_gxp_model::fixture::{self, Files};
use hw::{BusAddr, Segment};
use proptest::prelude::*;

fn word(data: &mut [u8], off: usize, value: u32) {
    data[off..off + 4].copy_from_slice(&value.to_le_bytes());
}
fn config(data: &mut [u8], off: usize, value: u32) {
    word(data, Generation::Legacy1.config() + off, value);
}
fn core_elf(address: u32) -> Vec<u8> {
    let mut data = vec![0; 128];
    data[..7].copy_from_slice(b"\x7fELF\x01\x01\x01");
    word(&mut data, 20, 1);
    word(&mut data, 28, 52);
    for (i, v) in [(40, 52u16), (42, 32), (44, 2)] {
        data[i..i + 2].copy_from_slice(&v.to_le_bytes());
    }
    for (pos, value) in [
        (52, 1),
        (56, 120),
        (64, address),
        (68, 4),
        (72, 12),
        (76, 5),
        (84, 1),
        (96, 16),
        (104, 12),
        (108, 6),
    ] {
        word(&mut data, pos, value);
    }
    data[120..124].copy_from_slice(b"data");
    data
}

#[test]
fn authenticated_elf_placement_copies_payload_and_clears_bss() {
    let s = world();
    let config = cfg();
    let buffers = fixture::buffers::<4>(&s, &config, false);
    let core = buffers.memory.cores[1].device();
    let mut files = Files::new(3);
    let mut body = core_elf((core.start() + 256) as u32);
    body.resize(320, 0xff);
    files.cores[1].truncate(4096);
    files.cores[1].extend(&body);
    let mut owner = Core::new(fixture::registers(s.mmio(), true), buffers, config).unwrap();
    let mut p = ports(&s);
    let images = files.parse().unwrap();
    s.run(owner.start(&s, &mut p.services(), &Boot::new(&images)))
        .unwrap();
    s.with_bus(|bus| {
        let mut bytes = [0; 13];
        bus.read(BusAddr(core.start() + 256), &mut bytes);
        assert_eq!(&bytes[..4], b"data");
        assert_eq!(bytes[4..12], [0; 8]);
        assert_eq!(bytes[12], 0xff);
    });
    stop(&s, &mut owner, &mut p);
    let returned = owner.into_buffers();
    assert_eq!(returned.memory.cores[1].device(), core);
}
#[test]
fn unsafe_segment_extents_fail_before_authentication() {
    let region = Region::new(0x1000, 4096).unwrap();
    for (off, value) in [
        (28, u32::MAX),
        (56, u32::MAX),
        (64, 0x0fff),
        (64, 0x1fff),
        (68, 13),
        (72, 8192),
    ] {
        let mut data = core_elf(0x1000);
        word(&mut data, off, value);
        assert_eq!(
            wire::sections(&data, region, |_| Ok(())),
            Err(Invalid::Elf.into())
        );
    }
    let s = world();
    let (mut owner, mut p) = setup(&s);
    let mut files = Files::new(3);
    files.cores[0][4096..4100].copy_from_slice(b"\x7fELF");
    let images = files.parse().unwrap();
    assert_eq!(
        s.run(owner.start(&s, &mut p.services(), &Boot::new(&images))),
        Err(Invalid::Elf.into())
    );
    assert_eq!(owner.state(), State::Attached);
    s.with_device(|m, _| assert_eq!(m.gsa.services.log.len(), 0));
    p.end(&s);
}
#[test]
fn reject_unprotected_manager_sanitizers_and_cross_core_layout_mismatch() {
    for (word, value) in [(32, 2), (204, 1)] {
        let mut files = Files::new(3);
        config(&mut files.manager, word, value);
        assert!(matches!(
            files.parse(),
            Err(Error::Unsupported(Unsupported::Firmware))
        ));
    }
    let s = world();
    let (mut owner, mut p) = setup(&s);
    let mut files = Files::new(3);
    config(&mut files.cores[2], 48, 0x70000);
    let images = files.parse().unwrap();
    assert_eq!(
        s.run(owner.start(&s, &mut p.services(), &Boot::new(&images))),
        Err(Unsupported::Protocol.into())
    );
    assert_eq!(owner.state(), State::Attached);
    p.end(&s);
}
#[test]
fn image_and_client_scratch_require_exact_authorization() {
    let s = world();
    let (mut owner, mut p) = setup(&s);
    let mut files = Files::new(3);
    for (off, value) in [(44, 1), (48, 0x0040_0006), (52, 0x0020_0000)] {
        config(&mut files.manager, off, value);
    }
    for data in &mut files.cores {
        config(data, 232, 1);
        config(data, 236, 0x0004_0801);
    }
    let images = files.parse().unwrap();
    let mut boot = Boot::new(&images);
    assert!(s.run(owner.start(&s, &mut p.services(), &boot)).is_err());
    assert_eq!(owner.state(), State::Attached);
    let grants = [Grant::new(0x0040_0000, 0x0020_0000, 4096, Access::Read).unwrap()];
    boot.grants = &grants;
    s.run(owner.start(&s, &mut p.services(), &boot)).unwrap();
    let fw = Segment::new(BusAddr(0x0040_0000), 4);
    assert_eq!(
        p.power.translate(Domain::Firmware, fw, false),
        Some(0x0020_0000)
    );
    assert_eq!(p.power.translate(Domain::Firmware, fw, true), None);
    let base = Context {
        id: 2,
        cores: 1,
        scratch: &[],
        payload: &[],
    };
    assert!(s.run(owner.open(&s, &mut p.power, base)).is_err());
    assert_eq!(owner.clients().count(), 0);
    let scratch = [Grant::new(0x40000, 0x5_0000_0000, 4096, Access::ReadWrite).unwrap()];
    let client = s
        .run(owner.open(
            &s,
            &mut p.power,
            Context {
                scratch: &scratch,
                ..base
            },
        ))
        .unwrap();
    assert_eq!(
        p.power
            .translate(Domain::Client(2), Segment::new(BusAddr(0x40000), 4), true),
        Some(0x5_0000_0000)
    );
    let second = Context {
        id: 3,
        scratch: &scratch,
        ..base
    };
    assert_eq!(
        s.run(owner.open(&s, &mut p.power, second)),
        Err(Invalid::Memory.into())
    );
    close(&s, &mut owner, &mut p, client);
    stop(&s, &mut owner, &mut p);
}
#[test]
fn no_privileged_payload_aliases_or_dump_over_queue() {
    let s = world();
    let cfg = cfg();
    let buffers = fixture::buffers::<4>(&s, &cfg, false);
    let pa = buffers.memory.cores[0].physical().start();
    let shared = buffers.memory.shared.device().start();
    let mut owner = Core::new(fixture::registers(s.mmio(), true), buffers, cfg).unwrap();
    let mut p = ports(&s);
    let files = Files::new(3);
    let images = files.parse().unwrap();
    let mut boot = Boot::new(&images);
    boot.diagnostics.mcu_dump = Some(Segment::new(BusAddr(shared), 4096));
    assert_eq!(
        s.run(owner.start(&s, &mut p.services(), &boot)),
        Err(Invalid::Memory.into())
    );
    boot.diagnostics.mcu_dump = None;
    s.run(owner.start(&s, &mut p.services(), &boot)).unwrap();
    let payload = [Grant::new(0x80000, pa, 4096, Access::ReadWrite).unwrap()];
    let request = Context {
        id: 1,
        cores: 1,
        scratch: &[],
        payload: &payload,
    };
    assert_eq!(
        s.run(owner.open(&s, &mut p.power, request)),
        Err(Invalid::Memory.into())
    );
    stop(&s, &mut owner, &mut p);
}
#[test]
fn layouts_reject_truncated_overlapping_and_unsplittable_regions() {
    for (off, value) in [
        (28, 1),
        (44, 1),
        (48, 0x10001),
        (52, 2),
        (56, 0x10000),
        (60, 0),
        (60, 4),
    ] {
        let mut files = Files::new(3);
        config(&mut files.cores[0], off, value);
        let images = files.parse().unwrap();
        assert!(Shared::parse(images.core_config()).is_err());
    }
}
#[test]
fn distinct_slices_and_shared_system_permissions() {
    for protocol in [2, 3] {
        let files = Files::new(protocol);
        let images = files.parse().unwrap();
        let layout = Shared::parse(images.core_config()).unwrap();
        let pool = Region::new(0x0020_0000, wire::SHARED).unwrap();
        let mut prev = None;
        for slice in 0..15 {
            let mut lease = Lease::<4>::new(Target::Dsp, Domain::Client(1));
            layout.map(&mut lease, pool, slice).unwrap();
            let grants = lease.grants();
            let first = grants[0];
            assert_eq!(
                first.physical(),
                pool.start() + u64::from(slice) * u64::from(SLICE)
            );
            if let Some(last) = prev {
                assert!(!first.aliases(last));
            }
            prev = Some(first);
            assert_eq!(grants[grants.len() - 2].access(), Access::Read);
            assert_eq!(grants[grants.len() - 1].access(), Access::ReadWrite);
            assert_eq!(layout.context().is_some(), protocol == 2);
        }
    }
}
#[test]
fn invalid_immutable_configuration_touches_no_hardware() {
    let s = world();
    let mut config = cfg();
    config.clients |= 1;
    let buffers = fixture::buffers::<4>(&s, &config, false);
    assert!(matches!(
        Core::new(fixture::registers(s.mmio(), true), buffers, config),
        Err(Error::Invalid(Invalid::Config))
    ));
    assert_eq!(s.records().len(), 0);
}
proptest! {
    #[test]
    fn generated_psm_words(v in any::<u32>()){
        if let Some(level)=Level::decode(v){
            prop_assert_ne!(v&16,0);prop_assert_eq!(v&15,level as u32);
            prop_assert_eq!(level.command(),1+4*(v&15));
        }else{prop_assert!(v&16==0||v&15>3);}
    }
    #[test]
    fn generated_elf_bounds(offset in 0u32..260,extent in 1u32..270,filesz in 1u32..24){
        let mut data=core_elf(0x1000+offset);word(&mut data,68,filesz);word(&mut data,72,extent);
        let r=Region::new(0x1000,256).unwrap();
        let result=wire::sections(&data,r,|_|Ok(()));
        prop_assert_eq!(result.is_ok(),offset+extent<=256&&filesz<=extent&&filesz<=8);
    }
    #[test]
    fn generated_slices_are_disjoint(slice in 0u8..15,merged in any::<bool>()){
        let files=Files::new(if merged{3}else{2});let images=files.parse().unwrap();
        let layout=Shared::parse(images.core_config()).unwrap();
        let pool=Region::new(0x20000,wire::SHARED).unwrap();
        let mut lease=Lease::<4>::new(Target::Dsp,Domain::Client(1));
        layout.map(&mut lease,pool,slice).unwrap();
        prop_assert!(lease.grants().iter().all(|g|g.physical()>=pool.start()&&g.physical()+u64::from(g.bytes())<=pool.end()));
    }
}
