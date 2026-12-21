//! Protected remap, scratch grants, queue geometry and payload exclusions.
mod common;
use common::{Core, cfg, close, context, make, open, ports, setup, stop, work, world};
use gcip::image::{Config as ImageConfig, Region};
use gcip_runtime::{Access, Domain, Grant};
use google_edgetpu::{
    Boot, Error, Invalid, State, Unsupported,
    wire::{self, Layout},
};
use google_edgetpu_model::fixture::{self, Options};
use hw::{BusAddr, Segment};

#[test]
fn staging_is_bounded_by_both_reserved_windows_and_the_authenticated_header() {
    let sim = world();
    let (mut controller, file, mut p) = setup(&sim);
    let image = file.parse().unwrap();
    let config = image.config();
    let address = config.code().unwrap().start();
    sim.run(controller.start(&sim, &mut p.services(), &Boot::new(&image)))
        .unwrap();
    let layout = controller.layout().unwrap();
    assert_eq!(layout.code(), config.code().unwrap());
    assert_eq!(layout.shared().physical(), address + 4096);
    assert_eq!(layout.telemetry().count, 2);
    assert_eq!(
        layout.rings(1).unwrap()[1].addr.0 + 4096,
        layout.pool().start()
    );
    assert_eq!(layout.rings(2), Err(Invalid::Config.into()));
    assert_eq!(layout.physical(layout.code()), Err(Invalid::Memory.into()));
    let first = layout
        .physical(layout.pool().sub(0, 4096).unwrap())
        .unwrap();
    assert_eq!(first.start(), layout.shared().physical() + 16384);
    let a = open(&sim, &mut controller, &mut p, 1);
    for physical in [address, address + 4096, first.start()] {
        let overlap = Grant::new(0x2500_0000, physical, 4096, Access::ReadWrite).unwrap();
        assert_eq!(
            sim.run(controller.open(&sim, &mut p.power, context(2, 7, &[overlap]))),
            Err(Invalid::Memory.into())
        );
    }
    close(&sim, &mut controller, &mut p, a);
    stop(&sim, &mut controller, &mut p);
    let buffers = controller.into_buffers();
    let mut out = [1; 4096];
    buffers.memory.code.snapshot(&sim, 0, &mut out).unwrap();
    assert_eq!(out[..128], [0x59; 128]);
    assert_eq!(out[128..], [0; 4096 - 128]);
    assert_eq!(buffers.memory.shared, layout.shared());
    assert!(buffers.peers.iter().all(Option::is_some));
}

#[test]
fn firmware_only_scratch_and_shared_client_ranges_are_distinct() {
    let sim = world();
    let (mut controller, mut file, mut p) = setup(&sim);
    file.set(44, 2);
    file.set(48, 0x8000_0006);
    file.set(52, 0x4000_0801);
    // The protected mapping is opaque to the runtime.
    file.set(56, 0x8100_0000);
    file.set(60, 0x5000_0801);
    file.set(232, 1);
    file.set(236, 0x7000_0802);
    let image = file.parse().unwrap();
    let scratch = Grant::new(0x7000_0000, 0x4_0000_0000, 8192, Access::ReadWrite).unwrap();
    let fixed = Grant::new(0x8000_0000, 0x1_4000_0000, 4096, Access::Read).unwrap();
    let private = Grant::new(0x8100_0000, 0x1_5000_0000, 4096, Access::ReadWrite).unwrap();
    let wrong = Grant::new(0x8000_0000, 0x1_4000_0000, 4096, Access::ReadWrite).unwrap();
    for grants in [
        &[][..],
        &[scratch, fixed, private],
        &[fixed, scratch],
        &[scratch, wrong],
    ] {
        let mut boot = Boot::new(&image);
        boot.grants = grants;
        assert!(matches!(
            sim.run(controller.start(&sim, &mut p.services(), &boot)),
            Err(Error::Invalid(_))
        ));
        assert!(p.power.idle());
        assert_eq!(controller.state(), State::Attached);
    }
    let mut boot = Boot::new(&image);
    let grants = [scratch, fixed];
    boot.grants = &grants;
    sim.run(controller.start(&sim, &mut p.services(), &boot))
        .unwrap();
    let a = open(&sim, &mut controller, &mut p, 1);
    let b = open(&sim, &mut controller, &mut p, 2);
    let lookup = |domain, grant: Grant, write| {
        p.power
            .translate(domain, Segment::new(BusAddr(grant.device()), 1), write)
    };
    assert_eq!(
        lookup(Domain::Firmware, scratch, true),
        Some(scratch.physical())
    );
    assert_eq!(lookup(Domain::Firmware, fixed, false), None);
    for id in [1, 2] {
        assert_eq!(
            lookup(Domain::Client(id), fixed, false),
            Some(fixed.physical())
        );
        assert_eq!(lookup(Domain::Client(id), fixed, true), None);
        assert_eq!(lookup(Domain::Client(id), scratch, false), None);
        assert_eq!(lookup(Domain::Client(id), private, false), None);
    }
    let mut task = work();
    task.command.buffers = Some(Segment::new(BusAddr(fixed.device()), 32));
    assert_eq!(
        controller.submit(&sim, a, task),
        Err(Invalid::Memory.into())
    );
    assert_eq!(
        sim.run(controller.open(&sim, &mut p.power, context(3, 9, &[scratch]))),
        Err(Invalid::Capacity.into())
    );
    close(&sim, &mut controller, &mut p, a);
    assert_eq!(
        sim.run(controller.open(&sim, &mut p.power, context(3, 9, &[scratch]))),
        Err(Invalid::Memory.into())
    );
    close(&sim, &mut controller, &mut p, b);
    stop(&sim, &mut controller, &mut p);
}

#[test]
fn invalid_firmware_windows_fail_before_any_acquisition() {
    for (offset, value) in [
        (0, 0),
        (8, 4097),
        (32, 2),
        (36, 1),
        (196, 4096),
        (200, 0x0001_0103),
        (204, 1),
        (224, 1),
        (228, 16384),
    ] {
        let sim = world();
        let (mut controller, mut file, mut p) = setup(&sim);
        file.set(offset, value);
        let image = file.parse().unwrap();
        let err = sim
            .run(controller.start(&sim, &mut p.services(), &Boot::new(&image)))
            .unwrap_err();
        if offset == 32 || offset == 204 {
            assert_eq!(err, Unsupported::Firmware.into());
        }
        assert_eq!(controller.state(), State::Attached);
        assert!(p.power.idle());
        sim.with_device(|m, _| {
            assert_eq!(
                m.gsa.services.log,
                [] as [(gsa::Image, std::vec::Vec<u8>); 0]
            );
        });
        p.end(&sim);
    }
}

#[test]
fn implicit_image_layout_and_reserved_secure_region() {
    let sim = world();
    let (_, mut file) = make(&sim, sim.mmio(), &cfg(), Options::default());
    file.set(196, 0);
    file.set(200, 0);
    file.set(224, 0);
    file.set(228, 0);
    let start = file.parse().unwrap().config().code().unwrap().start();
    let end = start + 2 * u64::from(wire::DEFAULT_LIMIT);
    file.set(36, end as u32);
    file.set(40, 4096);
    let image = file.parse().unwrap();
    let cfg = image.config();
    let layout = Layout::parse(cfg, 0x4000_0000).unwrap();
    assert_eq!(layout.code().bytes(), wire::DEFAULT_LIMIT);
    assert_eq!(layout.shared().bytes(), wire::DEFAULT_LIMIT);
    assert_eq!(layout.shared().device(), 0x4010_0000);
    assert_eq!(layout.telemetry(), wire::DEFAULT_TELEMETRY);
    assert_eq!(layout.secure(), Some(Region::new(end, 4096).unwrap()));
    for address in [0, 1, 0x4000_0001, 0xfff0_0000, 1 << 32, u64::MAX] {
        assert!(Layout::parse(cfg, address).is_err());
    }
    let mut raw = *cfg.bytes();
    raw[36..40].copy_from_slice(&((end - 4096) as u32).to_le_bytes());
    assert!(Layout::parse(&ImageConfig::parse(raw).unwrap(), 0x4000_0000).is_err());
}

#[test]
fn peer_geometry_and_availability_are_checked_before_publication() {
    let sim = world();
    let config = cfg();
    let options = Options {
        telemetry: 1,
        hardware: false,
        peers: 5,
    };
    let (mut buffers, file) = fixture::buffers::<12>(&sim, &config, options);
    buffers.peers[2].as_mut().unwrap().profile.priority = 5;
    let mut controller = Core::new(fixture::registers(sim.mmio(), 5), buffers, config).unwrap();
    let mut p = ports(&sim);
    sim.run(controller.start(&sim, &mut p.services(), &Boot::new(&file.parse().unwrap())))
        .unwrap();
    assert_eq!(
        controller.hardware_trace(&sim, &mut [0; 32]),
        Err(Invalid::Config.into())
    );
    let a = open(&sim, &mut controller, &mut p, 1);
    for mask in [2, 5, 7] {
        assert_eq!(
            sim.run(controller.connect(&sim, &mut p.power, a, mask)),
            Err(Invalid::Peer.into())
        );
    }
    let link = sim
        .run(controller.connect(&sim, &mut p.power, a, 4))
        .unwrap();
    let q = link.queue(2).unwrap();
    let [cmd, rsp] = q.grants(0xffff_e000).unwrap();
    assert_eq!(cmd.bytes(), 4096);
    assert_eq!(cmd.access(), Access::ReadWrite);
    assert_eq!(rsp.device(), 0xffff_f000);
    assert_eq!(rsp.access(), Access::Read);
    for address in [0, 1, 0xfffe_ffff, 0xffff_f000, 1 << 32, u64::MAX] {
        assert!(q.grants(address).is_err());
    }
    sim.run(controller.disconnect(&sim, &mut p.power, a))
        .unwrap();
    close(&sim, &mut controller, &mut p, a);
    stop(&sim, &mut controller, &mut p);
}

#[test]
fn malformed_arena_geometry_is_never_installed() {
    let sim = world();
    for change in 0..6 {
        let mut config = cfg();
        let (mut buffers, file) = fixture::buffers::<12>(&sim, &config, Options::default());
        let mut views = fixture::registers(sim.mmio(), 7);
        match change {
            0 => views.peers[1] = None,
            1 => buffers.peers[0].as_mut().unwrap().profile.command.bytes = 4097,
            2 => config.clients |= 1,
            3 => config.privileged |= 0x8000,
            4 => buffers.telemetry.swap(0, 1),
            _ => buffers.user = sim.alloc(65536, 4096),
        }
        let result = Core::new(views, buffers, config);
        if change < 4 {
            assert!(matches!(result, Err(Error::Invalid(_))));
        } else {
            let mut controller = result.unwrap();
            let mut p = ports(&sim);
            assert_eq!(
                sim.run(controller.start(
                    &sim,
                    &mut p.services(),
                    &Boot::new(&file.parse().unwrap())
                )),
                Err(Invalid::Memory.into())
            );
            assert_eq!(controller.state(), State::Attached);
            p.end(&sim);
        }
    }
}

use proptest::prelude::*;
proptest! {
    #[test]
    fn telemetry_partitions_the_shared_region(count in 1u8..3, log in 0..=5u32, trace in 0..=5u32, extra in 1..256u32){
        let sim=world();
        let (_,mut file)=make(&sim,sim.mmio(),&cfg(),Options::default());
        let logs=1<<log;
        let traces=1<<trace;
        let prefix=(logs+traces)*u32::from(count);
        file.set(200,u32::from(count)|(logs<<8)|(traces<<16));
        file.set(228,(prefix+extra)*4096);
        let image=file.parse().unwrap();
        let layout=Layout::parse(image.config(),0x1000).unwrap();
        let mut pos=layout.shared().device();
        for i in 0..usize::from(count){
            let [a,b]=layout.rings(i).unwrap();
            prop_assert_eq!(a.addr.0,pos);
            prop_assert_eq!(a.len,logs*4096);
            pos+=u64::from(a.len);
            prop_assert_eq!(b.addr.0,pos);
            prop_assert_eq!(b.len,traces*4096);
            pos+=u64::from(b.len);
        }
        prop_assert_eq!(pos,layout.pool().start());
        prop_assert_eq!(layout.pool().bytes(),extra*4096);
    }
    #[test]
    fn peer_queue_capacity_is_whole_entries(bytes in 64..65536u32,stride in 1..256u32){
        let q=wire::Queue{bytes,stride};
        let span=q.allocation().unwrap();
        let profile=wire::PeerProfile{command:q,response:q,priority:4,automatic:true};
        let a=Region::new(0x20000,span).unwrap();
        let b=Region::new(0x40000,span).unwrap();
        if let Ok(peer)=profile.bind(a,b){
            prop_assert_eq!(peer.command.entries(),bytes/stride);
            prop_assert_eq!(peer.response.segment().len,bytes);
        }
        prop_assert!(profile.bind(a,a).is_err());
    }
    #[test]
    fn pll_readback_ignores_other_fields(bits in any::<u32>(),factor in 0..1024u32){
        let observed=wire::Rate::decode((bits&!0x03ff_0000)|(factor<<16));
        prop_assert_eq!(observed.is_some(),[221,222,153,174,206,130,182].contains(&factor));
    }
}
