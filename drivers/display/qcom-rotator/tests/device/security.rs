//! Ordinary, protected overlay and physical camera domains.
use super::{
    Controller, Error, Fault, Inject, Invalid, Mode, Model, ModelConfig, Power, Queue, State,
    Transfer, VBIF_BASE, Vote, World, alloc, cfg, clean, inject, job, r, world, world_with,
};
use crate::common::private;
use blit::{Address, Engine, Storage};
use core::pin::pin;
use hw::{
    BusAddr, DmaBuffer, Kind, Segment, Window,
    dma::{
        HostDma,
        memory::{Allocation, Protected},
    },
    exec::step,
    testing::ZeroMmio,
    time::us,
};
use scm::{
    display::{Phase, Purpose::Camera},
    memory::{CP_CAMERA_PREVIEW, CP_PIXEL},
};
use scm_model::{
    display::{Bank, Monitor},
    endpoint::Failure,
};
use sim::{SimDma, SimMmio};

type M = SimMmio<Model>;
type D = SimDma<Model>;
type CameraCore = Controller<M, Window<M>, D, 2, Protected<D>, D>;

fn camera(s: &World, frames: [D; 2]) -> (CameraCore, Power) {
    let mut c = Controller::camera(
        s.mmio(),
        Window::new(s.mmio(), VBIF_BASE),
        cfg(),
        frames.map(|d| private(s, d)),
        Some(alloc(s, 64)),
        s.alloc(4096, 4096),
        0x23,
    )
    .unwrap();
    let mut p = Power::default();
    s.run(c.start(s, &mut p)).unwrap();
    s.run(c.reserve(s, &mut p, &[job(1)])).unwrap();
    (c, p)
}
fn open_camera(s: &World) -> (CameraCore, Power) {
    camera(s, core::array::from_fn(|_| s.alloc(256, 256)))
}

#[test]
fn overlay_and_ordinary_jobs_use_disjoint_domains() {
    for (mode, mdss) in [
        (Mode::Direct, 0x6006_0000),
        (Mode::RegisterDma, 0x6006_0000),
        (Mode::RegisterDma, 0x4000_0001),
    ] {
        let s = world_with(ModelConfig {
            mdss,
            ..ModelConfig::default()
        });
        let buffers = [
            Allocation::Protected(private(&s, s.alloc(512, 128))),
            Allocation::Protected(private(&s, s.alloc(512, 128))),
            Allocation::Mapped(alloc(&s, 512)),
            Allocation::Mapped(alloc(&s, 512)),
        ];
        let mut config = cfg();
        config.mode = mode;
        let mut c = Controller::protected(
            s.mmio(),
            Window::new(s.mmio(), VBIF_BASE),
            config,
            buffers,
            Some(alloc(&s, 64)),
        )
        .unwrap();
        let mut p = Power::default();
        s.run(c.start(&s, &mut p)).unwrap();
        s.run(c.reserve(&s, &mut p, &[job(1)])).unwrap();
        assert_eq!(c.camera_phase(), None);
        assert_eq!(
            c.buffers().read(Address::base(0), &mut [0; 1]),
            Err(blit::Error::Protection)
        );
        assert_eq!(
            c.buffers().write(Address::base(1), &[0]),
            Err(blit::Error::Protection)
        );
        let mut public = job(3);
        public.source.storage = Storage::one(2);
        let mut upgrade = job(1);
        upgrade.source.storage = Storage::one(2);
        for mixed in [job(3), upgrade] {
            assert_eq!(
                c.submit(&s, Queue::High, &mixed),
                Err(Error::Invalid(Invalid::Protection))
            );
            assert_eq!(c.pending(), 0);
            assert_eq!(c.buffers().busy(), 0);
        }
        let ticket = c.submit(&s, Queue::High, &job(1)).unwrap();
        if mode == Mode::RegisterDma {
            c.submit(&s, Queue::Low, &public).unwrap();
        }
        assert!(s.run(c.wait(&s)).unwrap().contains(ticket));
        if mode == Mode::Direct {
            s.with_device(|m, _| {
                assert_eq!(m.mdss(r::SSPP_SRC_ADDR_SW_STATUS), 15);
                assert_eq!(m.mdss(r::WB_DST_ADDR_SW_STATUS), 1);
            });
            c.submit(&s, Queue::High, &public).unwrap();
        }
        s.run(c.wait(&s)).unwrap();
        s.with_device(|m, _| {
            let frames = m.frames();
            assert!(frames[0].protected);
            assert_eq!(frames[0].transfer, Transfer::Linear);
            assert!(frames[1..].iter().all(|f| !f.protected));
            if mdss < 0x5000_0000 {
                assert_eq!(frames.len(), 4);
                assert_eq!(frames[1].transfer, Transfer::Stamp(1));
                assert_eq!(frames[3].transfer, Transfer::Stamp(1));
                for pair in m.descriptors().as_chunks::<2>().0 {
                    let total = pair.iter().map(|p| (p.1 >> 14) & 0x3ff).sum::<u32>();
                    assert!(total <= 128);
                }
            } else {
                assert_eq!(frames.len(), 2);
            }
            assert_eq!(m.mdss(r::SSPP_SRC_ADDR_SW_STATUS), 0);
            assert_eq!(m.mdss(r::WB_DST_ADDR_SW_STATUS), 0);
        });
        s.run(c.stop(&s, &mut p)).unwrap();
        clean(&s);
        let (images, scratch) = c.into_buffers();
        assert!(matches!(images[0], Allocation::Protected(_)));
        assert!(scratch.is_some());
    }
}

#[test]
fn physical_preview_grants_and_return_to_pixel() {
    use qcom_secure_buffer::{Config, Controller as Assign, Vm};
    use qcom_secure_buffer_model::Model as Assignments;
    use scm::memory::Region;
    let s = world_with(ModelConfig {
        mdss: 0x6006_0000,
        ..ModelConfig::default()
    });
    let mut pages = core::array::from_fn(|_| s.alloc(4096, 4096));
    pages[0].write_u32_le(0, 0xff03_0201);
    pages[0].sync_for_device(0, 4096);
    let areas = pages.each_ref().map(|d| Region {
        base: d.bus_addr().0,
        size: 4096,
    });
    let cfg = Config::LINUX;
    let host = [cfg.grant(Vm::Host)];
    let grants = [cfg.grant(Vm::CameraPreview)];
    assert_eq!(grants[0].vmid, CP_CAMERA_PREVIEW);
    assert_eq!(grants[0].permissions, scm::memory::RW);
    let mut fw = Assignments::new(&s, &areas, &host);
    let mut grant = Assign::new(s.alloc(4096, 4096), &areas, &host, cfg).unwrap();
    s.run(grant.assign(&mut fw, &s, &grants)).unwrap();
    let (mut c, mut p) = camera(&s, pages);
    let mut mon = Monitor::endpoint(&s);
    let mut bank = Bank::default();
    assert_eq!(
        c.submit(&s, Queue::High, &job(1)),
        Err(Error::Invalid(Invalid::Protection))
    );
    s.run(c.enter_camera(&s, &mut mon, &mut bank)).unwrap();
    assert_eq!(c.camera_phase(), Some(Phase::Active(Camera)));
    assert!(bank.detached);
    assert_eq!(mon.firmware.vmid, CP_CAMERA_PREVIEW);
    assert_eq!(mon.firmware.requests[0].streams, [0x23]);
    let ticket = c.submit(&s, Queue::High, &job(1)).unwrap();
    assert_eq!(
        s.run(c.leave_camera(&s, &mut mon, &mut bank)),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(
        s.run(c.stop(&s, &mut p)),
        Err(Error::Invalid(Invalid::Protection))
    );
    assert!(s.run(c.wait(&s)).unwrap().contains(ticket));
    for (i, r) in areas.iter().enumerate() {
        assert!(!grant.page_accessible(r.base));
        assert_eq!(fw.firmware.grants(i), grants);
    }
    s.with_device(|m, _| assert!(m.frames()[0].protected));
    s.run(c.leave_camera(&s, &mut mon, &mut bank)).unwrap();
    assert_eq!(mon.firmware.vmid, CP_PIXEL);
    assert!(!bank.detached);
    assert_eq!(
        c.submit(&s, Queue::High, &job(1)),
        Err(Error::Invalid(Invalid::Protection))
    );
    s.run(c.stop(&s, &mut p)).unwrap();
    let ([_, output], _, route) = c.into_camera_buffers();
    assert_eq!(route.unwrap().into_buffer().ok().unwrap().len(), 4096);
    s.run(grant.stop(&mut fw, &s)).unwrap();
    assert!(grant.page_accessible(areas[1].base));
    let output = output.into_inner();
    output.sync_for_cpu(0, 4096);
    assert_eq!(output.read_u32_le(0), 0xff01_0203);
    clean(&s);
}

#[test]
fn abandoned_transition_blocks_work_and_can_drain() {
    let s = world();
    let (mut c, mut p) = open_camera(&s);
    let mut mon = Monitor::endpoint(&s);
    let mut bank = Bank::default();
    mon.delay = us(10);
    assert!(step(pin!(c.enter_camera(&s, &mut mon, &mut bank))).is_pending());
    assert_eq!(c.camera_phase(), Some(Phase::Switching(Camera)));
    assert_eq!(
        c.submit(&s, Queue::High, &job(1)),
        Err(Error::Invalid(Invalid::Protection))
    );
    assert_eq!(c.pending(), 0);
    s.run(c.leave_camera(&s, &mut mon, &mut bank)).unwrap();
    s.run(c.enter_camera(&s, &mut mon, &mut bank)).unwrap();
    inject(&s, Inject::Stall(true));
    let t = c.submit(&s, Queue::High, &job(1)).unwrap();
    assert!(matches!(s.run(c.wait(&s)), Err(Error::Timeout { .. })));
    assert!(c.active(t));
    s.run(c.recover(&s, &mut p)).unwrap();
    assert!(!c.active(t));
    assert_eq!(c.camera_phase(), Some(Phase::Active(Camera)));
    c.submit(&s, Queue::High, &job(1)).unwrap();
    mon.failures.push_back(Failure::Lost(Kind::Timeout));
    assert!(matches!(
        s.run(c.stop_camera(&s, &mut p, &mut mon, &mut bank)),
        Err(Error::Device(Fault::Security(_)))
    ));
    assert_eq!(c.state(), State::Stopping);
    assert_eq!(c.pending(), 0);
    assert_eq!(c.camera_phase(), Some(Phase::Returning(Camera)));
    assert!(bank.detached);
    assert_ne!(p.vote, Vote::OFF);
    let resets = s.with_device(|m, _| m.resets());
    s.run(c.stop_camera(&s, &mut p, &mut mon, &mut bank))
        .unwrap();
    assert_eq!(s.with_device(|m, _| m.resets()), resets);
    assert_eq!(c.state(), State::Stopped);
    assert!(!bank.detached);
    assert_eq!(p.vote, Vote::OFF);
}

#[test]
fn removal_does_not_reattach_before_isolation() {
    let s = world();
    let (mut c, mut p) = open_camera(&s);
    let mut mon = Monitor::endpoint(&s);
    let mut bank = Bank::default();
    s.run(c.enter_camera(&s, &mut mon, &mut bank)).unwrap();
    let t = c.submit(&s, Queue::High, &job(1)).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.poll(&s), Err(Error::Gone));
    assert!(c.active(t));
    assert_eq!(
        s.run(c.isolated(&s, &mut p)),
        Err(Error::Invalid(Invalid::Protection))
    );
    assert_eq!(mon.calls.len(), 1);
    mon.firmware.status = 9;
    assert!(
        s.run(c.isolated_camera(&s, &mut p, &mut mon, &mut bank))
            .is_err()
    );
    assert!(bank.detached);
    assert!(c.active(t));
    s.run(c.isolated_camera(&s, &mut p, &mut mon, &mut bank))
        .unwrap();
    assert_eq!(mon.firmware.vmid, CP_PIXEL);
    assert!(!bank.detached);
    assert!(!c.active(t));
    assert_eq!(p.vote, Vote::OFF);
}

#[test]
fn physical_extents_exclude_firmware_dma_and_the_four_gib_boundary() {
    let make = |addr| {
        Controller::camera(
            ZeroMmio,
            ZeroMmio,
            cfg(),
            [Protected::new((), Segment::new(BusAddr(addr), 256))],
            None::<HostDma<[u8; 64]>>,
            HostDma::new([0; 4096], BusAddr(4096)),
            0,
        )
    };
    assert_eq!(make(4096).err(), Some(Error::Invalid(Invalid::Scratch)));
    assert_eq!(make(0).err(), Some(Error::Invalid(Invalid::Protection)));
    assert_eq!(
        make((1 << 32) - 256).err(),
        Some(Error::Invalid(Invalid::Protection))
    );
    assert!(make((1 << 32) - 512).is_ok());
}
