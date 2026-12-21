//! Protected source selection and direct bank interlocks.
use core::pin::pin;
use fb::{Format as Rgb, Geometry};
use hw::{
    BusAddr, DmaBuffer, Kind, Segment, Window,
    dma::memory::{Allocation, Protected},
    exec::step,
    time::us,
};
use qcom_sde::{
    Config, Controller, Domain, Error, Fault, Frame, Invalid, Pipe, Plane, State, Tap, Tear, Wait,
    color::Profile,
    regs as r,
    security::{UI_STAGE, restore_rotator_sid},
};
use qcom_sde_model::{BUS, Display, Stall, Violation};
use scanout::{Format, Image, Layer, Plane as Map, Rect};
use scm::{
    display::{
        Phase,
        Purpose::{Camera, Ui},
    },
    memory::{CP_CAMERA_PREVIEW, CP_PIXEL, CP_SEC_DISPLAY},
};
use scm_model::{
    display::{Bank, Monitor},
    endpoint::Failure,
};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

type World = Sim<Display>;
type D = SimDma<Display>;
type M = SimMmio<Display>;
type Screen = Controller<M, Window<M>, D>;
const DENIED: Error = Error::Invalid(Invalid::Protection);
fn world() -> World {
    Sim::new(Display::default(), DMA_BASE)
}
fn screen(s: &World, cmd: bool) -> Screen {
    let mut cfg = Config::new(dsi_model::LINK, 0);
    if cmd {
        cfg.link.traffic = dsi::Traffic::Command;
        cfg.tear = Some(Tear::new(19_200_000, 2));
    }
    let mut c = Controller::with_streams(
        s.mmio(),
        Window::new(s.mmio(), BUS),
        cfg,
        s.alloc(4096, 4096),
        &[0x33, 0x2200],
    )
    .unwrap();
    s.run(c.reset(s)).unwrap();
    c.configure(s).unwrap();
    c
}
fn window(d: &D) -> Segment {
    Segment::new(d.bus_addr(), d.len() as u32)
}
fn image(data: Segment) -> Layer {
    Layer::full(Image::rgb(
        Geometry::new(4, 4, 16, Rgb::Argb8888).unwrap(),
        data,
    ))
}
fn mapped(s: &World, protected: bool, color: u32) -> D {
    let mut d = s.alloc(64, 64);
    d.write_u32_le(0, color);
    d.sync_for_device(0, 64);
    s.with_device(|m, _| m.map(&d, protected)).unwrap();
    d
}
fn protect(d: D) -> Protected<D> {
    let segment = window(&d);
    Protected::new(d, segment)
}
fn clean(s: &World) {
    s.with_device(|m, _| assert_eq!(m.violations(), []));
}

#[test]
fn protected_and_public_rectangles_share_one_pipe() {
    let s = world();
    let mut c = screen(&s, false);
    let secure = mapped(&s, true, 0xff12_3456);
    let public = mapped(&s, false, 0xff98_7654);
    let a = image(window(&secure));
    let mut b = image(window(&public));
    b.dst = Rect::new(4, 0, 4, 4);
    let storage = [
        Allocation::Protected(protect(secure)),
        Allocation::Mapped(public),
    ];
    let profile = Profile {
        histogram: true,
        ..Profile::default()
    };
    s.run(c.commit_color(&s, &Frame::BLACK, &profile)).unwrap();
    let status = r::SSPP_SRC_ADDR_SW_STATUS.at(1, 0x20000);
    s.with_device(|m, _| m.set(status, 0x100));
    let left = Plane::new(Pipe::Dma, &a, 0);
    let right = Plane::new(Pipe::Dma, &b, 1);
    for (planes, bits) in [([left, right], 5), ([right, left], 10)] {
        let frame = Frame {
            planes: &planes,
            ..Frame::BLACK
        };
        assert_eq!(
            c.submit_protected(&s, &frame, Domain::Pixel, &storage, Some(&profile)),
            Err(DENIED)
        );
        c.submit_protected(&s, &frame, Domain::Pixel, &storage, None)
            .unwrap();
        assert_eq!(s.run(c.crc(&s, Tap::Mixer)), Err(DENIED));
        s.run(c.finish(&s)).unwrap();
        assert_eq!(c.read_histogram(&mut [0; 256]), Err(DENIED));
        s.with_device(|m, cx| {
            assert_eq!(m.active(status), 0x100 | bits);
            assert_eq!(m.active(r::PA_OPMODE) & (1 << 16), 0);
            assert_eq!(m.sample(cx, 0, 0), Some(0x12_3456));
            assert_eq!(m.sample(cx, 4, 0), Some(0x98_7654));
        });
    }
    c.submit(&s, &Frame::BLACK).unwrap();
    assert_eq!(s.run(c.crc(&s, Tap::Interface)), Err(DENIED));
    s.run(c.finish(&s)).unwrap();
    assert_eq!(s.with_device(|m, _| m.active(status)), 0x100);
    s.run(c.commit_color(&s, &Frame::BLACK, &profile)).unwrap();
    assert!(c.read_histogram(&mut [0; 256]).unwrap());
    s.run(c.stop(&s)).unwrap();
    clean(&s);
}

#[test]
fn mappings_validate_all_components_before_programming() {
    let s = world();
    let mut c = screen(&s, false);
    let y = mapped(&s, true, 0);
    let uv = mapped(&s, false, 0);
    let image = Image {
        width: 8,
        height: 8,
        format: Format::Nv12,
        planes: [
            Map::new(window(&y), 8),
            Map::new(window(&uv), 8),
            Map::EMPTY,
            Map::EMPTY,
        ],
    };
    let l = Layer::full(image);
    let planes = [Plane::new(Pipe::Vig, &l, 0)];
    let frame = Frame {
        planes: &planes,
        ..Frame::BLACK
    };
    frame.validate(c.timing().bounds).unwrap();
    let storage = [Allocation::Protected(protect(y)), Allocation::Mapped(uv)];
    let count = s.records().len();
    for table in [&storage[..], &storage[..1], &storage[1..], &[]] {
        assert_eq!(
            c.submit_protected(&s, &frame, Domain::Pixel, table, None),
            Err(DENIED)
        );
    }
    let first = l.image.planes[0].data;
    let second = l.image.planes[1].data;
    for invalid in [
        [first, first, second],
        [first, Segment::new(first.addr, 1), second],
        [first, Segment::new(second.addr, 32), second],
        [first, Segment::new(BusAddr(u64::MAX - 1), 3), second],
    ] {
        let table = invalid.map(|s| Protected::new((), s));
        assert_eq!(
            c.submit_protected(&s, &frame, Domain::Pixel, &table, None),
            Err(DENIED)
        );
    }
    assert_eq!(s.records().len(), count);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn model_rejects_unprotected_fetch_of_secure_page() {
    let s = world();
    let mut c = screen(&s, false);
    let d = mapped(&s, true, 0);
    let l = image(window(&d));
    let frame = Frame {
        planes: &[Plane::new(Pipe::Vig, &l, 0)],
        ..Frame::BLACK
    };
    assert_eq!(
        s.run(c.commit(&s, &frame)),
        Err(Error::Device(Fault::Underrun))
    );
    assert_eq!(c.state(), State::Failed);
    s.with_device(|m, _| assert_eq!(m.violations(), [Violation::Mapping]));
    s.run(c.recover(&s)).unwrap();
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn camera_domains_and_black_boundary_on_return() {
    let s = world();
    let mut c = screen(&s, false);
    let mut mon = Monitor::endpoint(&s);
    let mut bank = Bank::default();
    let d = mapped(&s, true, 0xff99_8833);
    let l = image(window(&d));
    let storage = [protect(d)];
    let frame = Frame {
        planes: &[Plane::new(Pipe::Vig, &l, 0)],
        ..Frame::BLACK
    };
    assert_eq!(
        c.submit_protected(&s, &frame, Domain::Camera, &storage, None),
        Err(DENIED)
    );
    s.run(c.enter_direct(&s, &mut mon, &mut bank, Camera))
        .unwrap();
    assert!(!c.ui_guarded());
    assert_eq!(mon.firmware.vmid, CP_CAMERA_PREVIEW);
    let scratch = Segment::new(BusAddr(mon.calls[0].words()[1]), 4096);
    let alias = image(scratch);
    let illegal = Frame {
        planes: &[Plane::new(Pipe::Dma, &alias, 0)],
        ..Frame::BLACK
    };
    assert_eq!(
        c.submit_protected(
            &s,
            &illegal,
            Domain::Camera,
            &[Protected::new((), scratch)],
            None
        ),
        Err(DENIED)
    );
    assert_eq!(
        c.submit_protected(&s, &frame, Domain::Pixel, &storage, None),
        Err(DENIED)
    );
    assert_eq!(
        s.run(c.enter_direct(&s, &mut mon, &mut bank, Ui)),
        Err(DENIED)
    );
    s.run(c.commit_protected(&s, &frame, Domain::Camera, &storage, None))
        .unwrap();
    s.with_device(|m, cx| {
        assert_eq!(m.sample(cx, 0, 0), Some(0x99_8833));
        assert_eq!(m.active(r::SSPP_SRC_ADDR_SW_STATUS), 15);
        m.inject(Some(Stall::Frame));
    });
    assert!(step(pin!(c.leave_direct(&s, &mut mon, &mut bank))).is_pending());
    assert!(c.pending());
    assert_eq!(mon.calls.len(), 1);
    assert!(bank.detached);
    s.with_device(|m, _| {
        m.inject(None);
        m.complete();
    });
    s.run(c.leave_direct(&s, &mut mon, &mut bank)).unwrap();
    assert_eq!(mon.firmware.vmid, CP_PIXEL);
    s.with_device(|m, cx| {
        assert_eq!(m.sample(cx, 0, 0), Some(0));
        assert_eq!(m.active(r::CTL_FETCH_PIPE_ACTIVE), 0);
        assert_eq!(m.active(r::SSPP_SRC_ADDR_SW_STATUS), 0);
        assert_eq!(m.reg(r::INTF_FRAME_COUNT), 2);
    });
    s.run(c.stop(&s)).unwrap();
    clean(&s);
}

#[test]
fn trusted_ui_halts_clients_interlocks_capture_and_returns_grant() {
    use qcom_secure_buffer::{Config as Policy, Controller as Assign, Vm};
    use qcom_secure_buffer_model::Model as Firmware;
    use scm::memory::Region;
    for command in [false, true] {
        let s = world();
        let mut c = screen(&s, command);
        let sid = Window::new(s.mmio(), 0x84000);
        restore_rotator_sid(&s, &sid);
        let mut mon = Monitor::endpoint(&s);
        let mut bank = Bank::default();
        let mut d = s.alloc(4096, 4096);
        d.write_u32_le(0, 0xff20_4080);
        d.sync_for_device(0, 4096);
        s.with_device(|m, _| m.map(&d, true)).unwrap();
        let config = Policy::LINUX;
        let host = [config.grant(Vm::Host)];
        let ui = [config.grant(Vm::Display)];
        let regions = [Region {
            base: d.bus_addr().0,
            size: 4096,
        }];
        let mut firmware = Firmware::new(&s, &regions, &host);
        let mut assignment = Assign::new(s.alloc(4096, 4096), &regions, &host, config).unwrap();
        s.run(assignment.assign(&mut firmware, &s, &ui)).unwrap();
        assert_eq!(firmware.firmware.grants(0), ui);
        assert_eq!(ui[0].permissions, scm::memory::READ);
        let layer = image(window(&d));
        let storage = [protect(d)];
        let dim = [qcom_sde::Fill {
            stage: 1,
            color: qcom_sde::Color::BLACK,
            rect: c.timing().bounds,
            exterior: false,
        }];
        let frame = Frame {
            planes: &[Plane::new(Pipe::Dma, &layer, UI_STAGE)],
            fills: if command { &dim } else { &[] },
            ..Frame::BLACK
        };
        let halt = r::VBIF_XIN_HALT_CTRL0.at(1, BUS);
        s.with_device(|m, _| {
            assert_eq!(m.reg(r::MDP_SID_ROT_RD.at(1, 0x84000)), 0x1c);
            assert_eq!(m.reg(r::MDP_SID_ROT_WR.at(1, 0x84000)), 0x1c);
            m.set(halt, 0x480);
        });
        s.run(c.enter_direct(&s, &mut mon, &mut bank, Ui)).unwrap();
        assert!(c.ui_guarded());
        assert!(bank.detached);
        assert_eq!(c.stream_phase(), Some(Phase::Active(Ui)));
        assert_eq!(mon.firmware.vmid, CP_SEC_DISPLAY);
        assert_eq!(mon.firmware.requests[0].streams, [0x33, 0x2200]);
        assert_eq!(&mon.calls[0].words()[2..4], &[8, 0x11]);
        assert_eq!(s.run(c.stop(&s)), Err(DENIED));
        assert_eq!(c.submit(&s, &frame), Err(DENIED));
        for invalid in [
            Plane::new(Pipe::Dma, &layer, 0),
            Plane::new(Pipe::Vig, &layer, UI_STAGE),
        ] {
            let bad = Frame {
                planes: &[invalid],
                ..Frame::BLACK
            };
            assert_eq!(
                c.submit_protected(&s, &bad, Domain::Ui, &storage, None),
                Err(DENIED)
            );
        }
        c.signature(&s, Tap::Mixer, 0);
        s.with_device(|m, _| {
            assert_eq!(m.reg(r::LM_MISR_CTRL), 0x8000_0101);
            assert_eq!(m.reg(halt), 0xc81);
            assert_eq!(m.active(r::CTL_FETCH_PIPE_ACTIVE), 0);
        });
        s.run(c.commit_protected(&s, &frame, Domain::Ui, &storage, None))
            .unwrap();
        assert_eq!(s.run(c.crc(&s, Tap::Mixer)), Err(DENIED));
        s.with_device(|m, cx| {
            assert_eq!(m.active(r::CTL_LAYER) >> 18 & 7, 4);
            assert_eq!(m.sample(cx, 0, 0), Some(0x20_4080));
            assert_eq!(m.active(r::SSPP_SRC_ADDR_SW_STATUS.at(1, 0x20000)), 15);
        });
        assert!(!assignment.page_accessible(regions[0].base));
        s.run(c.leave_direct(&s, &mut mon, &mut bank)).unwrap();
        assert_eq!(bank.changes, [false, true]);
        assert_eq!(mon.firmware.vmid, CP_PIXEL);
        assert!(!c.ui_guarded());
        s.with_device(|m, _| {
            assert_eq!(m.reg(halt), 0x480);
            assert_eq!(m.reg(r::LM_MISR_CTRL), 0);
            assert_eq!(m.reg(r::INTF_FRAME_COUNT), 3);
        });
        s.run(assignment.stop(&mut firmware, &s)).unwrap();
        assert!(assignment.page_accessible(regions[0].base));
        s.run(c.stop(&s)).unwrap();
        assert!(c.into_buffers().2.unwrap().into_buffer().is_ok());
        clean(&s);
    }
}

#[path = "security/recovery.rs"]
mod recovery;

#[test]
fn direct_futures() {
    use hw::{
        NopHal,
        dma::HostDma,
        testing::{ZeroMmio, assert_send},
    };
    fn measure(f: impl Future + Send) -> usize {
        assert_send(&f);
        let bytes = size_of_val(&f);
        drop(f);
        bytes
    }
    let h = NopHal;
    let mut c = Controller::with_streams(
        ZeroMmio,
        ZeroMmio,
        Config::new(dsi_model::LINK, 0),
        HostDma::new([0; 4], BusAddr(4096)),
        &[1],
    )
    .unwrap();
    let mut mon = scm_model::Model::default();
    let mut bank = Bank::default();
    let storage = [Protected::new((), Segment::new(BusAddr(8192), 4096))];
    let sizes = [
        measure(c.enter_direct(&h, &mut mon, &mut bank, Ui)),
        measure(c.commit_protected(&h, &Frame::BLACK, Domain::Ui, &storage, None)),
        measure(c.leave_direct(&h, &mut mon, &mut bank)),
        measure(c.stop_direct(&h, &mut mon, &mut bank)),
    ];
    eprintln!("secure futures {sizes:?}");
    assert!(sizes.iter().all(|&n| n < 4096));
}
