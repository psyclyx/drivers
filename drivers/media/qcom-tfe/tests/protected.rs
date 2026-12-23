//! Stage-two camera writes with independently managed metadata.
mod common;
#[path = "protected/loan.rs"]
mod loan;

use common::{cfg, dual, world};
use csi2::{Lanes, Link, PacketId, Phy, Raw, frame};
use hw::{
    BusAddr, DmaBuffer, Segment, Window,
    dma::memory::{Memory, Protected},
    time::us,
};
use qcom_csid as csid;
use qcom_csid_model as decoder;
use qcom_csiphy as phy;
use qcom_csiphy_model::{PhyModel, secure::Monitor};
use qcom_tfe::{
    Config, Controller, Format, Invalid, Layout, Path, Paths, Port, Sampling, Stream,
    arena::Secure,
    dual::{Controller as Pair, Side},
    regs,
};
use qcom_tfe_model::{Payload, SIZE};
use scm::{Mode, memory::Region};
use scm_model::endpoint::Endpoint;
use sim::{DMA_BASE, Sim};

/// What each slot takes, however little is in it.
const SLOT: usize = Layout::GRAIN;
const EMPTY: [Region; 1] = [Region { base: 0, size: 0 }];

#[test]
fn protected_receiver_to_secure_images_and_ordinary_statistics() {
    let s = world();
    let cfg = cfg();
    let layout = cfg.secure_layout().unwrap();
    assert_eq!(
        (layout.protected_bytes(), layout.mapped_bytes()),
        (4 * SLOT, 4 * SLOT)
    );
    let mut regions = EMPTY;
    let image = loan::assign(&s, &mut regions);
    let physical = image.iova();
    let metadata = s.alloc(layout.mapped_bytes(), 64);
    let stats = metadata.bus_addr();
    s.with_device(|m, _| {
        m.map_protected(Segment::new(physical, loan::BYTES as u32));
        m.protect_images(true);
        m.map(&metadata);
    });
    let memory = Secure::new(image).with_metadata(metadata);
    let mut c = Controller::secure(s.mmio(), memory, cfg).ok().unwrap();
    s.run(c.start(&s)).unwrap();

    let lanes = Lanes::new(Phy::Dphy, &[1, 0]).unwrap();
    let link = Link::new(lanes, 1_200_000_000).unwrap();
    let input = phy::Input::from_link(link, 19).unwrap();
    let p = Sim::new(
        PhyModel::new(qcom_csiphy_model::ModelConfig::default()),
        DMA_BASE,
    );
    let mut fw = Endpoint::<_, Monitor>::new(&p).with_mode(Mode::Standard);
    let mut source = phy::secure::Protected::new(p.mmio(), phy::Config::new(input), 2, 1).unwrap();
    let id = PacketId::new(1, Raw::Bits10.dt()).unwrap();
    let rx = Sim::new(
        decoder::CsidModel::new(decoder::ModelConfig::default()),
        DMA_BASE,
    );
    let route = csid::Config::new(2, lanes)
        .route(
            csid::Path::Ipp,
            csid::Route::new(
                id,
                csid::Output::Pixels {
                    crop: None,
                    mode: csid::Mode::Local,
                },
            ),
        )
        .route(csid::Path::Rdi0, csid::Route::new(id, csid::Output::Packed));
    let mut sink = csid::Controller::new(rx.mmio(), route).unwrap();
    let layout = frame::Layout {
        lanes,
        id,
        rows: 2,
        word_count: 10,
        markers: true,
    };
    let mut wire = vec![0; layout.encoded_bytes().unwrap()];
    let mut slots = [0usize; 2];
    let mut payload = [[0u8; 20]; 2];

    let active = Paths::CAMIF | Paths::RDI0;
    let frames = [c.submit(&s, active).unwrap(), c.submit(&s, active).unwrap()];
    rx.run(sink.start(&rx)).unwrap();
    p.run(source.activate(&p, &mut fw, 1)).unwrap();
    assert_eq!(fw.firmware.held(), 0x18_0000);
    assert!(p.with_device(|m, _| m.accepts(link, 19)));
    for (i, f) in frames.into_iter().enumerate() {
        let samples = core::array::from_fn::<_, 16, _>(|j| (i * 250 + j * 33) as u16);
        Raw::Bits10.pack_wire(&samples, &mut payload[i]).unwrap();
        layout.write(1 + i as u16, &payload[i], &mut wire).unwrap();
        let [Some(pixel), Some(raw), None, None] = rx
            .with_device(|m, _| m.receive(2, lanes, id, &wire, [13, 31]))
            .unwrap()
        else {
            panic!("decoder routing")
        };
        let pixels = pixel
            .bytes
            .as_chunks::<2>()
            .0
            .iter()
            .map(|p| u16::from_le_bytes(*p))
            .collect::<Vec<_>>();
        assert_eq!(pixels, samples);
        s.with_device(|m, cx| {
            let stats = [
                Payload {
                    port: Port::Tintless,
                    rows: 1,
                    bytes: &[7; 16],
                },
                Payload {
                    port: Port::Histogram,
                    rows: 1,
                    bytes: &[9; 32],
                },
            ];
            assert_eq!(m.pixels(cx, &pixels, &stats).written, 0x0d);
            assert_eq!(
                m.capture(
                    cx,
                    Path::Rdi0,
                    &[Payload {
                        port: Port::Rdi0,
                        rows: 2,
                        bytes: &raw.bytes
                    }]
                )
                .written,
                0x80
            );
        });
        s.run(c.wait(&s, f)).unwrap();
        let offset = usize::from(f.tag()) * SLOT;
        slots[i] = offset;
        for (port, at) in [(Port::Full, offset), (Port::Rdi0, offset + 64)] {
            assert_eq!(c.plane(&s, f, port).unwrap().addr.0, physical.0 + at as u64);
            assert_eq!(
                c.read(&s, f, port, 0, &mut [0]),
                Err(Invalid::Protection.into())
            );
            assert_eq!(c.view(&s, f, port).err(), Some(Invalid::Protection.into()));
        }
        assert_eq!(
            c.protected_view(&s, f, Port::Histogram).err(),
            Some(Invalid::Protection.into())
        );
        let borrowed = c.protected_view(&s, f, Port::Full).unwrap();
        assert_eq!(borrowed.iova().0, physical.0 + offset as u64);
        assert_eq!(borrowed.bytes(), 32);
        let mut result = [0; 16];
        c.read(&s, f, Port::Tintless, 0, &mut result).unwrap();
        assert_eq!(result, [7; 16]);
        let view = c.view(&s, f, Port::Histogram).unwrap();
        assert_eq!(view.bus_addr().0, stats.0 + offset as u64 + 64);
        view.read_bytes(0, &mut result);
        assert_eq!(result, [9; 16]);
        c.release(f).unwrap();
    }
    p.run(source.stop(&p, &mut fw)).unwrap();
    rx.run(sink.stop(&rx)).unwrap();
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| {
        m.unmap_all();
        m.protect_images(false);
    });
    let image = c.into_buffers().images.into_inner().reclaim();
    for (slot, raw) in slots.into_iter().zip(payload) {
        for base in [slot, slot + 64] {
            assert_eq!(image[base..base + 10], raw[..10]);
            assert_eq!(image[base + 16..base + 26], raw[10..]);
            assert_eq!(image[base + 10..base + 16], [0; 6]);
        }
    }
    assert_eq!(fw.firmware.held(), 0);
}

#[test]
fn dual_protected_pixels_and_separate_statistics_survive_partial_completion() {
    let s = dual::world();
    let cfg = dual::pair(Sampling::EVERY);
    let layout = cfg.secure_layout().unwrap();
    let mut regions = EMPTY;
    let image = loan::assign(&s, &mut regions);
    let physical = image.iova();
    let meta = s.alloc(layout.left.mapped_bytes(), 64);
    s.with_device(|m, _| {
        m.map_protected(Segment::new(physical, loan::BYTES as u32));
        m.protect_images(true);
        m.map(&meta);
    });
    assert_eq!(layout.left.protected_bytes(), 4 * SLOT);
    assert_eq!(layout.left.mapped_bytes(), 4 * 2 * SLOT);
    let mut c = Pair::secure(
        Window::new(s.mmio(), 0),
        Window::new(s.mmio(), SIZE),
        Secure::new(image).with_metadata(meta),
        &cfg,
    )
    .ok()
    .unwrap();
    s.run(c.start(&s)).unwrap();
    let mut offsets = [0usize; 2];
    for offset in &mut offsets {
        let f = c.submit(&s).unwrap();
        dual::send(&s, Side::Left, 17);
        assert!(s.run_within(us(50), c.wait(&s, f)).is_none());
        assert_eq!(c.held(), 1);
        assert_eq!(
            c.plane(&s, f, Port::Full, Side::Left),
            Err(Invalid::Busy.into())
        );
        dual::send(&s, Side::Right, 93);
        s.run(c.wait(&s, f)).unwrap();
        let borrowed = c.protected_view(&s, f, Port::Full).unwrap();
        assert_eq!(
            borrowed.iova().0,
            physical.0 + u64::from(f.tag()) * SLOT as u64
        );
        assert_eq!(borrowed.bytes(), 72);
        for (side, seed) in [(Side::Left, 17), (Side::Right, 93)] {
            let seg = c.plane(&s, f, Port::Full, side).unwrap();
            *offset = f.tag() as usize * SLOT;
            assert_eq!(seg.addr.0, physical.0 + *offset as u64);
            assert_eq!(
                c.read(&s, f, Port::Full, side, 0, &mut [0]),
                Err(Invalid::Protection.into())
            );
            assert_eq!(
                c.view(&s, f, Port::RawDump, side).err(),
                Some(Invalid::Protection.into())
            );
            let mut stats = [0; 24];
            c.read(&s, f, Port::Awb, side, 0, &mut stats).unwrap();
            assert_eq!(stats, [seed; 24]);
        }
        c.release(f).unwrap();
    }
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| m.unmap_all());
    let image = c.into_buffers().images.into_inner().reclaim();
    for offset in offsets {
        let mut samples = [0; 12];
        Raw::Bits10
            .unpack(&image[offset..offset + 15], &mut samples)
            .unwrap();
        assert_eq!(samples, [17, 18, 19, 20, 21, 22, 23, 24, 93, 94, 95, 96]);
    }
}

fn image_cfg() -> Config {
    Config::new(2)
        .output(Stream::new(Port::Rdi2, Format::Bytes, 8, 2, 16))
        .unwrap()
}

#[test]
fn image_only_grant_and_route_must_agree_including_rdi2() {
    let s = world();
    let mut regions = EMPTY;
    let image = loan::assign(&s, &mut regions);
    let physical = image.iova();
    s.with_device(|m, _| m.map_protected(Segment::new(physical, loan::BYTES as u32)));
    let mut c = Controller::secure(s.mmio(), Secure::new(image), image_cfg())
        .ok()
        .unwrap();
    assert_eq!(c.layout().mapped_bytes(), 0);
    assert_eq!(c.layout().protected_bytes(), 2 * SLOT);
    s.run(c.start(&s)).unwrap();
    let capture = || {
        s.with_device(|m, cx| {
            m.capture(
                cx,
                Path::Rdi2,
                &[Payload {
                    port: Port::Rdi2,
                    rows: 2,
                    bytes: &[0x66; 16],
                }],
            )
        })
    };
    let f = c.submit(&s, Paths::RDI2).unwrap();
    assert_eq!(capture().written, 0);
    assert!(s.run(c.wait(&s, f)).is_err());
    assert_eq!(c.held(), 1);
    assert!(c.release(f).is_err());
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| m.protect_images(true));
    s.run(c.start(&s)).unwrap();
    let f = c.submit(&s, Paths::RDI2).unwrap();
    assert_eq!(capture().written, 1 << 9);
    s.run(c.wait(&s, f)).unwrap();
    assert_eq!(c.plane(&s, f, Port::Rdi2).unwrap().addr, physical);
    assert_eq!(
        c.read(&s, f, Port::Rdi2, 0, &mut [0]),
        Err(Invalid::Protection.into())
    );
    c.release(f).unwrap();
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| m.unmap_all());
    let bytes = c.into_buffers().images.into_inner().reclaim();
    assert_eq!(bytes[..8], [0x66; 8]);
    assert_eq!(bytes[16..24], [0x66; 8]);
}

#[test]
fn untrusted_metadata_never_lands_in_the_protected_ring() {
    use qcom_tfe::{Camif, Pattern, Pdaf};
    let s = world();
    let mut cfg = Config::new(2)
        .output(Stream::new(Port::Pdaf, Format::Plain8, 4, 1, 8))
        .unwrap();
    cfg.camif = Some(Camif {
        pdaf: Some(Pdaf {
            crop: [3 << 16, 0],
            skip: [1, 1],
            period: 0,
        }),
        ..Camif::new(Pattern::Bayer(csi2::Bayer::Gbrg), 1, 0)
    });
    assert_eq!(cfg.secure_layout().unwrap_err(), Invalid::Protection.into());
    let cfg = cfg
        .output(Stream::new(Port::Full, Format::Plain8, 4, 1, 8))
        .unwrap();
    let mut regions = EMPTY;
    let image = loan::assign(&s, &mut regions);
    let side = s.alloc(4 * SLOT, 64);
    s.with_device(|m, _| {
        m.map(&side);
        m.map_protected(Segment::new(image.iova(), loan::BYTES as u32));
        m.protect_images(true);
    });
    let mut c = Controller::secure(s.mmio(), Secure::new(image).with_metadata(side), cfg)
        .ok()
        .unwrap();
    assert!(!c.layout().protected(Port::Pdaf));
    s.run(c.start(&s)).unwrap();
    let f = c.submit(&s, Paths::CAMIF).unwrap();
    let written = s.with_device(|m, cx| {
        m.capture(
            cx,
            Path::Camif,
            &[
                Payload {
                    port: Port::Pdaf,
                    rows: 1,
                    bytes: &[1, 2, 3, 4],
                },
                Payload {
                    port: Port::Full,
                    rows: 1,
                    bytes: &[5, 6, 7, 8],
                },
            ],
        )
        .written
    });
    assert_eq!(written, 1 << 9 | 1);
    s.run(c.wait(&s, f)).unwrap();
    let mut metadata = [0; 4];
    c.read(&s, f, Port::Pdaf, 0, &mut metadata).unwrap();
    assert_eq!(metadata, [1, 2, 3, 4]);
    c.release(f).unwrap();
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| m.unmap_all());
    let bytes = c.into_buffers().images.into_inner().reclaim();
    assert_eq!(bytes[..4], [5, 6, 7, 8]);
    assert_eq!(bytes[4..128], [0; 124]);
}

#[test]
fn rejected_arenas_return_intact_leases_before_mmio() {
    let s = world();
    let secure = |pa, n| Secure::new(Protected::new(1234u32, Segment::new(BusAddr(pa), n)));
    for (pa, len) in [
        (0x1000, 2 * SLOT as u32 - 1),
        (0x1001, 2 * SLOT as u32),
        (0x1_0000_0000, 2 * SLOT as u32),
        (0xffff_ffc0, 2 * SLOT as u32),
    ] {
        let (e, memory) = Controller::secure(s.mmio(), secure(pa, len), image_cfg())
            .err()
            .unwrap();
        assert_eq!(e, Invalid::Buffer.into());
        assert_eq!(memory.images.into_inner(), 1234);
    }
    let top = Controller::secure(s.mmio(), secure(0xffff_e000, 2 * SLOT as u32), image_cfg())
        .ok()
        .unwrap();
    assert_eq!(top.into_buffers().images.into_inner(), 1234);
    assert_eq!(
        Controller::secure(s.mmio(), secure(0x1000, 4 * SLOT as u32), cfg())
            .err()
            .unwrap()
            .0,
        Invalid::Protection.into()
    );
    let stats = s.alloc(4 * SLOT, 64);
    let pa = stats.bus_addr().0 - 4 * SLOT as u64;
    // The bytes written by the two masters do not intersect, but the
    // ordinary allocation starts inside protected padding.
    let (e, arena) = Controller::secure(
        s.mmio(),
        secure(pa, 8 * SLOT as u32).with_metadata(stats),
        cfg(),
    )
    .err()
    .unwrap();
    assert_eq!(e, Invalid::Protection.into());
    let stats = arena.metadata.unwrap();
    let address = stats.bus_addr();
    let (e, arena) = Controller::secure(
        s.mmio(),
        secure(address.0, 4 * SLOT as u32).with_metadata(stats),
        cfg(),
    )
    .err()
    .unwrap();
    assert_eq!(e, Invalid::Protection.into());
    let stats = arena.metadata.unwrap();
    assert_eq!(stats.bus_addr(), address);
    assert_eq!(
        Controller::secure(
            s.mmio(),
            secure(0x1000, 2 * SLOT as u32).with_metadata(stats),
            image_cfg()
        )
        .err()
        .unwrap()
        .0,
        Invalid::Protection.into()
    );
    let too_small = s.alloc(4 * SLOT - 1, 64);
    let (e, arena) = Controller::secure(
        s.mmio(),
        secure(0x1000, 4 * SLOT as u32).with_metadata(too_small),
        cfg(),
    )
    .err()
    .unwrap();
    assert_eq!(e, Invalid::Buffer.into());
    assert_eq!(arena.images.into_inner(), 1234);
    let stats = arena.metadata.unwrap();
    let (e, arena) = Pair::secure(
        s.mmio(),
        s.mmio(),
        secure(0x1000, 4 * SLOT as u32).with_metadata(stats),
        &dual::pair(Sampling::EVERY),
    )
    .err()
    .unwrap();
    assert_eq!(e, Invalid::Buffer.into());
    assert_eq!(arena.metadata.unwrap().len(), 4 * SLOT - 1);
    assert_eq!(arena.images.into_inner(), 1234);
    let io = probe::metrics::Counters::<16>::of(&s.records());
    assert_eq!((io.mmio_reads, io.mmio_writes), (0, 0));
}

#[test]
fn wrong_retirement_address_cannot_cross_regions() {
    let s = world();
    let image = s.alloc(4 * SLOT, 64);
    let metadata = s.alloc(4 * SLOT, 64);
    let wrong = metadata.bus_addr().0 as u32;
    let range = Segment::new(image.bus_addr(), 4 * SLOT as u32);
    s.with_device(|m, _| {
        m.protect_images(true);
        m.map_protected(range);
        m.map(&metadata);
    });
    let mut c = Controller::secure(
        s.mmio(),
        Secure::new(Protected::new(image, range)).with_metadata(metadata),
        cfg(),
    )
    .ok()
    .unwrap();
    s.run(c.start(&s)).unwrap();
    let f = c.submit(&s, Paths::RDI0).unwrap();
    s.with_device(|m, _| {
        assert_eq!(
            m.word(Port::Rdi0.reg(regs::WM_IMAGE_ADDR)),
            range.addr.0 as u32 + 64
        );
        m.inject(qcom_tfe_model::Fault::Address(wrong));
    });
    common::raw(&s, 0x77);
    assert_eq!(
        s.run(c.wait(&s, f)),
        Err(qcom_tfe::Fault::Address { wm: 7, addr: wrong }.into())
    );
    assert_eq!(c.held(), 1);
    assert!(c.release(f).is_err());
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| m.unmap_all());
    assert_eq!(c.into_buffers().images.into_inner().len(), 4 * SLOT);
}
