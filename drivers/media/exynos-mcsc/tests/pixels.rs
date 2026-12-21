//! Raster, filter and block-address checks through the simulated bus.
mod common;
use blit::{Address, Engine, Rect, Storage};
use blit_model::Sample;
use common::*;
use exynos_mcsc::{
    Bchs, Compression, Error, Flip, Format, Input, Job, Output, Pixel, Rgb, Source, Yuv, events,
    regs as r,
};
use exynos_mcsc_model::{Encoding, Error as ModelError, Model, ModelConfig};
use sim::Sim;

fn feed(s: &Sim<Model>, values: [u8; 4]) {
    s.with_device(|m, _| m.feed(16, 16, &[Sample::from_bytes(values); 256]).unwrap());
}
fn render(c: &mut Host, s: &Sim<Model>, one: Output) {
    let outputs = [one];
    c.submit(
        s,
        Job {
            id: 28,
            input: Input::new(16, 16),
            outputs: &outputs,
        },
    )
    .unwrap();
    s.run(c.wait(s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.error(), None));
}
fn word(value: u8) -> u16 {
    ((u32::from(value) * 1023 + 127) / 255) as u16
}
fn packed(components: [u8; 4]) -> [u8; 5] {
    let mut raw = 0u64;
    for (i, v) in components.into_iter().enumerate() {
        raw |= u64::from(word(v)) << (10 * i);
    }
    raw.to_le_bytes()[..5].try_into().unwrap()
}
#[test]
fn every_yuv_packing_writes_real_components() {
    let s = world();
    let mut c = bring_up(&s);
    for raw in 0..64 {
        let Some(yuv) = Yuv::from_raw(raw) else {
            continue;
        };
        let o = Output {
            format: Format::new(Pixel::Yuv(yuv)),
            ..BASIC
        };
        let Ok(layout) = o.layout() else {
            continue;
        };
        feed(&s, [48, 80, 160, 255]);
        render(&mut c, &s, o);
        let at = |i: usize| layout.offsets[i];
        let luma = read(&mut c, 0, 0, 5);
        let chroma = read(&mut c, 0, at(1), 5);
        let [cb, cr] = if matches!(raw, 5 | 8 | 17 | 21 | 33 | 37) {
            [160, 80]
        } else {
            [80, 160]
        };
        match raw {
            0..=3 => {
                let expected = [
                    [48, 80, 48, 160],
                    [48, 160, 48, 80],
                    [80, 48, 160, 48],
                    [160, 48, 80, 48],
                ];
                assert_eq!(&luma[..4], &expected[raw as usize]);
            }
            4 | 5 | 7 | 8 => {
                assert_eq!(luma, [48; 5]);
                assert_eq!(chroma, [cb, cr, cb, cr, cb]);
            }
            6 | 9 => {
                assert_eq!(chroma, [80; 5]);
                assert_eq!(read(&mut c, 0, at(2), 5), [160; 5]);
                let last = at(1) + layout.pitch[1] * (16 / yuv.vertical() - 1);
                assert_eq!(read(&mut c, 0, last, 1), [80]);
            }
            16 | 17 | 32 | 33 => {
                assert_eq!(&luma[..2], &(word(48) << 6).to_le_bytes());
                assert_eq!(&chroma[..2], &(word(cb) << 6).to_le_bytes());
                assert_eq!(&chroma[2..4], &(word(cr) << 6).to_le_bytes());
            }
            20 | 21 | 36 | 37 => {
                assert_eq!(luma, packed([48; 4]));
                assert_eq!(chroma, packed([cb, cr, cb, cr]));
            }
            _ => unreachable!(),
        }
        s.with_device(|m, _| {
            assert_eq!(m.word(r::DITHER), if raw < 10 { 3 } else { 0 });
            assert_eq!(m.word(r::WRITE.at(1, 16)), raw << 8);
        });
    }
}
#[test]
fn rgb_transfer_constant_alpha_and_mirror() {
    let s = world();
    let mut c = bring_up(&s);
    for (id, expected) in [
        (1, 0x00_00_00_aa),
        (2, 0xaa_00_00_00),
        (3, 0xaa_00_00_00),
        (4, 0x00_00_00_aa),
        (8, 2),
        (9, 2 << 30),
    ] {
        let pixel = Pixel::Rgb(Rgb::from_raw(id).unwrap());
        let o = Output {
            format: Format::new(pixel),
            flip: Flip::Both,
            alpha: 170,
            ..BASIC
        };
        let mut frame = [Sample([65535, 32768, 32768, 65535]); 256];
        frame[255].0[0] = 0;
        s.with_device(|m, _| m.feed(16, 16, &frame).unwrap());
        render(&mut c, &s, o);
        let raw = read(&mut c, 0, 0, 8);
        assert_eq!(u32::from_le_bytes(raw[..4].try_into().unwrap()), expected);
        assert_ne!(&raw[4..], &raw[..4]);
        s.with_device(|m, _| {
            assert_eq!(m.word(r::DITHER), if id < 8 { 16 } else { 0 });
            assert_eq!(m.word(r::RGB_COEFFICIENT.at(2, 4)), 0xffae_fee2);
        });
    }
}
#[test]
fn crop_and_color_controls_are_port_local() {
    let s = world();
    let mut c = bring_up(&s);
    let mut outputs = [
        Output {
            crop: Rect::new(16, 8, 16, 16),
            flip: Flip::X,
            ..BASIC
        },
        Output {
            port: 3,
            color: Some(Bchs::STUDIO),
            buffers: &TWO,
            ..BASIC
        },
    ];
    let work = generated(32, 32, &outputs);
    c.submit(&s, work).unwrap();
    let done = s.run(c.wait(&s)).unwrap();
    assert_eq!(events::Layout::V11.decode(done.events).color, 8);
    assert_eq!(read(&mut c, 0, 0, 4), [31, 30, 29, 28]);
    assert_eq!(read(&mut c, 1, 0, 4), [16; 4]);
    assert_eq!(read(&mut c, 1, 7 * 16 + 12, 4), [234; 4]);
    let color = Bchs {
        offset: 200,
        gain: 0,
        chroma: [0, 1024, 1024, 0],
        ..Bchs::FULL
    };
    outputs[1].format = Format::new(Pixel::Yuv(Yuv::Nv16));
    outputs[1].color = Some(color);
    outputs[1].flip = Flip::Y;
    feed(&s, [80, 20, 190, 255]);
    render(&mut c, &s, outputs[1]);
    assert_eq!(read(&mut c, 1, 0, 2), [50; 2]);
    assert_eq!(read(&mut c, 1, 256, 2), [190, 20]);
    s.with_device(|m, _| {
        assert_eq!(m.word(r::WRITE), 0);
        assert_eq!(m.word(r::POLY_CTRL), 0);
        assert_eq!(m.word(r::WRITE.at(3, 0x200)), 1);
    });
}
#[test]
fn two_pass_reference_filter_preserves_dc_and_reduces_edges() {
    let s = world();
    let mut c = bring_up(&s);
    let mut pixels = vec![Sample::from_bytes([45, 90, 130, 255]); 256 * 128];
    for line in pixels.as_chunks_mut::<256>().0 {
        line[128..].fill(Sample::from_bytes([226, 90, 130, 255]));
    }
    s.with_device(|m, _| m.feed(256, 128, &pixels).unwrap());
    let outputs = [Output {
        crop: Rect::from_size(256, 128),
        format: Format::new(Pixel::Yuv(Yuv::Nv12)),
        ..BASIC
    }];
    let job = Job {
        id: 19,
        input: Input::new(256, 128),
        outputs: &outputs,
    };
    c.submit(&s, job).unwrap();
    let events = events::Layout::V11.decode(s.run(c.wait(&s)).unwrap().events);
    assert_eq!(
        (events.dma, events.scaler, events.post, events.conversion),
        (1, 1, 1, 1)
    );
    let y = read(&mut c, 0, 0, 256);
    for row in y.as_chunks::<16>().0 {
        assert_eq!(&row[..4], &[45; 4]);
        assert_eq!(&row[12..], &[226; 4]);
        assert!(row[8] > 45 && row[8] < 226);
    }
    for pair in read(&mut c, 0, 256, 128).as_chunks::<2>().0 {
        assert_eq!(*pair, [90, 130]);
    }
    s.with_device(|m, _| {
        assert_eq!(m.word(r::POST_SRC), 0x0040_0020);
        assert_eq!(m.word(r::POST_DST), 0x0010_0010);
        assert_eq!(m.word(r::POST_H), 4 << 20);
        assert_eq!(m.word(r::POST_V), 2 << 20);
    });
}
#[test]
fn signed_taps_and_fractional_phase_are_live() {
    let s = world();
    let mut c = bring_up(&s);
    let outputs = [Output {
        width: 32,
        height: 32,
        ..BASIC
    }];
    let mut frame = [Sample::from_bytes([16, 128, 128, 255]); 256];
    for line in frame.as_chunks_mut::<16>().0 {
        line[8..].fill(Sample::from_bytes([235, 128, 128, 255]));
    }
    s.with_device(|m, _| m.feed(16, 16, &frame).unwrap());
    render(&mut c, &s, outputs[0]);
    let row = read(&mut c, 0, 0, 32);
    assert_eq!(row[0], 16);
    assert_ne!(row[15], 16);
    assert_eq!(row[31], 235);
    assert!(row.iter().any(|&v| v > 235));
    assert!(row.iter().any(|&v| v < 16));
    s.with_device(|m, _| {
        assert_eq!(m.word(r::POLY_PHASE_H), 1 << 18);
        assert_eq!(m.word(r::POLY_PHASE_V), 1 << 18);
        assert_eq!(m.word(r::POLY_Y_H.at(1, 16)), (8 << 16) | 0x7fe);
    });
}
#[test]
fn five_independent_ports_and_eight_frame_slots() {
    let s = world();
    let mut c = host::<40>(&s, 512, true);
    let buffers: [[Storage; 8]; 5] =
        core::array::from_fn(|i| core::array::from_fn(|n| Storage::one((i * 8 + n) as u8)));
    let outputs: [Output; 5] = core::array::from_fn(|i| Output {
        port: i as u8,
        buffers: &buffers[i],
        crop: Rect::new((i as u32).cast_signed() * 2, 0, 16, 16),
        ..BASIC
    });
    let work = Job {
        id: 321,
        input: Input::new(32, 16),
        outputs: &outputs,
    };
    for slot in 0..8 {
        let frame: [Sample; 512] = core::array::from_fn(|i| {
            Sample::from_bytes([slot * 24 + (i % 32) as u8, 128, 128, 255])
        });
        s.with_device(|m, _| m.feed(32, 16, &frame).unwrap());
    }
    let t = c.submit(&s, work).unwrap();
    assert_eq!(c.buffers().busy(), (1 << 40) - 1);
    let done = s.run(c.wait(&s)).unwrap();
    assert_eq!(done.count, 8);
    assert_eq!(done.ticket, t);
    let flags = events::Layout::V11.decode(done.events);
    assert_eq!((flags.dma, flags.scaler), (31, 31));
    s.with_device(|m, _| {
        assert_eq!(m.queued(), 0);
        assert_eq!(m.done().len(), 8);
        for i in 0..5 {
            assert_eq!(m.word(r::SUB_FRAME.at(i, 0x20)), 255);
        }
    });
    for index in 0..40 {
        let offset = (index / 8) * 2 + (index % 8) * 24;
        assert_eq!(read(&mut c, index, 0, 2), [offset, offset + 1]);
    }
}
#[test]
fn hwfc_active_payload_excludes_stride_padding() {
    let s = world();
    let mut c = bring_up(&s);
    for code in 0..10 {
        let main = Output {
            port: 3,
            hwfc: true,
            width: 18,
            format: Format::new(Pixel::Yuv(Yuv::from_raw(code).unwrap())),
            ..BASIC
        };
        let thumb = Output {
            port: 4,
            buffers: &TWO,
            ..main
        };
        let outputs = [thumb, main];
        for active in [1, 2] {
            c.submit(&s, generated(16, 16, &outputs[2 - active..]))
                .unwrap();
            s.run(c.wait(&s)).unwrap();
            s.with_device(|m, _| {
                assert_eq!(m.word(r::FLOW_MODE), 3 - active as u32);
                assert_eq!(m.word(r::FLOW_MASTER), if active == 1 { 3 } else { 0x43 });
                assert_eq!(m.word(r::FLOW_WIDTH), if code < 4 { 36 } else { 18 });
                assert_eq!(m.word(r::FLOW_TOTAL), 16 * m.word(r::FLOW_WIDTH));
                if matches!(code, 6 | 9) {
                    assert_eq!(m.word(r::FLOW_WIDTH.at(1, 8)), 9);
                }
            });
        }
    }
    c.submit(&s, job()).unwrap();
    s.run(c.wait(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.word(r::FLOW_MODE), 0));
}
fn encode(desc: Encoding<'_>, planes: [&mut [u8]; 4]) -> exynos_mcsc_model::Result<()> {
    assert_eq!(desc.pixels.len(), 256);
    assert_eq!(desc.reverse, desc.port == 1);
    if desc.slot != 0 {
        return Err(ModelError::Codec);
    }
    for (i, p) in planes.into_iter().enumerate() {
        p.fill(20 * desc.port + 1 + i as u8);
    }
    Ok(())
}
#[test]
fn block_encoders_use_separate_headers_and_share_row_sram() {
    let s = world();
    let mut c = bring_up(&s);
    let out = |port, pixel, buffers, compression| Output {
        port,
        buffers,
        format: Format {
            compression,
            ..Format::new(Pixel::Yuv(pixel))
        },
        ..BASIC
    };
    let outputs = [
        out(1, Yuv::P010Vu, &TWO, Compression::Lossless64),
        out(0, Yuv::Nv12, &ONE, Compression::Lossless32),
    ];
    let work = generated(16, 16, &outputs);
    c.submit(&s, work).unwrap();
    assert!(matches!(s.run(c.wait(&s)), Err(Error::Device(_))));
    s.with_device(|m, _| assert_eq!(m.error(), Some(ModelError::Codec)));
    s.run(c.recover(&s)).unwrap();
    s.with_device(|m, _| m.encoder(Some(encode)));
    for i in 0..2 {
        c.buffers().write(Address::base(i), &[0xaa; 2048]).unwrap();
    }
    c.submit(&s, work).unwrap();
    s.run(c.wait(&s)).unwrap();
    for o in outputs {
        let layout = o.layout().unwrap();
        for (i, (&offset, &bytes)) in layout.offsets.iter().zip(&layout.bytes).enumerate() {
            assert_eq!(
                read(&mut c, o.port, offset, bytes as usize),
                vec![20 * o.port + 1 + i as u8; bytes as usize]
            );
        }
        assert_eq!(read(&mut c, o.port, layout.total, 8), [0xaa; 8]);
    }
    s.with_device(|m, _| {
        assert_eq!(m.word(r::SRAM.at(1, 0x20)), 32);
        assert_eq!(m.word(r::WRITE.at(1, 4)), 1);
        assert_eq!(m.word(r::WRITE.at(1, 0x200).at(1, 4)), 9);
    });
}
#[test]
fn input_geometry_and_resource_limits() {
    let s = world_with(ModelConfig {
        limit: 256,
        ..ModelConfig::default()
    });
    let mut c = bring_up(&s);
    s.with_device(|m, _| {
        assert_eq!(m.feed(16, 16, &[]), Err(ModelError::Stream));
        assert_eq!(
            m.feed(16, 18, &[Sample::default(); 288]),
            Err(ModelError::Overflow)
        );
        for _ in 0..8 {
            m.feed(16, 16, &[Sample::default(); 256]).unwrap();
        }
        assert_eq!(
            m.feed(16, 16, &[Sample::default(); 256]),
            Err(ModelError::Stream)
        );
    });
    let outputs = [Output {
        height: 32,
        ..BASIC
    }];
    let work = Job {
        id: 10,
        input: Input {
            source: Source::Upstream,
            ..Input::new(16, 16)
        },
        outputs: &outputs,
    };
    c.submit(&s, work).unwrap();
    assert!(matches!(s.run(c.wait(&s)), Err(Error::Device(_))));
    s.with_device(|m, _| assert_eq!(m.error(), Some(ModelError::Overflow)));
    s.run(c.recover(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.queued(), 0));
}
