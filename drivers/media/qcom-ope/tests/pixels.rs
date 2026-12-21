//! Real DMA transfers, conversion, master selection and mixed strides.
use csi2::Bayer;
use qcom_ope::{Config, Frame, Pack, Plane, Port, Read, Stripe, Unpack, Write};
use qcom_ope_model::{ModelConfig, OpeModel};
use sim::DMA_BASE;
mod common;
use common::{buffers, copy, world};

use csi2::Raw;
use qcom_ope::{Alignment, Chroma, Controller, Invalid, Pp, Tuning, regs as r};
use sim::Sim;

#[test]
fn raw10_to_high_aligned_halfwords_and_simultaneous_mipi12() {
    let s = world();
    let (input, output) = buffers(&s);
    let mut c = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
    s.run(c.start(&s)).unwrap();
    let values = [0u16, 1, 2, 3, 4, 7, 1022, 1023];
    let mut line = [0; 10];
    Raw::Bits10.pack(&values, &mut line).unwrap();
    c.write_input(32, &line).unwrap();
    c.write_input(48, &line).unwrap();
    let mut dst = Write::new(Plane::new(64, 8, 2, 24), Pack::Plain10);
    dst.alignment = Alignment::High;
    dst.x_init = 2;
    let packed = Write::new(Plane::new(128, 8, 2, 16), Pack::Mipi12);
    let stripes = [Stripe::raw(
        Bayer::Gbrg,
        Read::new(Plane::new(32, 8, 2, 16), Unpack::Mipi10),
    )
    .output(Port::DisplayY, dst)
    .unwrap()
    .output(Port::VideoY, packed)
    .unwrap()];
    let job = c.submit(&s, Frame::new(&stripes)).unwrap();
    s.run(c.wait(&s, job)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(r::RM_META), 3 << 2);
        assert_eq!(m.word(r::RM_SIZE), 0x0008_0002);
        assert_eq!(m.word(r::RM_UNPACK), 13);
        assert_eq!(m.word(r::WM_SIZE), 0x0002_0008);
        assert_eq!(m.word(r::WM_PACK), 13);
        assert_eq!(m.word(r::WM_PACK.at(2, 0x100)), 0x15);
        assert_eq!(m.word(r::WM_X_INIT.at(2, 0x100)), 2);
    });
    for y in 0..2 {
        let mut pixels = [0; 16];
        c.read_output(&s, job, 68 + y * 24, &mut pixels).unwrap();
        for (v, word) in values.iter().zip(pixels.as_chunks::<2>().0) {
            assert_eq!(u16::from_le_bytes(*word), v << 6);
        }
        let mut packed = [0; 12];
        c.read_output(&s, job, 128 + y * 16, &mut packed).unwrap();
        let mut decoded = [0; 8];
        Raw::Bits12.unpack(&packed, &mut decoded).unwrap();
        assert_eq!(decoded, values);
    }
}

#[test]
fn nv12_chroma_swap_and_unused_clients_disabled_next_job() {
    let s = world();
    let (input, output) = buffers(&s);
    let mut c = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
    s.run(c.start(&s)).unwrap();
    let y = Plane::new(0, 8, 2, 8);
    let uv = Plane::new(32, 8, 1, 8);
    let mut stripe = Stripe::semiplanar(Chroma::Nv12, y, uv)
        .semiplanar_output(Port::VideoY, Chroma::Nv21, y, uv)
        .unwrap()
        .semiplanar_output(
            Port::DisplayY,
            Chroma::Nv12,
            Plane::new(64, 8, 2, 8),
            Plane::new(96, 8, 1, 8),
        )
        .unwrap();
    for p in [Port::Argb, Port::RowSum, Port::Histogram, Port::Ltm] {
        stripe = stripe
            .output(
                p,
                Write::new(Plane::new((p as u32) * 32, 8, 2, 8), Pack::Plain8),
            )
            .unwrap();
    }
    assert_eq!(
        stripe
            .output(Port::VideoY, Write::new(y, Pack::Plain8))
            .err(),
        Some(Invalid::Planes.into())
    );
    c.write_input(0, &[19; 16]).unwrap();
    let chroma = [1, 2, 3, 4, 5, 6, 7, 8];
    c.write_input(32, &chroma).unwrap();
    let j = c.submit(&s, Frame::new(&[stripe])).unwrap();
    s.run(c.wait(&s, j)).unwrap();
    let mut line = [0; 8];
    c.read_output(&s, j, 32, &mut line).unwrap();
    assert_eq!(line, [2, 1, 4, 3, 6, 5, 8, 7]);
    c.read_output(&s, j, 96, &mut line).unwrap();
    assert_eq!(line, chroma);
    c.read_output(&s, j, 224, &mut line).unwrap();
    assert_eq!(line, [19; 8]);
    s.with_device(|m, _| {
        assert_eq!(m.word(r::RM_UNPACK.at(1, 0xa0)), 0x12);
        assert_eq!(m.word(r::WM_PACK.at(1, 0x100)), 1);
        assert_eq!(m.word(r::WM_PACK.at(3, 0x100)), 2);
    });
    c.release(j).unwrap();
    let j = c.submit(&s, Frame::new(&[copy()])).unwrap();
    s.run(c.wait(&s, j)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(r::RM_CORE.at(1, 0xa0)), 0);
        for i in 1..8 {
            assert_eq!(m.word(r::WM_CORE.at(i, 0x100)), 0);
        }
    });
}

#[test]
fn scalar_bypass_tp10_and_swapped_round_trips() {
    let s = world();
    let (input, output) = buffers(&s);
    let mut c = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
    s.run(c.start(&s)).unwrap();
    for (unpack, pack, width, bytes) in [
        (Unpack::Plain128, Pack::Plain128, 4, 64),
        (Unpack::Plain64, Pack::Plain64, 4, 32),
        (Unpack::Plain32, Pack::Plain32, 4, 16),
        (Unpack::Plain16, Pack::Plain16, 4, 8),
        (Unpack::Swap8, Pack::Swap8, 4, 4),
        (Unpack::Tp10, Pack::Tp10, 6, 8),
    ] {
        let data = (0..bytes).map(|v| v as u8).collect::<Vec<_>>();
        c.write_input(0, &data).unwrap();
        let p = Plane::new(0, width, 1, 64);
        let stripe = Stripe::raw(Bayer::Rggb, Read::new(p, unpack))
            .output(Port::VideoY, Write::new(p, pack))
            .unwrap();
        let j = c.submit(&s, Frame::new(&[stripe])).unwrap();
        s.run(c.wait(&s, j)).unwrap();
        let mut result = vec![0; bytes];
        c.read_output(&s, j, 0, &mut result).unwrap();
        assert_eq!(result, data);
        c.release(j).unwrap();
    }
}

#[test]
fn direct_tuning_order_and_synthetic_processor() {
    let s = Sim::new(
        OpeModel::new(ModelConfig {
            process: Some(|s| s.value + u128::from(s.x)),
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let (input, output) = buffers(&s);
    let mut c = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
    s.run(c.start(&s)).unwrap();
    c.write_input(0, &[10; 16]).unwrap();
    let first = Pp::new(2, 0x60).unwrap();
    let t = [
        Tuning::Registers {
            first,
            values: &[1, 2],
        },
        Tuning::Registers {
            first,
            values: &[3],
        },
        Tuning::Registers {
            first,
            values: &[4],
        },
    ];
    let mut stripe = copy();
    stripe.tuning = &t[2..];
    let stripes = [stripe];
    let frame = Frame {
        stripes: &stripes,
        double: &t[..1],
        single: &t[1..2],
    };
    let j = c.submit(&s, frame).unwrap();
    s.run(c.wait(&s, j)).unwrap();
    let mut bytes = [0; 8];
    c.read_output(&s, j, 0, &mut bytes).unwrap();
    assert_eq!(bytes, [10, 11, 12, 13, 14, 15, 16, 17]);
    s.with_device(|m, _| {
        let reg = r::PP_BANK.at(0x460 / 4, 4);
        assert_eq!(m.word(reg), 4);
        assert_eq!(m.word(reg.at(1, 4)), 2);
    });
}
