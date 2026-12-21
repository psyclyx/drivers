//! Model raster round trips, packing and range checks.
use blit_model::{Alignment, Error, Format, Mappings, Raster, Sample};
use hw::{BusAddr, dma::HostDma};
use proptest::prelude::*;
use sim::Bus;

fn allocation() -> (Bus, Mappings, [u64; 4]) {
    let mut bus = Bus::new(BusAddr(1 << 35));
    let mut maps = Mappings::default();
    let addresses = core::array::from_fn(|_| {
        let base = bus.alloc(128, 16);
        maps.map(&HostDma::new([0; 128], base)).unwrap();
        base.0
    });
    (bus, maps, addresses)
}
#[test]
fn row_and_interval_checks() {
    let (_, mut maps, addr) = allocation();
    assert_eq!(maps.range(addr[0], 129), Err(Error::Address));
    assert_eq!(maps.range(u64::MAX, 1), Err(Error::Address));
    assert_eq!(maps.plane(addr[1], 20, 21, 1), Err(Error::Extent));
    assert_eq!(maps.plane(addr[1], 18, 2, 8).unwrap().len, 128);
    assert_eq!(maps.plane(addr[1], 18, 3, 8), Err(Error::Address));
    assert_eq!(
        maps.map(&HostDma::new([0; 1], BusAddr(addr[1]))),
        Err(Error::Address)
    );
    let bind = |f| Raster::bind(&maps, f, addr, [8; 4], 2, 2);
    assert_eq!(
        bind(Format::Packed {
            lanes: [0; 4],
            bits: [255; 4]
        }),
        Err(Error::Format)
    );
    assert_eq!(
        bind(Format::Packed {
            lanes: [5; 4],
            bits: [8; 4]
        }),
        Err(Error::Format)
    );
    assert_eq!(
        bind(Format::Semi {
            horizontal: 2,
            vertical: 0,
            reverse: false,
            ten: false
        }),
        Err(Error::Format)
    );
    let packed = bind(Format::Packed {
        lanes: [0, 1, 2, 4],
        bits: [8; 4],
    })
    .unwrap();
    assert_eq!(packed.planes().segments[0].len, 16);
}
#[test]
fn pair_and_planes_share_chroma() {
    for reverse in [false, true] {
        for format in [
            Format::Pair {
                chroma_first: false,
                reverse,
            },
            Format::Pair {
                chroma_first: true,
                reverse,
            },
            Format::Semi {
                horizontal: 2,
                vertical: 1,
                reverse,
                ten: false,
            },
            Format::Semi {
                horizontal: 2,
                vertical: 2,
                reverse,
                ten: false,
            },
            Format::Semi {
                horizontal: 1,
                vertical: 2,
                reverse,
                ten: false,
            },
            Format::Planar { reverse },
        ] {
            let (mut bus, maps, addr) = allocation();
            let raster = Raster::bind(&maps, format, addr, [16; 4], 4, 4).unwrap();
            let (horizontal, vertical) = format.sampling();
            for y in 0..4 {
                for x in 0..4 {
                    let n = (x + 4 * y) as u8;
                    raster
                        .write(&mut bus, x, y, Sample::from_bytes([n, n + 32, n + 64, 0]))
                        .unwrap();
                }
            }
            for y in 0..4 {
                for x in 0..4 {
                    let n = (x + 4 * y) as u8;
                    let group = (x / horizontal * horizontal + 4 * (y / vertical * vertical)) as u8;
                    assert_eq!(
                        raster.read(&bus, x, y).unwrap().bytes(),
                        [n, group + 32, group + 64, 255]
                    );
                }
            }
            assert_eq!(raster.read(&bus, 4, 1), Err(Error::Extent));
            assert_eq!(
                raster.write(&mut bus, 0, 4, Sample::default()),
                Err(Error::Extent)
            );
        }
    }
}
#[test]
fn ten_bit_lanes_preserve_all_codes() {
    let (mut bus, maps, addr) = allocation();
    let format = Format::Semi {
        horizontal: 2,
        vertical: 2,
        reverse: false,
        ten: true,
    };
    let raster = Raster::bind(&maps, format, addr, [16; 4], 4, 4).unwrap();
    for n in 0u16..1024 {
        let word = (n << 6).to_le_bytes();
        bus.write(BusAddr(addr[0]), &word);
        bus.write(BusAddr(addr[1]), &word);
        let sample = raster.read(&bus, 0, 0).unwrap();
        raster.write(&mut bus, 2, 2, sample).unwrap();
        let mut out = [0; 2];
        bus.read(BusAddr(addr[0] + 36), &mut out);
        assert_eq!(out, word);
        bus.read(BusAddr(addr[1] + 20), &mut out);
        assert_eq!(out, word);
    }
}
proptest! {
    #[test]
    fn packed_fields_are_lossless(word in any::<u32>()){
        let (mut bus,maps,addr)=allocation();
        for bits in [[8,8,8,8],[5,6,5,0],[5,5,5,1],[4,4,4,4],[8,8,8,0],[10,10,10,2],[2,10,10,10]]{
            let format=Format::Packed{lanes:[2,1,0,3],bits};
            let raster=Raster::bind(&maps,format,addr,[16;4],2,2).unwrap();
            let size=usize::from(bits.into_iter().sum::<u8>())/8;
            bus.write(BusAddr(addr[0]),&word.to_le_bytes());
            let sample=raster.read(&bus,0,0).unwrap();
            raster.write(&mut bus,1,1,sample).unwrap();
            let mut out=[0;4];
            bus.read(BusAddr(addr[0]+16+size as u64),&mut out[..size]);
            prop_assert_eq!(&out[..size],&word.to_le_bytes()[..size]);
        }
    }
}

#[test]
fn split_sample_tail_and_reverse_chroma() {
    for vertical in [1, 2] {
        for reverse in [false, true] {
            let (mut bus, maps, addr) = allocation();
            let format = Format::Split { vertical, reverse };
            assert_eq!(
                Raster::bind(&maps, format, addr, [8, 8, 1, 2], 6, 3),
                Err(Error::Extent)
            );
            assert_eq!(
                Raster::bind(&maps, format, addr, [8, 8, 2, 1], 6, 3),
                Err(Error::Extent)
            );
            let view = Raster::bind(&maps, format, addr, [8, 8, 4, 4], 6, 3).unwrap();
            bus.write(BusAddr(addr[2] + 9), &[0xf3]);
            let row = 2 / u64::from(vertical);
            bus.write(BusAddr(addr[3] + row * 4 + 1), &[0xa0]);
            view.write(&mut bus, 4, 2, Sample([64, 128, 192, 65535]))
                .unwrap();
            let sample = view.read(&bus, 4, 2).unwrap();
            assert_eq!(sample.0, [64, 128, 192, 65535]);
            let mut data = [0];
            bus.read(BusAddr(addr[2] + 9), &mut data);
            assert_eq!(data[0], 0xf1);
            bus.read(BusAddr(addr[3] + row * 4 + 1), &mut data);
            assert_eq!(data[0], if reverse { 0xab } else { 0xae });
            assert_eq!(view.read(&bus, 5, 2).unwrap().0[1], 128);
        }
    }
}
#[test]
fn every_split_code_survives_word_conversion() {
    let (mut bus, maps, addr) = allocation();
    let word = Raster::bind(
        &maps,
        Format::Semi {
            horizontal: 2,
            vertical: 1,
            reverse: true,
            ten: true,
        },
        addr,
        [16; 4],
        6,
        1,
    )
    .unwrap();
    let split = Raster::bind(
        &maps,
        Format::Split {
            vertical: 1,
            reverse: false,
        },
        addr,
        [16; 4],
        6,
        1,
    )
    .unwrap();
    for code in 0u16..1024 {
        let bytes = (code << 6).to_le_bytes();
        bus.write(BusAddr(addr[0] + 8), &bytes);
        bus.write(BusAddr(addr[1] + 8), &bytes);
        let sample = word.read(&bus, 4, 0).unwrap();
        split.write(&mut bus, 2, 0, sample).unwrap();
        assert_eq!(split.read(&bus, 2, 0).unwrap(), sample);
    }
}

#[test]
fn packed_ten_independent_components_and_row_padding() {
    for vertical in [1, 2] {
        for reverse in [false, true] {
            let (mut bus, maps, addr) = allocation();
            let format = Format::Packed10 { vertical, reverse };
            assert_eq!(
                Raster::bind(&maps, format, addr, [16; 4], 6, 2),
                Err(Error::Extent)
            );
            assert_eq!(
                Raster::bind(&maps, format, addr, [9; 4], 8, 2),
                Err(Error::Extent)
            );
            assert_eq!(
                Raster::bind(&maps, format, addr, [16, 9, 0, 0], 8, 2),
                Err(Error::Extent)
            );
            assert_eq!(
                Raster::bind(&maps, format, addr, [u32::MAX; 4], u32::MAX - 3, 2),
                Err(Error::Extent)
            );
            let view = Raster::bind(&maps, format, addr, [16; 4], 8, 4).unwrap();
            bus.write(BusAddr(addr[0] + 32), &[0xff; 16]);
            for x in [2, 0, 3, 1] {
                view.write(&mut bus, x + 4, 2, Sample([64 * x as u16, 128, 192, 65535]))
                    .unwrap();
            }
            let mut row = [0; 16];
            bus.read(BusAddr(addr[0] + 32), &mut row);
            assert_eq!(
                row,
                [
                    255, 255, 255, 255, 255, 0, 4, 32, 192, 0, 255, 255, 255, 255, 255, 255
                ]
            );
            for x in 0..4 {
                assert_eq!(
                    view.read(&bus, x + 4, 2).unwrap().0,
                    [64 * x as u16, 128, 192, 65535]
                );
            }
            let word = if reverse {
                3 | (2 << 10) | (3 << 20) | (2u64 << 30)
            } else {
                2 | (3 << 10) | (2 << 20) | (3u64 << 30)
            };
            bus.read(
                BusAddr(addr[1] + 16 * (2 / u64::from(vertical)) + 5),
                &mut row[..5],
            );
            assert_eq!(&row[..5], &word.to_le_bytes()[..5]);
        }
    }
}
#[test]
fn planar_422_separate_chroma_on_every_row() {
    for reverse in [false, true] {
        let (mut bus, maps, addr) = allocation();
        let view = Raster::bind(&maps, Format::Planar422 { reverse }, addr, [8; 4], 8, 4).unwrap();
        let s = Sample::from_bytes([8, 130, 122, 255]);
        view.write(&mut bus, 6, 3, s).unwrap();
        assert_eq!(view.read(&bus, 6, 3).unwrap(), s);
        assert_eq!(view.read(&bus, 6, 2).unwrap().bytes(), [0, 0, 0, 255]);
        let mut b = [0];
        bus.read(BusAddr(addr[1 + usize::from(reverse)] + 27), &mut b);
        assert_eq!(b, [130]);
    }
}

#[test]
fn high_depth_tight_and_word_samples_preserve_neighbor_bits() {
    let (mut bus, maps, addr) = allocation();
    for bits in [10u8, 12] {
        for alignment in [Alignment::Packed, Alignment::High, Alignment::Low] {
            let format = Format::HighDepth {
                vertical: 1,
                reverse: false,
                bits,
                alignment,
            };
            let mask = (1u32 << bits) - 1;
            let stride = if alignment == Alignment::Packed {
                u32::from(bits)
            } else {
                16
            };
            let shift = if alignment == Alignment::High {
                16 - u32::from(bits)
            } else {
                0
            };
            let row = (6 * stride).div_ceil(8);
            for pitch in [[row - 1, row, 0, 0], [row, row - 1, 0, 0]] {
                assert_eq!(
                    Raster::bind(&maps, format, addr, pitch, 6, 2),
                    Err(Error::Extent)
                );
            }
            let raster = Raster::bind(&maps, format, addr, [16; 4], 6, 2).unwrap();
            let mut expected = [u128::MAX; 2];
            for &at in &addr[..2] {
                bus.write(BusAddr(at + 16), &[0xff; 16]);
            }
            // Exercise every code across all byte positions, including
            // the partial final pair. Accumulate an independent bit oracle.
            for code in 0..=mask {
                let x = code % 6;
                let values = [code, mask - code, code ^ 0x2a];
                let [y, cb, cr] = values.map(|v| ((v * 65535 + mask / 2) / mask) as u16);
                let sample = Sample([y, cb, cr, 65535]);
                raster.write(&mut bus, x, 1, sample).unwrap();
                let read = raster.read(&bus, x, 1).unwrap();
                assert_eq!(read.0[0], y);
                if x % 2 == 0 {
                    assert_eq!(read, sample);
                }
                let field = if alignment == Alignment::Packed {
                    u128::from(mask)
                } else {
                    65535
                };
                for (lane, value) in values.into_iter().enumerate() {
                    if lane != 0 && x % 2 != 0 {
                        continue;
                    }
                    let plane = usize::from(lane != 0);
                    let at = (x + u32::from(lane == 2)) * stride;
                    expected[plane] &= !(field << at);
                    expected[plane] |= u128::from(value) << (at + shift);
                }
            }
            for (&address, word) in addr.iter().zip(expected) {
                let mut bytes = [0; 16];
                bus.read(BusAddr(address + 16), &mut bytes);
                assert_eq!(bytes, word.to_le_bytes());
            }
        }
    }
}

#[test]
fn high_depth_rejects_unknown_precision_and_incomplete_chroma_pairs() {
    let (_, maps, addr) = allocation();
    let view = |bits, width| {
        Raster::bind(
            &maps,
            Format::HighDepth {
                bits,
                alignment: Alignment::Packed,
                vertical: 2,
                reverse: true,
            },
            addr,
            [16; 4],
            width,
            2,
        )
    };
    for bits in [0, 8, 9, 11, 13, 16, u8::MAX] {
        assert_eq!(view(bits, 4), Err(Error::Format));
    }
    for width in [0, 1, 3, 7, u32::MAX - 1] {
        assert_eq!(view(12, width), Err(Error::Extent));
    }
}
