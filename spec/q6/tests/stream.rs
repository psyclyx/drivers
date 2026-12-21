//! ASM PCM, offload, asynchronous completion and shared buffer commands.
mod common;
use common::{encode, words};
use q6::{
    Command, Direction, Error, Layout, Reply, Service,
    asm::{
        Block, Boundary, Bridge, Compressed, Control, Curve, Event, Format, Frame, Gain, Link,
        Media, Open, Operation, Passthrough, Performance, Position, Ramp, Shared, Start, Stream,
        Timestamp, Timing, Transfer, Volume,
        codec::{Aac, Alac, Ape, Codec, Configure, Control as CodecControl, Flac, Wma},
    },
    memory::{Handle, Region},
    pcm::{Channels, Format as Pcm, Mode, Version},
};
fn stereo() -> Pcm {
    Pcm {
        channels: Channels::standard(2, false).unwrap(),
        rate: 48000,
        bits: 24,
        word: 32,
        big_endian: false,
        mode: Mode::Default,
    }
}
fn stream() -> Stream {
    Stream::new(9, 3).unwrap()
}
fn playback(format: Format<'_>) -> Media<'_> {
    Media {
        stream: stream(),
        direction: Direction::Playback,
        format,
        frames: 0,
    }
}
#[test]
fn playback_and_capture_headers() {
    let open = Open::pcm(
        stream(),
        Direction::Playback,
        Performance::Ultra,
        0x1234,
        Version::V5,
        24,
    );
    let (cmd, body) = encode(&Open {
        gapless: true,
        ..open
    });
    assert_eq!(
        (cmd.opcode, cmd.source, cmd.destination),
        (0x10db3, 0x0903, 0x0903)
    );
    assert_eq!(body, words(&[0xa000_0000, 0x18_0000, 0x1234, 0x13222]));
    let capture = Open {
        direction: Direction::Capture,
        performance: Performance::Direct,
        metadata: true,
        absolute: true,
        ..open
    };
    assert_eq!(
        encode(&capture).1,
        words(&[0x6000_0030, 0, 0x1234, 0x13222, 24])
    );
    assert_eq!(
        Open {
            direction: Direction::Capture,
            ..open
        }
        .encode(&mut [0; 32]),
        Err(Error::Format)
    );
    assert_eq!(
        Open {
            absolute: true,
            ..open
        }
        .encode(&mut [0; 32]),
        Err(Error::Field)
    );
    let compressed = Compressed {
        stream: stream(),
        direction: Direction::Capture,
        mode: Passthrough::Dsd,
        value: 1,
    };
    assert_eq!(encode(&compressed).1, words(&[2, 1]));
    assert_eq!(
        Compressed {
            direction: Direction::Playback,
            ..compressed
        }
        .encode(&mut [0; 8]),
        Err(Error::Format)
    );
}
#[test]
fn media_block_layout_evolution() {
    let fmt = stereo();
    let legacy = playback(Format::Pcm(Version::V2, fmt));
    assert_eq!(
        encode(&legacy).1,
        words(&[20, 0x18_0002, 48000, 1, 0x201, 0])
    );
    let v3 = playback(Format::Pcm(Version::V3, fmt));
    assert_eq!(
        encode(&v3).1,
        words(&[20, 0x18_0002, 48000, 0x20_0001, 0x201, 0])
    );
    let fmt = Pcm {
        big_endian: true,
        mode: Mode::Q31,
        ..fmt
    };
    let v4 = playback(Format::Pcm(Version::V4, fmt));
    assert_eq!(
        encode(&v4).1,
        words(&[24, 0x18_0002, 48000, 0x20_0001, 0x201, 0, 0x1f_0001])
    );
    let v5 = Media {
        direction: Direction::Capture,
        ..playback(Format::Pcm(Version::V5, fmt))
    };
    let (cmd, b) = encode(&v5);
    assert_eq!(cmd.opcode, 0x10c10);
    assert_eq!(
        &b[..36],
        words(&[
            0x10da3, 56, 0, 48, 0x18_0002, 48000, 0x20_0001, 0x1f_0001, 0x201
        ])
    );
    assert_eq!(Pcm::parse(Version::V5, &b[16..]), Ok(fmt));
    assert_eq!(fmt.check(Version::V3), Err(Error::Version));
    let mut bad = b;
    bad[34] = 4;
    assert_eq!(Pcm::parse(Version::V5, &bad[16..]), Err(Error::Channel));
}
#[test]
fn channel_maps_preserve_speaker_order() {
    assert_eq!(
        Channels::standard(6, true).unwrap().order(),
        [1, 2, 3, 6, 8, 9]
    );
    assert_eq!(
        Channels::standard(6, false).unwrap().order(),
        [1, 2, 3, 6, 4, 5]
    );
    assert!(Channels::new(&[1, 2, 47, 47]).is_ok());
    for bad in [&[][..], &[0], &[2, 2], &[64], &[47; 33]] {
        assert_eq!(Channels::new(bad), Err(Error::Channel));
    }
    let wide = Pcm {
        channels: Channels::standard(32, false).unwrap(),
        ..stereo()
    };
    assert_eq!(wide.check(Version::V4), Err(Error::Channel));
    assert_eq!(wide.check(Version::V5), Ok(()));
}
#[test]
fn aac_codec_controls() {
    let a = Aac {
        framing: 3,
        object: 2,
        channels: 2,
        rate: 44100,
    };
    let playback = playback(Format::Codec(Codec::Aac(a)));
    assert_eq!(encode(&playback).1, words(&[12, 0x2_0003, 2, 44100]));
    let encode_aac = Media {
        stream: stream(),
        direction: Direction::Capture,
        format: Format::Codec(Codec::AacEncoder(a, 192_000)),
        frames: 2,
    };
    assert_eq!(
        encode(&encode_aac).1,
        words(&[0x10da3, 24, 2, 16, 192_000, 2, 0x2_0003, 44100])
    );
    assert_eq!(
        Media {
            direction: Direction::Capture,
            ..playback
        }
        .encode(&mut [0; 64]),
        Err(Error::Format)
    );
    let cmd = Configure {
        stream: stream(),
        control: CodecControl::DualMono(2, 1),
    };
    assert_eq!(encode(&cmd).1, words(&[0x10c64, 4, 0x1_0002]));
    let cmd = Configure {
        stream: stream(),
        control: CodecControl::Service(2, 3, &[7, 8, 9, 10]),
    };
    let (result, b) = encode(&cmd);
    assert_eq!(result.opcode, 0x13218);
    assert_eq!(b, words(&[2, 3, 4, 0x0a09_0807]));
}
#[test]
fn compressed_codec_format_blocks() {
    let flac = Flac {
        present: true,
        channels: 2,
        block: [16, 4096],
        md5: [1; 16],
        rate: 96000,
        frame: [0, 0],
        bits: 24,
    };
    let alac = Alac {
        frame: 4096,
        version: 0,
        bits: 24,
        rice: [40, 10, 14],
        channels: 2,
        run: 255,
        max_bytes: 0,
        bitrate: 0,
        rate: 44100,
        layout: 0,
    };
    let ape = Ape {
        version: 3990,
        compression: 2000,
        flags: 0,
        blocks: 1024,
        last: 264,
        frames: 3,
        bits: 16,
        channels: 2,
        rate: 48000,
        seek: true,
    };
    let wma = Wma {
        tag: 0x161,
        channels: 2,
        rate: 44100,
        bytes: 8000,
        align: 2048,
        bits: 16,
        mask: 3,
        options: 7,
        pro: None,
    };
    for (codec, id, size) in [
        (Codec::Flac(flac), 0x10c16, 40),
        (Codec::Alac(alac), 0x12f31, 28),
        (Codec::Ape(ape), 0x12f32, 32),
        (Codec::Wma(wma), 0x10da8, 24),
        (
            Codec::Wma(Wma {
                pro: Some((8, 9)),
                ..wma
            }),
            0x10da7,
            28,
        ),
        (Codec::Vorbis(2), 0x10c15, 4),
        (Codec::Dsd(1, false, 2, 2, 2_822_400), 0x12f3e, 20),
        (Codec::Generic(stereo().channels, 16, 48000), 0x13212, 16),
    ] {
        let b = encode(&playback(Format::Codec(codec))).1;
        assert_eq!(codec.id(), id);
        assert_eq!(b.len(), size + 4);
        assert_eq!(b[0], size as u8);
    }
}
#[test]
fn loopback_and_memory_bridges() {
    let link = Link {
        stream: stream(),
        bridge: Bridge::Loopback,
        topology: 33,
        bits: 16,
    };
    assert_eq!(encode(&link).1, words(&[0, 0, 33, 16]));
    assert_eq!(
        encode(&Link {
            bridge: Bridge::Transcode(Version::V2.id(), Version::V3.id(), true),
            ..link
        })
        .1,
        words(&[1 << 28, 0x0001_0da5, 0x0001_0ddc, 33, 0, 16])
    );
    assert_eq!(
        encode(&Link {
            bridge: Bridge::Memory(1, 2, true),
            ..link
        })
        .1,
        words(&[16, 33, 1, 2, 16])
    );
}
fn block() -> Block {
    Block {
        stream: stream(),
        handle: Handle::new(Service::Asm, 7).unwrap(),
        region: Region {
            address: 0x3_1234_1000,
            bytes: 128,
        },
        sequence: 0x5555,
    }
}
#[test]
fn playback_timestamp_flags_and_matching() {
    let boundary = Boundary {
        timestamp: Timestamp::Time(0x12_0000_0001),
        frame: true,
        last: true,
    };
    let tx = Transfer::Write(block(), boundary);
    let (cmd, b) = encode(&tx);
    assert_eq!(cmd.reply, Reply::Event(0x10d99));
    assert_eq!(
        b,
        words(&[0x1234_1000, 3, 7, 128, 0x5555, 1, 0x12, 0xc000_0010])
    );
    assert_eq!(Transfer::parse(stream(), cmd.opcode, &b), Ok(tx));
    let Event::Done(done) = Event::parse(0x10d99, &words(&[0x1234_1000, 3, 7, 0])).unwrap() else {
        unreachable!()
    };
    assert_eq!(done.check(tx), Ok(()));
    assert_eq!(done.check(Transfer::Read(block())), Err(Error::Opcode));
    let mut bad = block();
    bad.region.address += 32;
    assert_eq!(
        done.check(Transfer::Write(bad, boundary)),
        Err(Error::Address)
    );
    bad.region.address += 1;
    assert_eq!(bad.check(), Err(Error::Alignment));
}
#[test]
fn capture_size_sequence_and_frame_limits() {
    let request = Transfer::Read(block());
    let (cmd, b) = encode(&request);
    assert_eq!(cmd.reply, Reply::Event(0x10d9a));
    assert_eq!(Transfer::parse(stream(), cmd.opcode, &b), Ok(request));
    let data = words(&[0, 0x1234_1000, 3, 7, 96, 32, 19, 2, 0xc000_0000, 1, 0x5555]);
    let Event::Done(done) = Event::parse(0x10d9a, &data).unwrap() else {
        unreachable!()
    };
    assert_eq!(done.check(request), Ok(()));
    let m = done.capture.unwrap();
    assert_eq!(m.timestamp, Some(0x2_0000_0013));
    assert_eq!(m.check(127), Err(Error::Length));
    assert_eq!(
        done.check(Transfer::Read(Block {
            sequence: 2,
            ..block()
        })),
        Err(Error::Field)
    );
    let frame = Frame::parse(m, &words(&[32, 96, 48, 0x99, 0, 1 << 31])).unwrap();
    assert_eq!(frame.timestamp, Some(0x99));
    for (offset, size) in [(31, 1), (33, 96), (32, u32::MAX), (u32::MAX, 1)] {
        assert_eq!(
            Frame::parse(m, &words(&[offset, size, 1, 0, 0, 0])),
            Err(Error::Length)
        );
    }
    for n in 0..data.len() {
        assert_eq!(Event::parse(0x10d9a, &data[..n]), Err(Error::Length));
    }
}
#[test]
fn timing_and_processing_controls() {
    let control = Control {
        stream: stream(),
        op: Operation::Run(Start::Relative(0x7_0000_00aa)),
    };
    assert_eq!(encode(&control).1, words(&[2, 170, 7]));
    let adjust = Control {
        op: Operation::Adjust(-1),
        ..control
    };
    assert_eq!(encode(&adjust).1, [255; 8]);
    let response = Timing::parse(adjust.op, &words(&[0, 0xff, 2, 0x5, 1]))
        .unwrap()
        .unwrap();
    assert_eq!(response.first, 0x2_0000_00ff);
    assert_eq!(response.second, Some(0x1_0000_0005));
    assert_eq!(Timing::parse(Operation::Delay, &words(&[3])), Ok(Err(3)));
    assert_eq!(
        encode(&Control {
            op: Operation::End,
            ..control
        })
        .0
        .reply,
        Reply::Event(0x12f3d)
    );
    let ramp = Ramp {
        period_ms: 25,
        step_us: 125,
        curve: Curve::Logarithmic,
    };
    let volume = Volume {
        stream: stream(),
        layout: Layout::Instances,
        secondary: false,
        gain: Gain::SoftPause(true, ramp),
    };
    assert_eq!(
        encode(&volume).1,
        words(&[0, 0, 0, 32, 0x10bfe, 0, 0x10d6a, 16, 1, 25, 125, 2])
    );
    let bad = Volume {
        gain: Gain::Soft(Ramp {
            period_ms: 15001,
            ..ramp
        }),
        ..volume
    };
    assert_eq!(bad.encode(&mut [0; 96]), Err(Error::Field));
    let multi = Volume {
        gain: Gain::Channels(&[(2, 0x1000_0000), (1, 0)]),
        ..volume
    };
    let b = encode(&multi).1;
    assert_eq!(&b[32..52], words(&[2, 2, 0x1000_0000, 1, 0]));
    assert!(b[52..].iter().all(|&v| v == 0));
}
#[test]
fn shared_low_latency_wire_layout() {
    let cfg = Shared {
        stream: stream(),
        direction: Direction::Playback,
        performance: Performance::Ultra,
        topology: 3,
        format: stereo(),
        position: Region {
            address: 0x1000,
            bytes: 4096,
        },
        ring: Region {
            address: 0x1_0000_4000,
            bytes: 8192,
        },
        bytes: 7680,
        watermarks: &[0, 3840],
    };
    let (cmd, b) = encode(&cfg);
    assert_eq!(cmd.opcode, 0x10dd9);
    assert_eq!(
        b,
        words(&[
            2 << 29,
            24 << 16,
            3,
            0x10ddc,
            0x1000,
            0,
            0x10003,
            0,
            0x4000,
            1,
            7680,
            0x10003,
            0,
            2,
            0x18_0002,
            48000,
            0x20_0001,
            0x201,
            0,
            0x1000,
            0,
            4096,
            0x4000,
            1,
            8192,
            0,
            3840
        ])
    );
    let overlap = Shared {
        ring: cfg.position,
        bytes: 2048,
        ..cfg
    };
    assert_eq!(overlap.encode(&mut [0; 128]), Err(Error::Address));
    assert_eq!(
        Shared {
            watermarks: &[1, 1],
            ..cfg
        }
        .encode(&mut [0; 128]),
        Err(Error::Field)
    );
    assert_eq!(Position::parse(&words(&[0]), cfg.bytes), Ok(None));
    let pos = Position {
        counter: 1,
        index: 7679,
        micros: 0x2_0000_0008,
    };
    assert_eq!(
        Position::parse(&words(&[1, 7679, 8, 2]), cfg.bytes),
        Ok(Some(pos))
    );
    assert_eq!(
        Position::parse(&words(&[1, 7680, 8, 2]), cfg.bytes),
        Err(Error::Field)
    );
}

#[test]
fn aac_program_bits_and_padding() {
    let aac = Aac {
        framing: 3,
        object: 2,
        channels: 0,
        rate: 48_000,
    };
    let opaque = playback(Format::AacPce(aac, 9, &[0x5a, 0xff]));
    assert_eq!(
        encode(&opaque).1,
        words(&[16, 0x2_0003, 0x9_0000, 48_000, 0x805a])
    );
    for format in [
        Format::AacPce(aac, 9, &[0]),
        Format::AacPce(aac, 8, &[0, 0]),
        Format::AacPce(aac, 0, &[]),
        Format::AacPce(Aac { channels: 1, ..aac }, 8, &[0]),
        Format::AacPce(Aac { framing: 0, ..aac }, 8, &[0]),
        Format::AacPce(Aac { object: 8, ..aac }, 8, &[0]),
    ] {
        assert!(playback(format).encode(&mut [0; 24]).is_err());
    }
    assert_eq!(
        Media {
            direction: Direction::Capture,
            ..opaque
        }
        .encode(&mut [0; 128]),
        Err(Error::Format)
    );
    for n in [1, 7, 8, 9, 31, 32, 33, 63, 65, u16::MAX] {
        let bits = usize::from(n);
        let pce = vec![0xff; bits.div_ceil(8)];
        let cmd = playback(Format::AacPce(aac, n, &pce));
        let len = 16 + bits.div_ceil(32) * 4;
        let mut out = vec![0xdd; len + 1];
        assert_eq!(cmd.encode(&mut out[..len - 1]), Err(Error::Short));
        assert_eq!(cmd.encode(&mut out).unwrap().len, len);
        assert_eq!(out[len], 0xdd);
        for bit in 0..(len - 16) * 8 {
            assert_eq!(out[16 + bit / 8] & (0x80 >> (bit % 8)) != 0, bit < bits);
        }
    }
}
#[test]
fn aac_encoder_modes_exclude_decoder_only_fields() {
    for framing in 0..=4 {
        for object in [2, 5, 22, 29] {
            for channels in [0, 1, 2, 6] {
                let aac = Aac {
                    framing,
                    object,
                    channels,
                    rate: 48_000,
                };
                assert!(
                    playback(Format::Codec(Codec::Aac(aac)))
                        .encode(&mut [0; 32])
                        .is_ok()
                );
                let cmd = Media {
                    stream: stream(),
                    direction: Direction::Capture,
                    format: Format::Codec(Codec::AacEncoder(aac, 128_000)),
                    frames: 2,
                };
                assert_eq!(
                    cmd.encode(&mut [0; 32]).is_ok(),
                    framing < 4 && object != 22 && channels <= 2
                );
            }
        }
    }
}
#[test]
fn flac_unknown_maximum_is_not_a_zero_byte_limit() {
    for frame in [[0, 0], [57, 0], [0, 112], [112, 112], [57, 112], [112, 57]] {
        let block = Flac {
            frame,
            present: true,
            channels: 2,
            block: [16, 4096],
            bits: 24,
            md5: [0; 16],
            rate: 48_000,
        };
        let mut wire = [0; 44];
        let r = playback(Format::Codec(Codec::Flac(block))).encode(&mut wire);
        if frame == [112, 57] {
            assert_eq!(r, Err(Error::Field));
        } else {
            assert_eq!(r.unwrap().len, 44);
            assert_eq!(wire[32..40], words(&frame));
        }
    }
}
#[test]
fn aptx_address_expands_hci_order_to_three_wire_words() {
    let cmd = Configure {
        stream: stream(),
        control: CodecControl::AptxAddress([1, 2, 0x83, 0x84, 5, 0x86]),
    };
    let (header, body) = encode(&cmd);
    assert_eq!(header.opcode, q6::asm::ASM_STREAM_CMD_SET_ENCDEC_PARAM);
    assert_eq!(body, words(&[0x13201, 12, 0x83_0201, 0x84, 0x8605]));
    for n in 0..20 {
        assert_eq!(cmd.encode(&mut [0; 20][..n]), Err(Error::Short));
    }
}
