//! Gapless decoder selection, output hold and zero-length marker ABI.
mod common;
use common::{encode, words};
use q6::{
    Command, Direction, Error, Reply, Service,
    asm::{
        self, Completion, Stream, Transfer,
        codec::{Aac, Flac},
        gapless::{Decoder, Marker, Track, other},
    },
    memory::Handle,
    pcm,
};
fn track(decoder: Decoder) -> Track {
    Track {
        decoder,
        topology: 6,
        bits: 24,
        low_latency: false,
        initial: 256,
        trailing: 32,
    }
}
fn pcm() -> pcm::Format {
    pcm::Format {
        bits: 24,
        word: 32,
        channels: pcm::Channels::standard(2, false).unwrap(),
        rate: 48_000,
        big_endian: false,
        mode: pcm::Mode::Default,
    }
}
fn flac() -> Flac {
    Flac {
        present: true,
        channels: 2,
        block: [4096, 8192],
        frame: [100, 4096],
        rate: 48_000,
        bits: 24,
        md5: [7; 16],
    }
}

#[test]
fn alternating_ids_and_output_holds() {
    let a = Stream::new(15, 1).unwrap();
    let b = other(a).unwrap();
    assert_eq!(b.port(), 0x0f02);
    assert_eq!(other(b), Ok(a));
    assert_eq!(other(Stream::new(1, 3).unwrap()), Err(Error::Port));
    for (decoder, id, hold, update) in [
        (Decoder::Mp3(8000), 0x0001_0be9, 163, false),
        (Decoder::Ac3(16_000), 0x0001_0dee, 67, false),
        (Decoder::Eac3(48_000), 0x0001_0def, 0, false),
        (
            Decoder::Aac(Aac {
                framing: 1,
                object: 2,
                channels: 2,
                rate: 11_025,
            }),
            0x0001_0da6,
            60,
            true,
        ),
        (Decoder::Flac(flac()), 0x0001_0c16, 45, true),
        (Decoder::Pcm(pcm::Version::V5, pcm()), 0x0001_3222, 0, true),
    ] {
        assert_eq!(decoder.delay_ms(), Ok(hold));
        let t = track(decoder);
        let open = t.open(a).unwrap();
        assert_eq!(open.direction, Direction::Playback);
        let (c, data) = encode(&open);
        assert_eq!(c.opcode, asm::ASM_STREAM_CMD_OPEN_WRITE_V3);
        assert_eq!(c.source, a.port());
        assert_eq!(data, words(&[0x8000_0000, 0x0018_0000, 6, id]));
        let cmd = decoder.media(b);
        assert_eq!(cmd.is_some(), update);
        if let Some(cmd) = cmd {
            let (header, _) = encode(&cmd);
            assert_eq!(header.source, b.port());
            assert_eq!(header.opcode, asm::ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2);
        }
    }
}
#[test]
fn only_per_track_parameters_can_change() {
    let t = track(Decoder::Flac(flac()));
    let second = Track {
        decoder: Decoder::Flac(Flac {
            rate: 96_000,
            ..flac()
        }),
        initial: 0,
        trailing: 777,
        ..t
    };
    assert!(t.compatible(second));
    for incompatible in [
        Track { topology: 7, ..t },
        Track { bits: 16, ..t },
        Track {
            low_latency: true,
            ..t
        },
        track(Decoder::Mp3(48_000)),
    ] {
        assert!(!t.compatible(incompatible));
    }
    let stream = Stream::new(2, 1).unwrap();
    assert_eq!(track(Decoder::Mp3(0)).open(stream), Err(Error::Format));
    assert_eq!(track(Decoder::Eac3(5000)).open(stream), Err(Error::Format));
    assert_eq!(Track { bits: 8, ..t }.open(stream), Err(Error::Format));
    assert!(
        track(Decoder::Pcm(pcm::Version::V3, pcm()))
            .open(stream)
            .is_err()
    );
    let fast = Track {
        low_latency: true,
        ..t
    }
    .open(stream)
    .unwrap();
    assert_eq!(&encode(&fast).1[..4], &0x9000_0000u32.to_le_bytes());
}
fn marker() -> Marker {
    Marker {
        stream: Stream::new(3, 2).unwrap(),
        handle: Handle::new(Service::Asm, 17).unwrap(),
        address: 0x0003_9000_00e0,
    }
}
#[test]
fn marker_is_separate_from_dma_data() {
    let m = marker();
    let (header, b) = encode(&m);
    assert_eq!(header.source, m.stream.port());
    assert_eq!(header.opcode, asm::ASM_DATA_CMD_WRITE_V2);
    assert_eq!(
        header.reply,
        Reply::Event(asm::ASM_DATA_EVENT_WRITE_DONE_V2)
    );
    assert_eq!(b, words(&[0x9000_00e0, 3, 17, 0, 0, 0, 0, 0]));
    assert_eq!(Marker::parse(m.stream, &b), Ok(m));
    assert!(Transfer::parse(m.stream, header.opcode, &b).is_err());
    for n in 0..32 {
        assert_eq!(Marker::parse(m.stream, &b[..n]), Err(Error::Length));
    }
    for i in 12..32 {
        let mut bad = b.clone();
        bad[i] = 1;
        assert_eq!(Marker::parse(m.stream, &bad), Err(Error::Field));
    }
    for bad in [
        Marker {
            stream: Stream::new(3, 4).unwrap(),
            ..m
        },
        Marker {
            address: m.address + 1,
            ..m
        },
        Marker {
            handle: Handle::new(Service::Afe, 17).unwrap(),
            ..m
        },
    ] {
        assert!(bad.encode(&mut [0; 32]).is_err());
    }
}
#[test]
fn marker_requires_matching_dma_handback() {
    let m = marker();
    let mut done = Completion {
        address: m.address,
        handle: m.handle,
        status: 7,
        capture: None,
    };
    assert_eq!(m.status(done), Ok(7));
    done.status = 0;
    assert_eq!(m.status(done), Ok(0));
    done.address += 1;
    assert_eq!(m.status(done), Err(Error::Address));
    done.address -= 1;
    done.handle = Handle::new(Service::Asm, 23).unwrap();
    assert_eq!(m.status(done), Err(Error::Handle));
}
