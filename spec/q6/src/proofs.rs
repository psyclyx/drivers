//! Bounded wire invariants.
use crate::{
    Command, Id, Layout, Parameter, Service,
    afe::{Config, Data, Interface, Media, Port},
    asm::{Block, Boundary, Metadata, Stream, Timestamp, Transfer},
    avcs::Firmware,
    memory::{Handle, Region},
};
#[kani::proof]
fn service_count() {
    let bytes: [u8; 44] = kani::any();
    if let Ok(info) = Firmware::parse(&bytes) {
        assert!(info.services().len() <= 2);
    }
}
#[kani::proof]
fn session_and_stream_namespaces() {
    let port: u16 = kani::any();
    if let Ok(id) = Stream::from_port(port) {
        assert_eq!(id.port(), port);
        assert!((1..=15).contains(&id.session()));
        assert!((1..=8).contains(&id.number()));
        assert_eq!(Stream::new(id.session(), id.number()), Ok(id));
    }
}
#[kani::proof]
fn map_containment_is_nonwrapping() {
    let a = Region {
        address: kani::any(),
        bytes: kani::any(),
    };
    let b = Region {
        address: kani::any(),
        bytes: kani::any(),
    };
    if a.contains(b) {
        assert!(b.bytes > 0);
        assert!(a.address <= b.address);
        assert!(a.address + u64::from(a.bytes) >= b.address + u64::from(b.bytes));
    }
}
#[kani::proof]
fn metadata_cannot_overlap_samples() {
    let capacity: u32 = kani::any();
    let m = Metadata {
        offset: kani::any(),
        bytes: kani::any(),
        timestamp: None,
        descriptors: true,
        frames: kani::any(),
        sequence: 0,
    };
    if m.check(capacity).is_ok() {
        assert!(m.offset + m.bytes <= capacity);
        assert!(24 * m.frames <= m.offset);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn parameter_roundtrip() {
    let payload: [u8; 4] = kani::any();
    let extended: bool = kani::any();
    let layout = if extended {
        Layout::Instances
    } else {
        Layout::Legacy
    };
    let p = Parameter {
        id: Id {
            module: kani::any(),
            instance: if extended { kani::any() } else { 0 },
            parameter: kani::any(),
        },
        data: &payload,
    };
    let mut buf = [0; 20];
    let n = p.encode(layout, &mut buf).unwrap();
    let (parsed, rest) = Parameter::parse(layout, &buf[..n]).unwrap();
    assert_eq!(rest.len(), 0);
    assert_eq!(parsed, p);
}
#[kani::proof]
#[kani::unwind(5)]
fn transfer_roundtrip() {
    let mut b = [0; 32];
    let id = Stream::new(1, 1).unwrap();
    let block = Block {
        stream: id,
        handle: Handle::new(Service::Asm, 1).unwrap(),
        region: Region {
            address: 0x1000,
            bytes: kani::any(),
        },
        sequence: kani::any(),
    };
    let request = Transfer::Write(
        block,
        Boundary {
            timestamp: Timestamp::Time(kani::any()),
            frame: kani::any(),
            last: kani::any(),
        },
    );
    if let Ok(c) = request.encode(&mut b) {
        assert_eq!(c.len, b.len());
        assert_eq!(Transfer::parse(id, c.opcode, &b), Ok(request));
    } else {
        assert_eq!(block.region.bytes, 0);
    }
}
#[kani::proof]
#[kani::unwind(16)]
fn codec_dma_active_channels() {
    let mask: u8 = kani::any();
    let channels: u16 = kani::any();
    let cfg = Config {
        port: Port::new(0xb030).unwrap(),
        layout: Layout::Instances,
        media: Media {
            rate: 48000,
            bits: 24,
            channels,
            data: Data::Pcm,
        },
        interface: Interface::CodecDma(mask),
        padded: None,
    };
    let mut b = [0; 52];
    if let Ok(c) = cfg.encode(&mut b) {
        assert_eq!(c.len, b.len());
        assert_eq!(mask.count_ones(), u32::from(channels));
        assert_ne!(mask, 0);
        assert_eq!(b[50], mask);
    } else {
        assert!(mask == 0 || mask.count_ones() != u32::from(channels));
    }
}

#[kani::proof]
fn slim_port_direction() {
    let index: u8 = kani::any();
    let direction = if kani::any() {
        crate::Direction::Playback
    } else {
        crate::Direction::Capture
    };
    match crate::afe::slimbus::port(index, direction) {
        Ok(p) => {
            assert!(index < 10);
            assert_eq!(p.direction(), direction);
            assert_eq!(p.kind(), crate::afe::Kind::Slimbus);
        }
        Err(_) => assert!(index >= 10),
    }
}
#[kani::proof]
#[kani::unwind(25)]
fn slim_channels() {
    let map: [u8; 2] = kani::any();
    let device: u16 = kani::any();
    let cfg = Config {
        port: Port::new(0x4001).unwrap(),
        layout: Layout::Instances,
        media: Media {
            rate: 48000,
            bits: 16,
            channels: 2,
            data: Data::Pcm,
        },
        interface: Interface::Slimbus(device, &map),
        padded: None,
    };
    let mut b = [0; 60];
    let valid = device <= 1 && map[0] >= 128 && map[1] >= 128 && map[0] != map[1];
    if let Ok(c) = cfg.encode(&mut b) {
        assert!(valid);
        assert_eq!(c.len, b.len());
        assert_eq!(b[40], device as u8);
        assert_eq!(&b[48..50], &map);
        assert_eq!(&b[50..56], &[0; 6]);
    } else {
        assert!(!valid);
    }
}

#[kani::proof]
fn voice_mapping_avoids_descriptor() {
    let m = crate::voice::Map {
        table: kani::any(),
        block: Region {
            address: kani::any(),
            bytes: kani::any(),
        },
    };
    if m.check().is_ok() {
        assert!(
            m.table + 24 <= m.block.address
                || m.table >= m.block.address + u64::from(m.block.bytes)
        );
        assert_eq!(m.table % 128, 0);
        assert_eq!(m.block.bytes % 4096, 0);
        assert!(m.block.bytes >= 4096);
    }
}
#[kani::proof]
fn voice_exchange_is_disjoint() {
    let block = Region {
        address: kani::any(),
        bytes: kani::any(),
    };
    if let Ok(x) = crate::voice::Exchange::new(kani::any(), block) {
        assert!(block.contains(x.page(true)));
        assert!(block.contains(x.page(false)));
        assert!(x.decoder + 4096 <= x.encoder);
        assert_ne!(x.handle, 0);
    }
}
#[kani::proof]
fn voice_packet_extent_is_checked() {
    let bytes: [u8; 27] = kani::any();
    if let Ok(p) = crate::voice::Packet::parse(&bytes) {
        let count = u32::from_le_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]);
        assert_eq!(p.frame.bytes.len(), count as usize);
        assert!(count <= 15);
    }
}
#[kani::proof]
fn voice_ramp_bounds() {
    let ms: u16 = kani::any();
    let step: u32 = kani::any();
    let cmd = crate::voice::Command::Volume(step, ms);
    let mut bytes = [0xff; 8];
    let result = cmd.write(&mut bytes);
    assert_eq!(result.is_ok(), ms <= 5000);
    if ms <= 5000 {
        assert_eq!(result, Ok(8));
        assert_eq!(crate::wire::get32(&bytes, 2), Ok(step));
        assert_eq!(crate::wire::get16(&bytes, 6), Ok(ms));
    }
}

#[kani::proof]
fn listen_sessions_and_tokens() {
    let port: u16 = kani::any();
    let seq: u16 = kani::any();
    if let Ok(session) = crate::lsm::Session::from_port(port) {
        assert_eq!(session.port(), port);
        assert!((1..=8).contains(&session.id()));
        let t = session.token(seq, true);
        assert_ne!(session.token(seq, false), t);
        assert_eq!((t >> 8) as u8, session.id());
        assert_eq!((t >> 16) as u16, seq);
    }
}
#[kani::proof]
fn generic_detection_does_not_include_padding() {
    let bytes: [u8; 20] = kani::any();
    let decoded = crate::lsm::Detection::parse(crate::lsm::opcode::GENERIC, &bytes);
    let size = usize::from(u16::from_le_bytes([bytes[2], bytes[3]]));
    assert_eq!(decoded.is_ok(), size <= 16);
    if let Ok(d) = decoded {
        assert_eq!(d.data.len(), size);
        assert!(d.generic);
        assert!(d.timestamp.is_none());
    }
}
#[kani::proof]
fn completed_lookahead_is_within_the_loan() {
    use crate::lsm::ReadDone;
    let data = Region {
        address: kani::any(),
        bytes: kani::any(),
    };
    let a = crate::memory::External {
        handle: Handle::new(Service::Lsm, 9).unwrap(),
        data,
    };
    let d = ReadDone {
        status: 0,
        address: kani::any(),
        handle: kani::any(),
        bytes: kani::any(),
        offset: kani::any(),
        timestamp: None,
        flags: 0,
    };
    if d.check(a).is_ok() {
        assert_eq!(d.handle, 9);
        assert_eq!(d.address, data.address);
        assert!(d.offset + d.bytes <= data.bytes);
        assert!(
            d.address + u64::from(d.offset) + u64::from(d.bytes)
                <= data.address + u64::from(data.bytes)
        );
    }
}
#[kani::proof]
fn listen_parameter_header_width() {
    let bytes: u32 = kani::any();
    let id = Id::new(kani::any(), kani::any());
    let mut buf = [0xff; 12];
    let v = crate::lsm::Layout::V1.prefix(id, bytes, &mut buf);
    assert_eq!(v.is_ok(), u16::try_from(bytes).is_ok());
    assert_eq!(crate::lsm::Layout::V2.prefix(id, bytes, &mut buf), Ok(12));
    assert_eq!(crate::wire::get32(&buf, 8), Ok(bytes));
    assert_eq!(crate::wire::get32(&buf, 4), Ok(id.parameter));
}

#[kani::proof]
#[kani::unwind(22)]
fn mi2s_group_encoding() {
    let mode: u16 = kani::any();
    let result = crate::afe::i2s_lines(mode);
    assert_eq!(result.is_ok(), (1..=19).contains(&mode));
    if let Ok(lines) = result {
        assert!(lines != 0);
        assert_eq!(crate::afe::i2s_mode(lines).unwrap(), mode);
    }
}
