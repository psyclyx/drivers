//! Symbolic packet and ring invariants.
use crate::{
    Command, Domain, Error, Frame, MESSAGE_BYTES, Opcode, Region, packet_words, ring::Ring,
};

#[kani::proof]
fn packet_size() {
    let n: u32 = kani::any();
    let words = packet_words(n);
    assert_eq!(words.is_ok(), n >= 8 && n <= MESSAGE_BYTES && n % 4 == 0);
    if let Ok(words) = words {
        assert!(words >= 2 && words * 4 == n);
    }
}

#[kani::proof]
fn queue_validation() {
    let cap: u32 = kani::any();
    let r: u32 = kani::any();
    let w: u32 = kani::any();
    let result = Ring::new(cap, r, w);
    assert_eq!(
        result.is_ok(),
        cap >= 3 && cap <= u32::MAX / 4 && w < cap && r < cap
    );
    if let Ok(q) = result {
        assert_eq!(q.used() + q.free() + 1, cap);
        assert_eq!(q.front().is_none(), q.used() == 0);
    }
}

#[kani::proof]
fn split_write() {
    let cap: u32 = kani::any();
    let r: u32 = kani::any();
    let w: u32 = kani::any();
    let Ok(q) = Ring::new(cap, r, w) else { return };
    let n: u32 = kani::any();
    kani::assume(n >= 2 && n <= MESSAGE_BYTES / 4);
    let t = q.push(n * 4);
    assert_eq!(t.is_ok(), q.free() >= n);
    if let Ok(t) = t {
        assert!(t.index == w && t.first + t.second == n);
        assert!(t.first > 0 && t.index + t.first <= cap && t.second < cap && t.next < cap);
        let after = Ring::new(cap, r, t.next).unwrap();
        assert_eq!(after.used(), q.used() + n);
    }
}

#[kani::proof]
fn split_read() {
    let cap: u32 = kani::any();
    let r: u32 = kani::any();
    let w: u32 = kani::any();
    let Ok(q) = Ring::new(cap, r, w) else { return };
    let n: u32 = kani::any();
    kani::assume(n >= 2 && n <= MESSAGE_BYTES / 4);
    let t = q.pop(n * 4);
    assert_eq!(t.is_ok(), q.used() >= n);
    if let Ok(t) = t {
        assert!(t.index == r && t.first + t.second == n);
        assert!(t.first > 0 && t.index + t.first <= cap && t.second < cap && t.next < cap);
        let after = Ring::new(cap, t.next, w).unwrap();
        assert_eq!(after.used(), q.used() - n);
    }
}

#[kani::proof]
fn buffer_bounds() {
    let addr: u32 = kani::any();
    let len: u32 = kani::any();
    let offset: u32 = kani::any();
    let filled: u32 = kani::any();
    let frame = Frame {
        data: Region { addr, len },
        offset,
        filled,
        ..Frame::default()
    };
    let bounds = u64::from(addr) + u64::from(len) <= 1u64 << 32;
    let payload = u64::from(offset) + u64::from(filled) <= u64::from(len);
    assert_eq!(frame.valid(), addr != 0 && len != 0 && bounds && payload);
}

#[kani::proof]
#[kani::unwind(18)]
fn decoder_submission() {
    let addr: u32 = kani::any();
    let len: u32 = kani::any();
    let filled: u32 = kani::any();
    let time: u64 = kani::any();
    let frame = Frame {
        data: Region { addr, len },
        filled,
        time,
        ..Frame::default()
    };
    let mut dst = [0u32; 15];
    let command = Command::Empty {
        sid: 1,
        domain: Domain::Decoder,
        frame,
    };
    if frame.valid() {
        let words = command.write(&mut dst).unwrap().words();
        assert_eq!(words[0], 60);
        assert_eq!(words[1], Opcode::Empty as u32);
        assert_eq!((u64::from(words[3]) << 32) | u64::from(words[4]), time);
        assert_eq!(words[9], len);
        assert_eq!(words[10], filled);
        assert_eq!(words[12], addr);
    } else {
        assert_eq!(command.write(&mut dst), Err(Error::Value));
        for word in dst {
            assert_eq!(word, 0);
        }
    }
}

/// A timestamp record as it is in memory. Each half of the round trip is
/// proved against it: [`metadata_timestamp_write`] makes exactly these
/// bytes, [`metadata_timestamp_split`] finds the time in them and
/// [`metadata_timestamp_content`] decodes it.
fn timestamp_record(time: u64) -> [u8; 28] {
    let mut record = [0; 28];
    for (at, v) in [(0, 28), (4, 1), (8, 2), (12, 5), (16, 8)] {
        record[at] = v;
    }
    let t = time.to_le_bytes();
    for i in 0..8 {
        record[20 + i] = t[i];
    }
    record
}

#[kani::proof]
#[kani::unwind(9)]
fn metadata_timestamp_write() {
    use crate::extra::Content;
    let time: u64 = kani::any();
    let mut dest = [0; 28];
    let n = Content::Timestamp(time).write(&mut dest, 1, 2).unwrap();
    assert_eq!(n, 28);
    let i: usize = kani::any();
    kani::assume(i < n);
    assert_eq!(dest[i], timestamp_record(time)[i]);
}

#[kani::proof]
#[kani::unwind(9)]
fn metadata_timestamp_split() {
    use crate::extra::Record;
    let time: u64 = kani::any();
    let bytes = timestamp_record(time);
    let (r, end) = Record::split(&bytes).unwrap();
    assert!(end.is_empty());
    assert_eq!((r.version, r.port, r.kind), (1, 2, 5));
    assert_eq!(r.data.len(), 8);
    let i: usize = kani::any();
    kani::assume(i < 8);
    assert_eq!(r.data[i], time.to_le_bytes()[i]);
}

#[kani::proof]
#[kani::unwind(3)]
fn metadata_timestamp_content() {
    use crate::extra::{Content, Record};
    let time: u64 = kani::any();
    let r = Record {
        version: 1,
        port: 2,
        kind: 5,
        data: &time.to_le_bytes(),
    };
    let Content::Timestamp(t) = r.content().unwrap() else {
        panic!("timestamp changed type")
    };
    assert_eq!(t, time);
}

#[kani::proof]
fn metadata_envelope() {
    use crate::extra::Record;
    let bytes: [u8; 32] = kani::any();
    if let Ok((r, rest)) = Record::split(&bytes) {
        assert!(rest.len() <= 12);
        assert!(rest.len() % 4 == 0);
        assert!(r.data.len() + rest.len() <= 12);
        if r.kind == 0 {
            assert!(r.data.is_empty());
        }
    }
}

/// A checked message is covered exactly by its packets.
#[kani::proof]
#[kani::unwind(4)]
fn gen2_envelope() {
    use crate::gen2::Message;
    let mut words: [u32; 26] = kani::any();
    words[0] = 26 * 4;
    kani::assume(words[7] <= 3);
    if let Ok(message) = Message::parse(&words) {
        let mut count = 0;
        for packet in message.packets() {
            count += 1;
            let _ = packet.content();
            let _ = packet.class();
        }
        assert_eq!(count, words[7]);
        assert!(count == 1 || count == 2);
    }
}

/// Encoding a buffer loses nothing.
#[kani::proof]
#[kani::unwind(18)]
fn gen2_buffer() {
    use crate::gen2::{Buffer, Kind};
    let mut buffer = Buffer::new(Kind::Raw, kani::any(), kani::any(), kani::any());
    buffer = buffer.payload(kani::any(), kani::any());
    buffer.timestamp = kani::any();
    buffer.flags = kani::any();
    assert_eq!(Buffer::decode(&buffer.encode()), Ok(buffer));
    if buffer.valid() {
        assert!(u64::from(buffer.start) + u64::from(buffer.bytes) <= u64::from(buffer.size));
    }
}

/// The writer keeps the size and count in the header right, and a refused
/// packet changes neither.
#[kani::proof]
#[kani::unwind(10)]
fn gen2_writer() {
    use crate::gen2::{Payload, Port, Request, Writer};
    let mut scratch = [0u32; 26];
    let mut w = Writer::new(&mut scratch, kani::any(), kani::any(), kani::any()).unwrap();
    let code: u32 = kani::any();
    let value: u32 = kani::any();
    let request = Request::set(code, Port::Raw, Payload::Word(value));
    assert!(w.push(request).is_ok());
    assert!(w.words()[0] == 68 && w.words()[7] == 1);
    assert!(w.push(request).is_ok());
    assert!(w.words()[0] == 104 && w.words()[7] == 2);
    assert_eq!(w.push(request), Err(Error::Space));
    assert!(w.words()[0] == 104 && w.words()[7] == 2 && w.words().len() == 26);
}

/// The consumer index of the firmware never passes what was committed.
#[kani::proof]
#[kani::unwind(2)]
fn consumer_index_stays_behind_the_commit() {
    use crate::queue::{WORDS, advanced};
    let [previous, current, committed]: [u32; 3] = kani::any();
    kani::assume(previous < WORDS && current < WORDS && committed < WORDS);
    let ahead = |to: u32| {
        if to >= previous {
            to - previous
        } else {
            to + WORDS - previous
        }
    };
    let result = advanced(previous, current, committed);
    assert_eq!(result.is_ok(), ahead(current) <= ahead(committed));
    if let Ok(index) = result {
        assert_eq!(index, current);
    }
}
