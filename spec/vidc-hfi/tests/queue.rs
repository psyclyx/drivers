//! Queue exchange against an independent firmware side.
use hw::{BusAddr, DmaBuffer, NopHal, dma::HostDma};
use proptest::prelude::*;
use std::collections::VecDeque;
use vidc_hfi::{
    Error,
    queue::{BYTES, Exchange, Queue, text},
};

const BASE: u32 = 0x4000_0000;
const CAPACITY: u32 = 204_800;
type Host = Exchange<HostDma<Vec<u8>>>;

fn host() -> Host {
    let memory = HostDma::new(vec![0xa5; BYTES], BusAddr(BASE.into()));
    let mut x = Exchange::new(memory, BASE).unwrap();
    x.initialize(b"queues");
    x
}
fn word(x: &Host, at: usize) -> u32 {
    x.memory().read_u32_le(at)
}
// Offsets as in struct cvp_hfi_queue_header and its video twin.
fn header(q: u32) -> usize {
    288 + 56 * q as usize
}
fn data(q: u32, index: u32) -> usize {
    456 + 819_200 * q as usize + 4 * (index % CAPACITY) as usize
}
// Take one entry the way the firmware does.
fn take(x: &mut Host) -> Option<Vec<u32>> {
    let (read, write) = (word(x, header(0) + 48), word(x, header(0) + 52));
    if read == write {
        return None;
    }
    let n = word(x, data(0, read)) / 4;
    let words = (0..n).map(|i| word(x, data(0, read + i))).collect();
    let at = header(0) + 48;
    x.memory_mut().write_u32_le(at, (read + n) % CAPACITY);
    Some(words)
}
fn put(x: &mut Host, q: u32, words: &[u32]) {
    let write = word(x, header(q) + 52);
    for (i, value) in words.iter().enumerate() {
        x.memory_mut()
            .write_u32_le(data(q, write + i as u32), *value);
    }
    let next = (write + words.len() as u32) % CAPACITY;
    x.memory_mut().write_u32_le(header(q) + 52, next);
}
fn entry(n: usize, seed: u32) -> Vec<u32> {
    let mut words: Vec<u32> = (0..n as u32).map(|i| seed.wrapping_add(i)).collect();
    words[0] = 4 * n as u32;
    words
}

#[test]
fn table_layout() {
    let x = host();
    let table: Vec<u32> = (0..6).map(|i| word(&x, 4 * i)).collect();
    assert_eq!(table, [0, 456, 288, 56, 3, 3]);
    let mut name = [0xff; 8];
    x.memory().read_bytes(32, &mut name);
    assert_eq!(&name, b"queues\0\0");
    for q in 0..3 {
        let fields: Vec<u32> = (0..14).map(|i| word(&x, header(q) + 4 * i)).collect();
        let arm = u32::from(q != 2);
        let address = BASE + 456 + 819_200 * q;
        assert_eq!(
            fields,
            [
                1,
                address,
                0x0101_0000 | q,
                CAPACITY,
                0,
                0,
                1,
                1,
                arm,
                0,
                0,
                0,
                0,
                0
            ]
        );
    }
}
#[test]
fn short_region_is_refused() {
    let memory = HostDma::new(vec![0; BYTES - 1], BusAddr(BASE.into()));
    assert_eq!(Exchange::new(memory, BASE).err(), Some(Error::Space));
}
#[test]
fn a_batch_is_published_at_once() {
    let mut x = host();
    {
        let mut batch = x.batch(&NopHal).unwrap();
        batch.push(&entry(3, 7)).unwrap();
        assert_eq!(batch.push(&[8, 1, 2]), Err(Error::Length));
        assert_eq!(batch.push(&[]), Err(Error::Length));
        batch.push(&entry(2, 9)).unwrap();
    }
    assert_eq!(take(&mut x), None);
    let mut batch = x.batch(&NopHal).unwrap();
    batch.push(&entry(3, 7)).unwrap();
    batch.push(&entry(2, 9)).unwrap();
    // The table asks for the first doorbell.
    assert!(batch.commit());
    assert_eq!(take(&mut x), Some(entry(3, 7)));
    assert_eq!(take(&mut x), Some(entry(2, 9)));
    assert_eq!(take(&mut x), None);
    assert!(!x.batch(&NopHal).unwrap().commit());
}
#[test]
fn damaged_headers_are_refused() {
    for (field, value) in [(0, 0), (4, 1), (8, 0), (12, 1), (32, 2), (36, 2), (52, 3)] {
        let mut x = host();
        x.memory_mut().write_u32_le(header(0) + field, value);
        assert_eq!(x.batch(&NopHal).err(), Some(Error::Ring), "{field}");
        let mut x = host();
        let at = header(1) + if field == 52 { 48 } else { field };
        x.memory_mut().write_u32_le(at, value);
        let got = x.fetch(&NopHal, Queue::Message, &mut [0; 8]);
        assert_eq!(got, Err(Error::Ring), "{field}");
    }
}
#[test]
fn an_oversized_entry_stays() {
    let mut x = host();
    put(&mut x, 1, &entry(9, 3));
    let mut dst = [0; 9];
    assert_eq!(
        x.fetch(&NopHal, Queue::Message, &mut dst[..8]),
        Err(Error::Length)
    );
    let got = x.fetch(&NopHal, Queue::Message, &mut dst).unwrap().unwrap();
    assert_eq!((got.words, got.doorbell), (9, false));
    assert_eq!(dst[..], entry(9, 3));
}
#[test]
fn log_text_ends_at_zero() {
    let words = [u32::from_le_bytes(*b"EVA "), u32::from_le_bytes(*b"up\0x")];
    let mut dst = [0; 4];
    assert_eq!(text(&words, &mut dst), 6);
    assert_eq!(&dst, b"EVA ");
}

proptest! {
    // Long entries reach the wrap within a few steps.
    #![proptest_config(ProptestConfig::with_cases(24))]
    #[test]
    fn both_directions_keep_order(
        steps in prop::collection::vec((0..4_u8, 1000..3072_usize, any::<u32>()), 1..400)
    ) {
        let mut x = host();
        let (mut commands, mut messages) = (VecDeque::new(), VecDeque::new());
        let used = |list: &VecDeque<Vec<u32>>| list.iter().map(Vec::len).sum::<usize>();
        let mut dst = vec![0; 3072];
        for (step, n, seed) in steps {
            let words = entry(n, seed);
            match step {
                0 => {
                    let fits = used(&commands) + n < CAPACITY as usize;
                    let mut batch = x.batch(&NopHal).unwrap();
                    let result = batch.push(&words);
                    prop_assert_eq!(result, if fits { Ok(()) } else { Err(Error::Space) });
                    let _: bool = batch.commit();
                    if fits {
                        commands.push_back(words);
                    }
                }
                1 => prop_assert_eq!(take(&mut x), commands.pop_front()),
                2 if used(&messages) + n < CAPACITY as usize => {
                    put(&mut x, 1, &words);
                    messages.push_back(words);
                }
                _ => {
                    let got = x.fetch(&NopHal, Queue::Message, &mut dst).unwrap();
                    let got = got.map(|f| dst[..f.words].to_vec());
                    prop_assert_eq!(got, messages.pop_front());
                }
            }
        }
    }
}
