//! Framing, contention and packing regressions.
use proptest::prelude::*;
use serial_audio::{Endpoint, Error, Frame, Idle, Link, Sync, Timing};

fn tdm() -> Frame {
    Frame::new(Timing::DSP_A, 48_000, 8, 32).unwrap()
}
fn host() -> Endpoint {
    Endpoint {
        frame: tdm(),
        provider: true,
        rx: 0b1010,
        tx: 3,
        idle: Idle::Drive,
    }
}
fn peripheral(tx: u64) -> Endpoint {
    Endpoint {
        frame: tdm(),
        provider: false,
        rx: 3,
        tx,
        idle: Idle::Release,
    }
}

#[test]
fn physical_geometry() {
    let frame = tdm();
    assert_eq!(
        (frame.rate(), frame.width(), frame.slots()),
        (48_000, 32, 8)
    );
    assert_eq!(frame.bclk(), 12_288_000);
    assert_eq!(frame.bytes(), 32);
    assert_eq!(frame.timing().delay, 1);
    assert_eq!(frame.byte_offset(7), Ok(28));
    assert_eq!(frame.offset(8), Err(Error::Slot));
    assert_eq!(frame.bitmap([0, 5, 7]), Ok(0xa1));
    assert_eq!(frame.bitmap([0, 5, 0]), Err(Error::Slot));
    assert_eq!(frame.bitmap([0, 8]), Err(Error::Slot));
    assert_eq!(frame.add(1 << 16, 0), Err(Error::Slot));
    let narrow = Frame::new(Timing::DSP_B, 1, 2, 17).unwrap();
    assert_eq!(narrow.byte_offset(1), Err(Error::Alignment));
}
#[test]
fn invalid_geometry() {
    for (rate, slots, width) in [(1, 0, 16), (1, 65, 16), (0, 2, 16), (1, 1, 0), (1, 1, 65)] {
        assert_eq!(
            Frame::new(Timing::DSP_A, rate, slots, width),
            Err(Error::Geometry)
        );
    }
    for (sync, delay, slots) in [(Sync::I2s, 1, 3), (Sync::I2s, 0, 2), (Sync::Long, 3, 8)] {
        assert_eq!(
            Frame::new(
                Timing {
                    sync,
                    delay,
                    ..Timing::I2S
                },
                1,
                slots,
                16
            ),
            Err(Error::Geometry)
        );
    }
    assert_eq!(Frame::new(Timing::DSP_A, u32::MAX, 1, 2), Err(Error::Clock));
    let full = Frame::new(Timing::DSP_A, 384_000, 64, 64).unwrap();
    assert_eq!(full.mask(), u64::MAX);
    assert_eq!(full.add(0, 63), Ok(1 << 63));
    assert_eq!(full.bytes(), 512);
}
#[test]
fn explicit_clocks_and_polarity() {
    let host = Endpoint {
        provider: false,
        ..host()
    };
    let mut codecs = [peripheral(2), peripheral(8)];
    assert_eq!(Link::check(host, &codecs, false), Err(Error::Provider));
    Link::check(host, &codecs, true).unwrap();
    codecs[0].provider = true;
    Link::check(host, &codecs, false).unwrap();
    assert_eq!(Link::check(host, &codecs, true), Err(Error::Provider));
    codecs[1].provider = true;
    assert_eq!(Link::check(host, &codecs, false), Err(Error::Provider));
    codecs[1].provider = false;
    codecs[1].frame = Frame::new(Timing::DSP_A.polarity(true, false), 48_000, 8, 32).unwrap();
    assert_eq!(Link::check(host, &codecs, false), Err(Error::Timing));
}
#[test]
fn idle_drive_conflicts_with_live_transmitter() {
    let one = Endpoint {
        idle: Idle::Drive,
        ..peripheral(10)
    };
    Link::check(host(), &[one], false).unwrap();
    Link::check(host(), &[one, peripheral(0)], false).unwrap();
    let silent = Endpoint { tx: 0, ..one };
    assert_eq!(
        Link::check(host(), &[peripheral(10), silent], false),
        Err(Error::Contention)
    );
    assert_eq!(
        Link::check(host(), &[one, peripheral(4)], false),
        Err(Error::Contention)
    );
}
#[test]
fn inputs_may_be_shared_across_devices() {
    let linked = Link::check(
        host(),
        &[peripheral(2), peripheral(8), peripheral(0)],
        false,
    )
    .unwrap();
    assert_eq!(
        linked,
        Link {
            playback: 3,
            capture: 10
        }
    );
    assert_eq!(
        Link::check(host(), &[peripheral(10), peripheral(8)], false),
        Err(Error::Contention)
    );
    assert_eq!(
        Link::check(host(), &[peripheral(10), peripheral(256)], false),
        Err(Error::Slot)
    );
    assert_eq!(
        Link::check(host(), &[peripheral(8)], false),
        Err(Error::Undriven)
    );
    assert_eq!(
        Link::check(
            host(),
            &[Endpoint {
                rx: 4,
                ..peripheral(10)
            }],
            false
        ),
        Err(Error::Undriven)
    );
}
#[test]
fn signed_stereo() {
    let stereo = Frame::new(Timing::I2S, 44_100, 2, 32).unwrap();
    let mut data = [0xff; 8];
    stereo.write(&mut data, 0, 24, -2).unwrap();
    stereo.write(&mut data, 1, 16, 1234).unwrap();
    assert_eq!(data, [255, 255, 254, 0, 4, 210, 0, 0]);
    assert_eq!(stereo.read(&data, 0, 24), Ok(-2));
    assert_eq!(stereo.read(&data, 1, 16), Ok(1234));
    assert_eq!(stereo.read(&data, 0, 16), Ok(-1));
}
#[test]
fn errors_do_not_clobber_data() {
    let mut bits = [42; 32];
    for (slot, word, value, error) in [
        (0, 0, 0, Error::Geometry),
        (0, 33, 0, Error::Geometry),
        (9, 8, 4, Error::Slot),
        (2, 1, 1, Error::Sample),
        (2, 8, -129, Error::Sample),
    ] {
        assert_eq!(tdm().write(&mut bits, slot, word, value), Err(error));
        assert_eq!(bits, [42; 32]);
    }
    assert_eq!(tdm().write(&mut bits[..31], 0, 24, 1), Err(Error::Length));
    assert_eq!(tdm().read(&bits[..31], 0, 24), Err(Error::Length));
    assert_eq!(bits, [42; 32]);
}

proptest! {
#[test]
fn arbitrary_bit_layout(slots in 1u8..=64,width in 1u8..=64,index in any::<u8>(),bits in 1u8..=32,sample in any::<i32>()){
let frame=Frame::new(Timing::DSP_A,1,slots,width).unwrap();
let word=bits.min(width);
let sample=sample>>(32-word);
let slot=index%slots;
let mut data=[0x55;512];
frame.write(&mut data,slot,word,sample).unwrap();
prop_assert_eq!(frame.read(&data,slot,word),Ok(sample));
for bit in 0..usize::from(frame.bits()){
let start=usize::from(frame.offset(slot).unwrap());
if bit<start||bit>=start+usize::from(width){
prop_assert_eq!(data[bit/8]&(128>>(bit%8)),0x55&(128>>(bit%8)));
}else if bit>=start+usize::from(word){
prop_assert_eq!(data[bit/8]&(128>>(bit%8)),0);
}
}
}
#[test]
fn bitmap_matches_distinct_slots(values in prop::collection::vec(0u8..64,0..65)){
let frame=Frame::new(Timing::DSP_A,1,64,32).unwrap();
let set=values.iter().fold(0u64,|set,&slot|set|(1<<slot));
let result=frame.bitmap(values.iter().copied());
prop_assert_eq!(result.is_ok(),values.len()==set.count_ones()as usize);
if let Ok(v)=result{prop_assert_eq!(v,set)}
}
}
