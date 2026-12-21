//! Bidirectional PCM, compressed fragments, wraps and short transfers.
mod common;
use aoc_audio::{Capture, Data, Direction, Error, Fault, Invalid, Playback, Wait, data::remote};
use aoc_audio_model::Ring;
use common::{BUFFER, MIC, PCM};
use hw::{
    Bound,
    time::{ms, us},
};
use ipc::{Occupancy, Stream};
use proptest::prelude::*;

#[test]
fn periods_and_partial_frames() {
    let mut data = Playback::new(PCM).unwrap().data(16).unwrap();
    let mut q = Ring::new(16);
    q.limit = 5;
    let bytes = core::array::from_fn::<_, 20, _>(|n| n as u8);
    assert_eq!(data.write(&mut q, &bytes), Ok(5));
    assert_eq!(data.write(&mut q, &bytes[5..]), Ok(5));
    assert_eq!(q.consume(7), bytes[..7]);
    let p = data.progress(&mut q).unwrap();
    assert_eq!(
        (p.frames, p.bytes, p.position, p.periods, p.available),
        (1, 7, 7, 0, 13)
    );
    assert_eq!(data.write(&mut q, &bytes[10..]), Ok(5));
    assert_eq!(q.consume(1), bytes[7..8]);
    let p = data.progress(&mut q).unwrap();
    assert_eq!((p.periods, p.aligned, p.position), (1, 8, 8));
    assert_eq!(data.write(&mut q, &bytes[15..]), Ok(5));
    assert_eq!(q.consume(16), bytes[8..]);
    assert_eq!(data.progress(&mut q).unwrap().periods, 1);
    assert_eq!(data.transferred(), 20);
    assert_eq!(data.observed(), 20);
    assert_eq!(data.progress(&mut q).unwrap().periods, 0);
    assert_eq!(
        data.read(&mut q, &mut [0]),
        Err(Error::Invalid(Invalid::Direction))
    );
}
#[test]
fn capture_overrun_and_resync() {
    let mut data = Capture::new(MIC).unwrap().data(12).unwrap();
    let mut q = Ring::new(12);
    q.produce(&[1; 8]);
    assert_eq!(data.progress(&mut q).unwrap().periods, 1);
    let mut bytes = [0; 6];
    assert_eq!(data.read(&mut q, &mut bytes), Ok(6));
    assert_eq!(bytes, [1; 6]);
    q.produce(&[2; 16]);
    assert_eq!(
        data.read(&mut q, &mut bytes),
        Err(Error::Device(Fault::Overrun(6)))
    );
    assert_eq!(bytes, [1; 6]);
    assert_eq!(data.discard(&mut q, &mut bytes), Ok(6));
    assert_eq!(data.reset(&mut q), Err(Error::Device(Fault::Counter)));
    assert_eq!(data.discard(&mut q, &mut bytes), Ok(6));
    data.reset(&mut q).unwrap();
    assert_eq!(data.transferred(), 0);
    assert_eq!(data.observed(), 0);
    q.produce(&[8; 4]);
    assert_eq!(data.read(&mut q, &mut bytes), Ok(4));
    assert_eq!(bytes[..4], [8; 4]);
    assert_eq!(data.progress(&mut q).unwrap().bytes, 4);
    assert_eq!(
        data.write(&mut q, &[]),
        Err(Error::Invalid(Invalid::Direction))
    );
    q.vanish();
    assert_eq!(data.progress(&mut q), Err(Error::Gone));
}
#[test]
fn drain_waits_for_peer_and_times_out() {
    let mut data = Playback::new(PCM).unwrap().data(16).unwrap();
    let mut q = Ring::new(16);
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    assert_eq!(data.write(&mut q, &[0; 32]), Ok(16));
    assert_eq!(data.write(&mut q, &[0]), Ok(0));
    let bound = Bound::new(ms(2), us(100));
    assert!(matches!(
        s.run(data.drain(&mut q, &s, bound)),
        Err(Error::Timeout {
            waiting_for: Wait::Drain,
            ..
        })
    ));
    q.advance = 1;
    s.run(data.drain(&mut q, &s, bound)).unwrap();
    assert_eq!(data.progress(&mut q).unwrap().periods, 2);
}
#[test]
fn stale_or_inconsistent_ring_is_rejected() {
    let mut data = Data::new(Direction::Playback, BUFFER, 4, 8).unwrap();
    let mut q = Ring::new(8);
    assert_eq!(q.try_write(&[0]), Ok(1));
    assert!(data.write(&mut q, &[0]).is_err());
    assert_eq!(q.consume(8), [0]);
    assert_eq!(data.write(&mut q, &[0; 8]), Ok(8));
    q.consume(8);
    data.progress(&mut q).unwrap();
    q.try_write(&[0; 3]).unwrap();
    assert_eq!(data.progress(&mut q), Err(Error::Device(Fault::Counter)));
    let o = Occupancy {
        readable: 2,
        writable: 6,
        lost: 0,
    };
    assert_eq!(
        remote(Direction::Capture, u64::MAX - 1, 8, o),
        Err(Error::Invalid(Invalid::Count))
    );
}
proptest! {
    #[test]
    fn arbitrary_progress(actions in prop::collection::vec((0u8..64,0u8..64),1..80)){
        let mut data=Playback::new(PCM).unwrap().data(37).unwrap();
        let mut q=Ring::new(37);
        let mut previous=0u64;
        for (produce,consume) in actions{
            data.write(&mut q,&[0;64][..usize::from(produce)]).unwrap();
            let total=previous+q.consume(usize::from(consume)).len() as u64;
            let p=data.progress(&mut q).unwrap();
            prop_assert_eq!(p.bytes,total);
            prop_assert_eq!(p.periods,total/8-previous/8);
            prop_assert_eq!(p.position,(total%32) as u32);
            prop_assert_eq!(p.aligned,p.position/8*8);
            previous=total;
        }
    }
}

#[test]
fn displayport_prefill_underrun_and_reset() {
    let data = Data::new(Direction::Capture, BUFFER, 4, 24).unwrap();
    let mut dp = aoc_audio::data::DisplayPort::new(data, 16).unwrap();
    let mut q = Ring::new(24);
    q.limit = 3;
    let mut buf = [0xcc; 8];
    q.produce(&[7; 8]);
    assert_eq!(dp.period(&mut q, &mut buf), Ok(0));
    assert_eq!(buf, [0; 8]);
    q.produce(&[9; 8]);
    assert_eq!(dp.period(&mut q, &mut buf), Ok(8));
    assert_eq!(buf, [7; 8]);
    assert_eq!(dp.period(&mut q, &mut buf), Ok(8));
    assert_eq!(buf, [9; 8]);
    assert_eq!(dp.period(&mut q, &mut buf), Ok(0));
    assert_eq!(buf, [0; 8]);
    dp.reset(&mut q).unwrap();
    q.produce(&[3; 8]);
    assert_eq!(dp.period(&mut q, &mut buf), Ok(0));
}
