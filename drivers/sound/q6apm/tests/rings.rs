//! Free-running rings and their position record.
mod common;
use audioreach::apm::{EVENT_ID_SH_MEM_PULL_PUSH_MODE_WATERMARK as WATERMARK, Watermarks};
use common::{Memory, PULL, PUSH, RING, sim};
use proptest::prelude::*;
use q6apm::{Direction, Error, Fault, Graph, Invalid, Layout, Payload, SharedStream};
use q6apm_model::Port;
const LAYOUT: Layout = Layout {
    bytes: 1024,
    frame: 4,
    rate: 48000,
};
#[test]
fn playback_follows_the_cursor() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    let mut graph = Graph::<1>::new(RING).unwrap();
    let mut pcm = SharedStream::new(
        s.alloc(4096, 4096),
        s.alloc(4096, 4096),
        PULL,
        Direction::Playback,
    )
    .unwrap();
    s.run(async {
        graph.open(&s, &mut c).await?;
        pcm.open(&s, &mut c, &graph, LAYOUT).await?;
        let marks = Watermarks {
            instance: PULL,
            step: 256,
            levels: 4,
        };
        graph.watermarks(&s, &mut c, marks).await?;
        graph.prepare(&s, &mut c).await
    })
    .unwrap();
    assert_eq!(pcm.try_position(&s, c.channel()), Ok(None));
    assert_eq!(pcm.write(&s, c.channel(), &[1; 2000]), Ok(1024));
    assert_eq!(pcm.write(&s, c.channel(), &[1; 4]), Ok(0));
    assert_eq!(
        pcm.write(&s, c.channel(), &[1; 3]),
        Err(Error::Invalid(Invalid::Range))
    );
    s.run(graph.start(&s, &mut c)).unwrap();
    s.with_device(|m, cx| m.advance(cx, PULL, 600, 3125));
    for level in [256, 512] {
        let event = c.receive(&s).unwrap().unwrap();
        assert_eq!(event.payload, Payload::Event(WATERMARK, Some(level)));
    }
    let p = s.run(pcm.position(&s, c.channel())).unwrap();
    assert_eq!((p.advanced, p.available, p.lost), (600, 600, 0));
    assert_eq!(p.position.timestamp, 3125);
    assert_eq!(pcm.write(&s, c.channel(), &[2; 400]), Ok(400));
    assert_eq!((pcm.offset(), pcm.available()), (400, 200));
    s.with_device(|m, cx| m.advance(cx, PULL, 824, 7000));
    let p = pcm.try_position(&s, c.channel()).unwrap().unwrap();
    assert_eq!((p.advanced, p.available, p.lost), (824, 1024, 0));
    s.with_device(|m, _| {
        assert_eq!(m.output, [[1; 1024].as_slice(), &[2; 400]].concat());
    });
    // The DSP runs into data that the host did not replace.
    s.with_device(|m, cx| m.advance(cx, PULL, 100, 7500));
    let p = pcm.try_position(&s, c.channel()).unwrap().unwrap();
    assert_eq!((p.lost, p.available), (100, 0));
    assert!(pcm.needs_realign());
    assert_eq!(
        pcm.write(&s, c.channel(), &[3; 4]),
        Err(Error::Invalid(Invalid::Realign))
    );
    assert_eq!(pcm.realign(&s, c.channel()).unwrap().unwrap().index, 500);
    assert_eq!((pcm.offset(), pcm.available()), (500, 1024));
    // A whole revolution later the index alone proves nothing.
    s.with_device(|m, cx| m.advance(cx, PULL, 1024, 7500 + 5334));
    assert!(pcm.try_position(&s, c.channel()).unwrap().unwrap().late);
    assert!(pcm.needs_realign());

    assert_eq!(
        s.run(pcm.close(&s, &mut c, &graph)),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.run(async {
        graph.stop(&s, &mut c).await?;
        graph.close(&s, &mut c).await?;
        pcm.close(&s, &mut c, &graph).await
    })
    .unwrap();
    assert!(pcm.into_buffers().is_ok());
    assert_eq!(c.channel().owned(), 0);
}
#[test]
fn a_torn_or_wild_position_moves_nothing() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut c = c.bind(&mut port);
    let mut graph = Graph::<1>::new(RING).unwrap();
    let record = s.alloc(4096, 4096);
    let at = hw::DmaBuffer::bus_addr(&record);
    let mut pcm =
        SharedStream::new(s.alloc(4096, 4096), record, PULL, Direction::Playback).unwrap();
    s.run(async {
        graph.open(&s, &mut c).await?;
        pcm.open(&s, &mut c, &graph, LAYOUT).await
    })
    .unwrap();
    for index in [1024, 6, u32::MAX] {
        s.with_device(|_, cx| {
            cx.write_u32_le(at, 1);
            cx.write_u32_le(at.offset(4), index);
        });
        assert_eq!(
            pcm.realign(&s, c.channel()),
            Err(Error::Device(Fault::Position))
        );
        assert_eq!(
            pcm.try_position(&s, c.channel()),
            Err(Error::Device(Fault::Position))
        );
        assert_eq!(pcm.available(), 0);
    }
    s.with_device(|_, cx| cx.write_u32_le(at, 0));
    assert!(matches!(
        s.run(pcm.position(&s, c.channel())),
        Err(Error::Timeout { .. })
    ));
    let bad = Layout {
        bytes: 8192,
        ..LAYOUT
    };
    let mut other = SharedStream::new(
        s.alloc(4096, 4096),
        s.alloc(4096, 4096),
        PULL,
        Direction::Playback,
    )
    .unwrap();
    assert_eq!(
        s.run(other.open(&s, &mut c, &graph, bad)),
        Err(Error::Invalid(Invalid::Range))
    );
}
proptest! {
    #[test]
    fn capture_returns_every_byte(steps in prop::collection::vec((1u32..200, 0usize..300), 1..40)) {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let mut port = Port(&s);
        let mut c = c.bind(&mut port);
        let mut graph = Graph::<1>::new(PUSH).unwrap();
        let mut pcm = SharedStream::new(s.alloc(4096, 4096), s.alloc(4096, 4096), PULL, Direction::Capture).unwrap();
        s.run(async {
            graph.open(&s, &mut c).await?;
            pcm.open(&s, &mut c, &graph, LAYOUT).await?;
            graph.prepare(&s, &mut c).await?;
            graph.start(&s, &mut c).await
        }).unwrap();
        let (mut got, mut all, mut now) = (Vec::<u8>::new(), Vec::<u8>::new(), 0);
        for (i, (frames, room)) in steps.into_iter().enumerate() {
            if pcm.available() + frames * 4 > LAYOUT.bytes { continue }
            let data = vec![i as u8; frames as usize * 4];
            now += u64::from(frames) * 1_000_000 / 48000;
            s.with_device(|m, cx| {
                m.input.extend(&data);
                m.advance(cx, PULL, frames * 4, now);
            });
            all.extend(data);
            let p = pcm.try_position(&s, c.channel()).unwrap().unwrap();
            prop_assert_eq!((p.advanced, p.lost), (frames * 4, 0));
            let mut b = vec![0; room * 4];
            let n = pcm.read(&s, c.channel(), &mut b).unwrap();
            got.extend(&b[..n]);
        }
        let mut b = vec![0; 1024];
        let n = pcm.read(&s, c.channel(), &mut b).unwrap();
        got.extend(&b[..n]);
        prop_assert_eq!(got, all);
    }
}
