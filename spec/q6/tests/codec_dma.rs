//! Physical AFE DMA names and downstream DAI restrictions.
use CodecDma::{Receive, Transmit, Va, WsaRx, WsaTx};
use proptest::prelude::*;
use q6::{
    Direction, Error, Layout,
    afe::{CodecDma, Data, Interface, Media, Port},
};
const PCM: Media = Media {
    rate: 48_000,
    bits: 24,
    channels: 2,
    data: Data::Pcm,
};
#[test]
fn all_codec_dma_ports() {
    type Family = (fn(u8) -> CodecDma, u16, &'static [u8]);
    let entries: [Family; 5] = [
        (WsaRx, 0xb000, &[4, 2]),
        (WsaTx, 0xb001, &[4, 2, 1]),
        (Va, 0xb021, &[8, 8, 8]),
        (Receive, 0xb030, &[2, 2, 1, 1, 6, 1, 4, 2]),
        (Transmit, 0xb031, &[3, 3, 4, 8, 8, 4]),
    ];
    for (select, base, limits) in entries {
        for (i, &limit) in limits.iter().enumerate() {
            let d = select(i as u8);
            let p = d.port().unwrap();
            assert_eq!(p.id(), base + 2 * i as u16);
            assert_eq!(
                p.direction(),
                if base & 1 == 0 {
                    Direction::Playback
                } else {
                    Direction::Capture
                }
            );
            assert_eq!(p.codec_dma(), Some(d));
            assert_eq!(d.max_channels(), Ok(limit));
        }
        for i in [limits.len() as u8, 0x18, u8::MAX] {
            assert_eq!(select(i).port(), Err(Error::Port));
            assert_eq!(select(i).max_channels(), Err(Error::Port));
        }
    }
    assert_eq!(Port::new(0x4000).unwrap().codec_dma(), None);
}
#[test]
fn media_profile() {
    let cfg = |dma: CodecDma, m| dma.linux(Layout::Instances, m, 0x81);
    let sparse = cfg(Transmit(0), PCM).unwrap();
    assert_eq!(sparse.interface, Interface::CodecDma(0x81));
    assert_eq!(cfg(Receive(2), PCM), Err(Error::Channel));
    assert_eq!(cfg(WsaTx(2), PCM), Err(Error::Channel));
    let native = Media {
        rate: 44_100,
        ..PCM
    };
    assert_eq!(cfg(Transmit(5), native), Err(Error::Format));
    assert!(cfg(Receive(1), native).is_ok());
    assert!(cfg(Va(1), native).is_ok());
    let wide = Media { bits: 32, ..PCM };
    assert!(cfg(WsaRx(0), wide).is_ok());
    assert_eq!(cfg(Va(0), wide), Err(Error::Format));
    let packed = Media {
        data: Data::Packed16,
        ..PCM
    };
    assert!(cfg(WsaTx(0), packed).is_ok());
    assert_eq!(cfg(WsaTx(1), packed), Err(Error::Format));
    assert_eq!(
        cfg(Receive(0), Media { rate: 1, ..PCM }),
        Err(Error::Format)
    );
}
proptest! {
    #[test]
    fn exact_channels(i in 0u8..10,mask:u8,count in 0u16..10){
        let d=Transmit(i);
        let media=Media{channels:count,..PCM};
        let cfg=d.linux(Layout::Legacy,media,mask);
        let fits=d.max_channels().is_ok_and(|n|count<=u16::from(n));
        prop_assert_eq!(cfg.is_ok(),fits&&mask!=0&&mask.count_ones()==u32::from(count));
    }
}
