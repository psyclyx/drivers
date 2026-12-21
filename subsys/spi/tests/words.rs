//! Wide SPI words, numeric FIFO loads, alignment and wire order.
use hw::{Kind, NopHal};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use spi::{Client, Mode, Transfer, Word, WordCursor, Words};
use spi_model::{Fault, Loopback, SimSpi, TargetBus};
const DEVICE: Client = Client {
    cs: 3,
    max_hz: 5_000_000,
    mode: Mode::Mode0,
};
const ALL: [Word; 5] = [Word::Byte, Word::Be16, Word::Le16, Word::Be32, Word::Le32];
#[test]
fn numeric_order() {
    for (word, wire) in [
        (Word::Byte, [1, 2, 3, 4]),
        (Word::Be16, [1, 2, 3, 4]),
        (Word::Le16, [2, 1, 4, 3]),
        (Word::Be32, [1, 2, 3, 4]),
        (Word::Le32, [4, 3, 2, 1]),
    ] {
        let mut b = SimSpi::new(TargetBus::default().with(3, Loopback));
        let s = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut rx = [0; 4];
        let mut tail = [0; 4];
        s.run(b.transfer_words(
            &NopHal,
            DEVICE,
            word,
            &mut [
                Transfer::Write(&[5; 4]),
                Transfer::Duplex(&[1, 2, 3, 4], &mut rx),
                Transfer::Read(&mut tail, 0xf3),
            ],
        ))
        .unwrap();
        assert_eq!(b.bus.messages, [(3, [[5; 4], wire, [0xf3; 4]].concat())]);
        assert_eq!(rx, [1, 2, 3, 4]);
        assert_eq!(tail, [0xf3; 4]);
        assert!(b.bus.active().is_none());
    }
}
#[test]
fn validate_each_phase_before_select() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimSpi::default();
    for word in &ALL[1..] {
        assert_eq!(
            s.run(b.transfer_words(
                &NopHal,
                DEVICE,
                *word,
                &mut [Transfer::Write(&[1]), Transfer::Read(&mut [0; 3], 0)]
            )),
            Err(Kind::Invalid)
        );
        assert_eq!(
            s.run(b.transfer_words(
                &NopHal,
                DEVICE,
                *word,
                &mut [Transfer::Duplex(&[1; 4], &mut [0; 8])]
            )),
            Err(Kind::Invalid)
        );
    }
    assert_eq!(b.bus.messages.len(), 0);
}
#[test]
fn interrupted_32_bit_word() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    for offset in 0..8 {
        let mut b = SimSpi::new(TargetBus::default().with(3, Loopback));
        b.inject(Fault::FailAfter(offset));
        let mut rx = [0; 8];
        assert_eq!(
            s.run(b.transfer_words(
                &NopHal,
                DEVICE,
                Word::Le32,
                &mut [Transfer::Duplex(&[1, 2, 3, 4, 5, 6, 7, 8], &mut rx)]
            )),
            Err(Kind::Device)
        );
        assert_eq!(b.bus.messages[0].1, &[4, 3, 2, 1, 8, 7, 6, 5][..offset]);
        assert_eq!(rx[..4], if offset < 4 { [0; 4] } else { [1, 2, 3, 4] });
        assert_eq!(rx[4..], [0; 4]);
        assert!(b.bus.active().is_none());
    }
}
proptest! {
    #[test]
    fn raw_and_numeric_output(mut bytes in prop::collection::vec(any::<u8>(),4..100),index in 0usize..5){
        let word=ALL[index];
        let n=word.bytes();
        bytes.truncate(bytes.len()/n*n);
        let mut rx=vec![0;bytes.len()];
        let mut message=[Transfer::Duplex(&bytes,&mut rx)];
        let mut c=WordCursor::new(&mut message,word).unwrap();
        prop_assert_eq!(c.total(),bytes.len());
        for chunk in bytes.chunks(n){
            let raw=c.output_le().unwrap();
            prop_assert_eq!(&raw.to_le_bytes()[..n],chunk);
            prop_assert!(c.input(word.convert_le(raw)));
            prop_assert!(!c.input(0));
        }
        prop_assert_eq!(c.remaining(),0);
        prop_assert!(c.complete());
        prop_assert_eq!(bytes,rx);
    }
}
