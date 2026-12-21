//! PIO channel width, symmetric swap and word-count programming.
mod common;
use common::*;
use exynos_usi::{Controller, Error, Invalid, State, regs, wire};
use exynos_usi_model::{Fault, SPI_CONFIG};
use hw::{
    Mmio, NopHal, Reg,
    testing::{ZeroMmio, assert_send},
    time::{ms, us},
};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use spi::{Transfer, Word, Words};

fn writes(s: &World, reg: Reg<u32>) -> Vec<u32> {
    probe::query::writes(&s.trace(), reg.offset)
        .map(|(_, value)| value as u32)
        .collect()
}
#[test]
fn width_counts_and_swapping() {
    for (word, wire, swap) in [
        (Word::Be16, [1, 2, 3, 4], 0x55),
        (Word::Le16, [2, 1, 4, 3], 0),
        (Word::Be32, [1, 2, 3, 4], 0xdd),
        (Word::Le32, [4, 3, 2, 1], 0),
    ] {
        let (s, mut c) = up(SPI_CONFIG);
        let tx = [1, 2, 3, 4].repeat(16);
        let mut rx = [0; 64];
        let mut tail = [0; 4];
        let mut phases = [
            Transfer::Duplex(&tx, &mut rx),
            Transfer::Read(&mut tail, 255),
        ];
        s.run(c.transfer_words(&s, SPI, word, &mut phases)).unwrap();
        assert_eq!(rx[..], tx);
        assert_eq!(tail, [255; 4]);
        let mut expected = wire.repeat(16);
        expected.extend([255; 4]);
        s.with_device(|m, _| assert_eq!(m.spi.messages, [(SPI.cs, expected)]));
        let packets = writes(&s, regs::S3C64XX_SPI_PACKET_CNT)
            .into_iter()
            .filter(|v| v >> 16 != 0)
            .map(|v| v & 0xffff)
            .collect::<Vec<_>>();
        let n = word.bytes() as u32;
        assert_eq!(packets, [64 / n, 4 / n]);
        assert_eq!(writes(&s, regs::S3C64XX_SPI_SWAP_CFG), [0, swap, 0]);
        assert_eq!(
            writes(&s, regs::S3C64XX_SPI_MODE_CFG),
            [0x3ff << 19, wire::spi_words(word).0, 0x3ff << 19]
        );
        assert_eq!(
            writes(&s, regs::S3C64XX_SPI_TX_DATA).len(),
            68 / word.bytes()
        );
        let mut b = [0; 3];
        s.run(SPI.write_read(&mut c, &s, &[0x33], &mut b, 0xce))
            .unwrap();
        assert_eq!(b, [0xce; 3]);
    }
}
#[test]
fn preflight_and_recovery() {
    let (s, mut c) = up(SPI_CONFIG);
    let before = s.trace().len();
    let mut bad = [Transfer::Write(&[0; 2]), Transfer::Read(&mut [0; 2], 0)];
    assert_eq!(
        s.run(c.transfer_words(&s, SPI, Word::Be32, &mut bad)),
        Err(Invalid::Length.into())
    );
    assert_eq!(s.trace().len(), before);
    for fault in [Fault::Stall, Fault::Overrun] {
        s.with_device(|m, _| m.inject(fault));
        assert!(
            s.run(c.transfer_words(&s, SPI, Word::Be32, &mut [Transfer::Write(&[1; 8])]))
                .is_err()
        );
        assert_eq!(s.mmio().read(regs::S3C64XX_SPI_SWAP_CFG), 0);
        assert_eq!(s.mmio().read(regs::S3C64XX_SPI_MODE_CFG), 0x3ff << 19);
        assert_eq!(c.state(), State::Running);
        assert!(s.with_device(|m, _| m.spi.active().is_none()));
    }
}
#[test]
fn cancel_during_setup() {
    let (s, mut c) = up(SPI_CONFIG);
    assert_eq!(
        s.run_within(
            us(1),
            c.transfer_words(&s, SPI, Word::Be16, &mut [Transfer::Write(&[0; 10])])
        ),
        None
    );
    assert_eq!(c.state(), State::Busy);
    assert_eq!(s.mmio().read(regs::S3C64XX_SPI_SWAP_CFG), 0x55);
    assert_eq!(s.with_device(|m, _| m.spi.active()), Some(SPI.cs));
    s.run(c.start(&s)).unwrap();
    assert_eq!(s.mmio().read(regs::S3C64XX_SPI_SWAP_CFG), 0);
    assert!(s.with_device(|m, _| m.spi.active().is_none()));
}
fn run(plan: &Removal) -> exynos_usi::Result<()> {
    let s = world(SPI_CONFIG);
    let r = s
        .run_within(ms(10), async {
            let mut c = Controller::new(Faulty::new(s.mmio(), plan), SPI_CONFIG)?;
            c.start(&s).await?;
            let mut bytes = [0; 72];
            c.transfer_words(&s, SPI, Word::Be32, &mut [Transfer::Read(&mut bytes, 0xff)])
                .await?;
            assert_eq!(bytes, [0xff; 72]);
            c.stop(&s);
            Ok(())
        })
        .expect("bounded SPI");
    let trace = s.records();
    assert_eq!(audit::fences(&trace, regs::SPI).next(), None);
    assert_eq!(audit::sync(&trace, regs::SPI).next(), None);
    r
}
#[test]
fn all_ones_and_removal() {
    let plan = Removal::after(u64::MAX);
    run(&plan).unwrap();
    println!("Wide SPI {} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let gone = Removal::after(k);
        let r = run(&gone);
        assert_eq!(
            r,
            if gone.lost_reads() == 0 {
                Ok(())
            } else {
                Err(Error::Gone)
            },
            "k={k}"
        );
    }
}
#[test]
fn send() {
    let mut c = Controller::new(ZeroMmio, SPI_CONFIG).unwrap();
    let mut ops = [Transfer::Write(&[0; 4])];
    let f = c.transfer_words(&NopHal, SPI, Word::Le32, &mut ops);
    assert_send(&f);
    println!("transfer_words {}", size_of_val(&f));
}
proptest! {
    #[test]
    fn random_byte_order(mut bytes in prop::collection::vec(any::<u8>(),4..520),i in 0usize..4){
        bytes.truncate(bytes.len()/4*4);
        let word=[Word::Be16,Word::Le16,Word::Be32,Word::Le32][i];
        let mut dst=vec![0;bytes.len()];
        let (s,mut c)=up(SPI_CONFIG);
        s.run(c.transfer_words(&s,SPI,word,&mut [Transfer::Duplex(&bytes,&mut dst)])).unwrap();
        prop_assert_eq!(&bytes,&dst);
        if matches!(word,Word::Le16|Word::Le32){
            for chunk in bytes.chunks_mut(word.bytes()){chunk.reverse();}
        }
        let messages=s.with_device(|m,_|core::mem::take(&mut m.spi.messages));
        prop_assert_eq!(messages,[(SPI.cs,bytes)]);
    }
}
