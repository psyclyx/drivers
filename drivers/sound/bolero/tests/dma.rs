//! Codec DMA groups, including mixer, sidetone and echo paths.
mod common;
use bolero::{
    Bank, Channel, Dma, Echo, Error, Filter, Iir, Input, Invalid, Mix, Output, Source, Tap,
};
use common::{hp, mic, playback, rx, start, world};
use proptest::prelude::*;

fn fields(d: Dma) -> (u8, u8, u32, u8) {
    (d.mask(), d.channels(), d.rate(), d.width())
}
const PATH: Error = Error::Invalid(Invalid::Path);
const RATE: Error = Error::Invalid(Invalid::Rate);
const CONFLICT: Error = Error::Invalid(Invalid::Conflict);

#[test]
fn primary_and_secondary_channels_share_ports() {
    let (s, mut c) = world();
    let _supplies = rx(&s, &mut c);
    let mut left = playback(Output::Left(hp()));
    left.main = [Source::Receive(0), Source::Receive(4), Source::Zero];
    left.mix = Some(Mix {
        input: 3,
        rate: 96_000,
        width: 16,
        gain: -9,
    });
    let mut right = playback(Output::Right(hp()));
    right.main[0] = Source::Receive(1);
    c.play(&s, left).unwrap();
    c.play(&s, right).unwrap();
    let before = s.records().len();
    assert_eq!(
        fields(c.receive_dma(0, 48_000, 24).unwrap()),
        (3, 2, 48_000, 24)
    );
    assert_eq!(
        fields(c.receive_dma(1, 96_000, 16).unwrap()),
        (2, 1, 96_000, 16)
    );
    assert_eq!(
        fields(c.receive_dma(2, 48_000, 24).unwrap()),
        (1, 1, 48_000, 24)
    );
    assert_eq!(c.receive_dma(3, 48_000, 24), Err(PATH));
    assert_eq!(
        c.receive_dma(4, 48_000, 24),
        Err(Error::Invalid(Invalid::Input))
    );
    assert_eq!(c.receive_dma(0, 44_100, 24), Err(RATE));
    assert_eq!(c.receive_dma(0, 48_000, 8), Err(RATE));
    assert_eq!(c.receive_dma(1, 48_000, 16), Err(CONFLICT));
    assert_eq!(c.receive_dma(1, 96_000, 24), Err(CONFLICT));
    assert_eq!(s.records().len(), before);
    c.stop_playing(&s, Channel::Left).unwrap();
    assert_eq!(c.receive_dma(0, 48_000, 24).unwrap().mask(), 2);
    assert_eq!(c.receive_dma(1, 96_000, 16), Err(PATH));
}

#[test]
fn incompatible_format_pair_cannot_share_one_interface() {
    let (s, mut c) = world();
    let _supplies = rx(&s, &mut c);
    let left = playback(Output::Left(hp()));
    let mut right = playback(Output::Right(hp()));
    right.main[0] = Source::Receive(1);
    right.width = 16;
    c.play(&s, left).unwrap();
    c.play(&s, right).unwrap();
    assert_eq!(c.receive_dma(0, 48_000, 24), Err(CONFLICT));
    assert_eq!(c.receive_dma(0, 48_000, 16), Err(CONFLICT));
}

#[test]
fn direct_receive_to_iir_and_echo_reference() {
    let (s, mut c) = world();
    let _supplies = rx(&s, &mut c);
    let tap = Some(Tap {
        source: Source::Receive(5),
        gain: -15,
    });
    let filter = Filter {
        inputs: [tap, None, None, None],
        bands: [None; 5],
    };
    for id in [Iir::First, Iir::Second] {
        c.filter(id, &filter).unwrap();
    }
    c.stop_filter(Iir::First).unwrap();
    assert_eq!(
        fields(c.receive_dma(3, 48_000, 32).unwrap()),
        (1, 1, 48_000, 32)
    );
    c.stop_filter(Iir::Second).unwrap();
    assert_eq!(c.receive_dma(3, 48_000, 32), Err(PATH));
    c.play(&s, playback(Output::Left(hp()))).unwrap();
    assert_eq!(c.echo_dma(16_000, 16), Err(PATH));
    c.echo(Echo::Tx0, Some(Channel::Left)).unwrap();
    c.echo(Echo::Tx2, Some(Channel::Left)).unwrap();
    assert_eq!(fields(c.echo_dma(16_000, 16).unwrap()), (5, 2, 16_000, 16));
    assert_eq!(c.echo_dma(32_000, 16), Err(RATE));
    assert_eq!(c.echo_dma(48_000, 32), Err(RATE));
}

#[test]
fn sparse_groups_do_not_alias_the_two_capture_banks() {
    let (s, mut c) = world();
    let (mut manager, mut supplies) = start(&s, &mut c);
    let mut slot = manager.port(&mut supplies, 0).unwrap();
    for index in 0..4 {
        let mut settings = mic(Bank::Tx, index, Input::Dmic(index));
        if index == 1 {
            settings.rate = 48_000;
        }
        s.run(c.record(&mut slot, &s, settings)).unwrap();
    }
    s.run(c.record(&mut slot, &s, mic(Bank::Va, 0, Input::Dmic(4))))
        .unwrap();
    assert_eq!(
        fields(c.capture_dma(Bank::Tx, 0xd, 24).unwrap()),
        (13, 3, 16_000, 24)
    );
    assert_eq!(
        fields(c.capture_dma(Bank::Tx, 2, 16).unwrap()),
        (2, 1, 48_000, 16)
    );
    assert_eq!(
        fields(c.capture_dma(Bank::Va, 1, 16).unwrap()),
        (1, 1, 16_000, 16)
    );
    assert_eq!(c.capture_dma(Bank::Tx, 0, 24), Err(PATH));
    assert_eq!(c.capture_dma(Bank::Tx, 0xf, 24), Err(CONFLICT));
    assert_eq!(c.capture_dma(Bank::Tx, 0x80, 24), Err(PATH));
    assert_eq!(c.capture_dma(Bank::Va, 3, 16), Err(PATH));
    assert_eq!(c.capture_dma(Bank::Va, 1, 32), Err(RATE));
}

proptest! {
    #[test]
    fn receive_mask_roundtrip(inputs in 1u8..64){
        let (s,mut c)=world();
        let _supplies=rx(&s,&mut c);
        for (i,id) in [Iir::First,Iir::Second].into_iter().enumerate(){
            let taps=core::array::from_fn(|j|{
                let n=(i*4+j)as u8;
                (inputs&(1<<n)!=0).then_some(Tap{source:Source::Receive(n),gain:0})
            });
            if taps.iter().any(Option::is_some){
                c.filter(id,&Filter{inputs:taps,bands:[None;5]}).unwrap();
            }
        }
        let mut active=0u8;
        for (i,shift) in [0,2,4,5].into_iter().enumerate(){
            if let Ok(d)=c.receive_dma(i as u8,16_000,16){ active |=d.mask()<<shift; }
        }
        prop_assert_eq!(active,inputs);
    }
}
