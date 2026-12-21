//! Routing dependencies, shared processing and signed filter data.
mod common;
use bolero::{
    Aux, Bank, Channel, Echo, Error, Family, Filter, Iir, Input, Invalid, Mix, Output, Sidetone,
    Source, Tap, dma_input, impedance_gain, rate_code, regs as r,
};
use common::{hp, mic, playback, rx, start, world};
use proptest::prelude::*;
fn mix() -> Mix {
    Mix {
        input: 2,
        rate: 96_000,
        width: 24,
        gain: -6,
    }
}
fn aux() -> Output {
    Output::Aux(Aux {
        soft_clip: true,
        high_pass: false,
        limiter: true,
    })
}
#[test]
fn stereo_clock_and_idle_ownership() {
    let (s, mut d) = world();
    let (mut manager, mut supply) = rx(&s, &mut d);
    let mut left = playback(Output::Left(hp()));
    left.width = 16;
    d.play(&s, left).unwrap();
    let mut right = playback(Output::Right(bolero::Headphone {
        high_fidelity: false,
        ..hp()
    }));
    right.main = [Source::Receive(1), Source::Receive(3), Source::Receive(4)];
    right.mix = Some(mix());
    assert_eq!(s.with_device(|v, _| v.value(r::RX_IDLE_DETECT_CFG3)), 255);
    d.play(&s, right).unwrap();
    assert!(d.playing(Channel::Right).unwrap().1);
    d.mute(Channel::Right, false).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.curves[0].len(), 25);
        assert_eq!(m.curves[1].len(), 25);
        assert_eq!(m.curves[0][24], 0xf6f);
        assert_eq!(m.curves[1][24], 0xf59);
        assert_eq!(m.value(r::RX_INP_MUX_RX_INT0_CFG0.at(1, 8)), 0x86);
        assert_eq!(m.value(r::RX_INP_MUX_RX_INT0_CFG1.at(1, 8)), 0x93);
        assert_eq!(m.value(r::RX_COMPANDER0_CTL0.at(1, 0x40)) & 7, 1);
        assert_eq!(m.value(r::RX_RX0_RX_PATH_SEC3.at(1, r::PATH)) & 0x3c, 0x14);
        assert_eq!(m.value(r::RX_IDLE_DETECT_CFG3), 3);
        assert_eq!(m.value(r::RX_IDLE_DETECT_PATH_CTL), 3);
        assert!(m.playback(Channel::Left, false).mute);
        let second = m.playback(Channel::Right, true);
        assert!(second.enabled && !second.mute);
        assert_eq!((second.rate, second.gain), (5, -6));
    });
    d.reset_compander(Channel::Left).unwrap();
    assert!(
        s.run(d.receive_link(&mut manager.port(&mut supply, 0).unwrap(), &s, None))
            .is_err()
    );
    d.stop_playing(&s, Channel::Right).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.value(r::RX_CLSH_CRC), 1);
        assert_eq!(m.value(r::RX_IDLE_DETECT_CFG3), 255);
        assert_eq!(m.value(r::RX_IDLE_DETECT_PATH_CTL), 1);
        assert_eq!(m.value(r::RX_COMPANDER0_CTL0.at(1, 0x40)) & 7, 0);
        assert!(!m.playback(Channel::Right, false).enabled);
    });
    d.stop_playing(&s, Channel::Left).unwrap();
    assert_eq!(s.with_device(|m, _| m.value(r::RX_CLSH_CRC)), 0);
}
#[test]
fn ear_and_gain_protection() {
    let (s, mut d) = world();
    let _resources = rx(&s, &mut d);
    let mut ear = playback(Output::Left(bolero::Headphone {
        ear: true,
        compander: false,
        ..hp()
    }));
    ear.mix = Some(mix());
    d.play(&s, ear).unwrap();
    assert_eq!(s.with_device(|m, _| m.value(r::RX_CLSH_HPH_V_PA)), 0x39);
    assert!(d.reset_compander(Channel::Left).is_err());
    assert!(d.volume(Channel::Left, 0, None).is_err());
    d.volume(Channel::Left, 6, Some(-14)).unwrap();
    d.protect(Channel::Left, true, None).unwrap();
    let gains = || {
        s.with_device(|m, _| {
            (
                m.playback(Channel::Left, false).gain,
                m.playback(Channel::Left, true).gain,
                m.value(r::RX_RX0_RX_PATH_SEC1) & 1,
            )
        })
    };
    assert_eq!(gains(), (0, -14, 0));
    d.protect(Channel::Left, true, Some(6)).unwrap();
    assert_eq!(gains(), (-9, -14, 1));
    d.protect(Channel::Left, false, Some(4)).unwrap();
    assert_eq!(gains(), (-14, -14, 0));
    d.protect(Channel::Left, false, None).unwrap();
    assert_eq!(gains(), (6, -14, 0));
    assert_eq!(
        d.play(&s, playback(Output::Right(hp()))),
        Err(Error::Invalid(Invalid::Conflict))
    );
    d.stop_playing(&s, Channel::Left).unwrap();
}
#[test]
fn auxiliary_current_limit_and_echo_references() {
    let (s, mut d) = world();
    let _resources = rx(&s, &mut d);
    d.play(&s, playback(aux())).unwrap();
    d.play(&s, playback(Output::Left(hp()))).unwrap();
    d.echo(Echo::Tx0, Some(Channel::Aux)).unwrap();
    d.echo(Echo::Tx1, Some(Channel::Left)).unwrap();
    d.echo(Echo::Tx2, Some(Channel::Aux)).unwrap();
    assert_eq!(d.echo_mask(), 7);
    assert_eq!(
        d.stop_playing(&s, Channel::Aux),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.with_device(|m, _| {
        assert_eq!(m.value(r::RX_INP_MUX_RX_MIX_CFG4), 0x31);
        assert_eq!(m.value(r::RX_INP_MUX_RX_MIX_CFG4.at(1, 4)), 3);
        assert_eq!(m.value(r::RX_BCL_VBAT_PATH_CTL) & 0x10, 0x10);
        assert_eq!(m.value(r::RX_SOFTCLIP_CRC), 1);
        assert_eq!(m.value(r::RX_SOFTCLIP_SOFTCLIP_CTRL), 1);
        assert_eq!(m.value(r::RX_RX2_RX_PATH_DSM_CTL), 1);
        assert_eq!(m.value(r::RX_RX0_RX_PATH_CFG1.at(2, r::PATH)) & 0x86, 0x82);
        for i in 0..9 {
            assert_eq!(
                m.value(r::RX_BCL_VBAT_BCL_GAIN_UPD1.at(i, 4)),
                [255, 3, 0][i % 3]
            );
        }
    });
    d.echo(Echo::Tx0, None).unwrap();
    let reference =
        || s.with_device(|m, _| m.value(r::RX_EC_REF_HQ0_EC_REF_HQ_PATH_CTL.at(2, 0x40)));
    assert_eq!(reference(), 1);
    d.echo(Echo::Tx2, Some(Channel::Left)).unwrap();
    assert_eq!(reference(), 0);
    d.stop_playing(&s, Channel::Aux).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.value(r::RX_SOFTCLIP_CRC), 0);
        assert_eq!(m.value(r::RX_BCL_VBAT_PATH_CTL), 0);
        assert_eq!(m.value(r::RX_RX2_RX_PATH_DSM_CTL), 0);
        assert_eq!(m.value(r::RX_RX0_RX_PATH_CFG1.at(2, r::PATH)) & 0x86, 4);
        for i in 0..9 {
            assert_eq!(m.value(r::RX_BCL_VBAT_BCL_GAIN_UPD1.at(i, 4)), 0);
        }
    });
    d.echo(Echo::Tx2, None).unwrap();
    d.echo(Echo::Tx1, None).unwrap();
    d.stop_playing(&s, Channel::Left).unwrap();
}
fn filter() -> Filter {
    Filter {
        inputs: [
            Some(Tap {
                source: Source::Receive(5),
                gain: -12,
            }),
            None,
            None,
            None,
        ],
        bands: [
            None,
            None,
            None,
            None,
            Some([-1, 0, 1, -(1 << 29), (1 << 29) - 1]),
        ],
    }
}
#[test]
fn filters_hold_sources_and_converters() {
    let (s, mut d) = world();
    let (mut manager, mut supply) = rx(&s, &mut d);
    let mut slot = manager.port(&mut supply, 0).unwrap();
    let cap = mic(Bank::Tx, 2, Input::Dmic(4));
    let mut filter = filter();
    filter.inputs[1] = Some(Tap {
        source: Source::Tx(2),
        gain: 4,
    });
    assert!(d.filter(Iir::First, &filter).is_err());
    s.run(d.record(&mut slot, &s, cap)).unwrap();
    d.filter(Iir::First, &filter).unwrap();
    d.filter(Iir::Second, &filter).unwrap();
    assert_eq!(
        d.read_band(Iir::First, 4).unwrap(),
        filter.bands[4].unwrap()
    );
    assert_eq!(
        d.read_band(Iir::Second, 4).unwrap(),
        filter.bands[4].unwrap()
    );
    assert!(s.run(d.stop_recording(&mut slot, &s, cap.path)).is_err());
    let mut left = playback(Output::Left(hp()));
    left.sidetone = Sidetone::Sum;
    let mut right = playback(Output::Right(hp()));
    right.main[0] = Source::Iir(Iir::First);
    right.sidetone = Sidetone::Second;
    d.play(&s, left).unwrap();
    d.play(&s, right).unwrap();
    assert!(d.stop_filter(Iir::First).is_err());
    s.with_device(|m, _| {
        assert_eq!(m.value(r::RX_SIDETONE_IIR0_IIR_CTL), 16);
        assert_eq!(m.value(r::RX_INP_MUX_SIDETONE_SRC_CFG0), 0x2c);
        assert_eq!(m.value(r::RX_IIR_INP_MUX_IIR0_MIX_CFG0.at(4, 4)), 15);
        assert_eq!(m.value(r::RX_IIR_INP_MUX_IIR0_MIX_CFG0.at(5, 4)), 3);
        assert_eq!(m.value(r::RX_SIDETONE_SRC0_ST_SRC_PATH_CTL), 16);
        assert_eq!(m.value(r::RX_SIDETONE_SRC0_ST_SRC_PATH_CTL.at(1, 0x10)), 16);
    });
    d.stop_playing(&s, Channel::Left).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.value(r::RX_SIDETONE_SRC0_ST_SRC_PATH_CTL), 0);
        assert_eq!(m.value(r::RX_SIDETONE_SRC0_ST_SRC_PATH_CTL.at(1, 0x10)), 16);
    });
    assert!(d.stop_filter(Iir::First).is_err());
    d.stop_playing(&s, Channel::Right).unwrap();
    assert!(s.run(d.receive_link(&mut slot, &s, None)).is_err());
    d.stop_filter(Iir::First).unwrap();
    d.stop_filter(Iir::Second).unwrap();
    s.run(d.stop_recording(&mut slot, &s, cap.path)).unwrap();
    s.run(d.receive_link(&mut slot, &s, None)).unwrap();
    s.run(d.stop(&mut slot, &s)).unwrap();
}
#[test]
fn invalid_filter_and_routes() {
    let (s, mut d) = world();
    let mut path = playback(Output::Left(hp()));
    assert!(d.play(&s, path).is_err());
    let _resources = rx(&s, &mut d);
    let count = s.records().len();
    for source in [
        Source::Zero,
        Source::Tx(0),
        Source::Tx(2),
        Source::Receive(6),
        Source::Iir(Iir::First),
    ] {
        path.main[0] = source;
        assert!(d.play(&s, path).is_err());
    }
    path.main[0] = Source::Receive(0);
    path.mix = Some(Mix { input: 0, ..mix() });
    assert!(d.play(&s, path).is_err());
    let mut coeff = filter();
    coeff.bands[2] = Some([1 << 29; 5]);
    assert!(d.filter(Iir::First, &coeff).is_err());
    coeff.bands[2] = None;
    coeff.inputs[1] = Some(Tap {
        source: Source::Iir(Iir::Second),
        gain: 0,
    });
    assert!(d.filter(Iir::First, &coeff).is_err());
    assert_eq!(s.records().len(), count);
}
#[test]
fn native_and_port_formats() {
    let (s, mut d) = world();
    let (mut manager, mut supply) = start(&s, &mut d);
    s.run(d.receive_link(
        &mut manager.port(&mut supply, 0).unwrap(),
        &s,
        Some(Family::Native),
    ))
    .unwrap();
    let mut left = playback(Output::Left(hp()));
    assert_eq!(d.play(&s, left), Err(Error::Invalid(Invalid::Rate)));
    for (rate, code) in [(44_100, 9), (88_200, 10), (176_400, 11), (352_800, 12)] {
        left.rate = rate;
        d.play(&s, left).unwrap();
        assert_eq!(
            s.with_device(|m, _| m.playback(Channel::Left, false).rate),
            code
        );
        let mut right = left;
        right.output = Output::Right(hp());
        right.width = 16;
        assert_eq!(d.play(&s, right), Err(Error::Invalid(Invalid::Conflict)));
        d.stop_playing(&s, Channel::Left).unwrap();
    }
    assert_eq!(dma_input(0), Ok((0, 1)));
    assert_eq!(dma_input(3), Ok((1, 2)));
    assert_eq!(dma_input(5), Ok((3, 1)));
    assert!(dma_input(6).is_err());
}
proptest! {
    #[test]
    fn coefficient_roundtrip(value in -(1i32<<29)..(1<<29),band in 0u8..5){
        let (s,mut d)=world();
        let _resources=rx(&s,&mut d);
        let mut f=filter();
        f.bands[usize::from(band)]=Some([value;5]);
        d.filter(Iir::Second,&f).unwrap();
        prop_assert_eq!(d.read_band(Iir::Second,band).unwrap(),[value;5]);
    }
    #[test]
    fn rates_and_gain(hz in 0u32..400_000,z in any::<u16>()){
        if let Ok((code,family))=rate_code(hz){
            prop_assert!(code<16);
            prop_assert_eq!(family==Family::Native,hz.is_multiple_of(44_100));
        }
        prop_assert!(impedance_gain(z).0<=0);
        prop_assert!(impedance_gain(z.saturating_add(1)).0>=impedance_gain(z).0);
    }
}

fn missing(offset: usize) -> Error {
    Error::Device(bolero::Fault::Readback(offset))
}

#[test]
fn burst_mode_preserves_the_power_votes() {
    let (s, mut d) = world();
    let _votes = rx(&s, &mut d);
    assert!(!d.gsm_mode().unwrap());
    d.set_gsm_mode(true).unwrap();
    d.play(&s, playback(aux())).unwrap();
    let value = || s.with_device(|m, _| m.value(r::RX_BCL_VBAT_CFG));
    assert_eq!(value(), 5);
    let off = r::RX_BCL_VBAT_CFG.offset;
    s.with_device(|m, _| m.inject(Some(bolero_model::Fault::Drop(off))));
    assert_eq!(d.set_gsm_mode(false), Err(missing(off)));
    assert!(d.gsm_mode().unwrap());
    s.with_device(|m, _| m.inject(None));
    d.set_gsm_mode(false).unwrap();
    assert_eq!(value(), 1);
    d.set_gsm_mode(true).unwrap();
    d.mute(Channel::Aux, false).unwrap();
    d.stop_playing(&s, Channel::Aux).unwrap();
    assert_eq!(value(), 6);
    assert!(d.gsm_mode().unwrap());

    let (mut cfg, ver) = (common::config(), bolero::Version::V2p0);
    cfg.bcl = None;
    let (s, mut d) = common::world_with(cfg, ver);
    let _votes = rx(&s, &mut d);
    assert_eq!(d.gsm_mode(), Err(Error::Invalid(Invalid::Config)));
    assert_eq!(d.set_gsm_mode(true), Err(Error::Invalid(Invalid::Config)));
}
#[test]
fn decoder_and_gain_table_require_readback() {
    for group in 0u8..=1 {
        for reg in [
            r::RX_BCL_VBAT_DECODE_CTL1,
            r::RX_BCL_VBAT_DECODE_CFG1.at(usize::from(group), 8),
            r::RX_BCL_VBAT_DECODE_CFG1.at(1 - usize::from(group), 4),
        ] {
            let mut cfg = common::config();
            cfg.bcl.as_mut().unwrap().group = group;
            let (s, mut d) = common::world_with(cfg, bolero::Version::V2p1);
            s.with_device(|m, _| m.inject(Some(bolero_model::Fault::Drop(reg.offset))));
            let mut clocks = lpass_clock::Manager::<1>::new();
            let mut supply =
                bolero_model::Supply::new(&s, lpass_clock_model::ModelConfig::default());
            assert_eq!(
                s.run(d.start(&mut clocks.port(&mut supply, 0).unwrap(), &s)),
                Err(missing(reg.offset))
            );
            assert_ne!(d.state(), bolero::State::Running);
        }
    }
    for reg in [
        r::RX_BCL_VBAT_PATH_CTL,
        r::RX_BCL_VBAT_CFG,
        r::RX_SOFTCLIP_CRC,
        r::RX_SOFTCLIP_SOFTCLIP_CTRL,
        r::RX_BCL_VBAT_BCL_GAIN_UPD1.at(7, 4),
    ] {
        let (s, mut d) = world();
        let _votes = rx(&s, &mut d);
        s.with_device(|m, _| m.inject(Some(bolero_model::Fault::Drop(reg.offset))));
        assert_eq!(d.play(&s, playback(aux())), Err(missing(reg.offset)));
        assert_eq!(d.state(), bolero::State::Failed);
        assert!(d.playing(Channel::Aux).is_none());
        s.with_device(|m, _| assert!(!m.playback(Channel::Aux, false).enabled));
    }
}
#[test]
fn lost_protection_recovers_both_gains_and_the_ceiling() {
    let ch = Channel::Left;
    for reg in [
        r::RX_RX0_RX_VOL_CTL,
        r::RX_RX0_RX_VOL_MIX_CTL,
        r::RX_RX0_RX_PATH_SEC1,
    ] {
        let (s, mut d) = world();
        let _votes = rx(&s, &mut d);
        let mut route = playback(Output::Left(hp()));
        route.mix = Some(mix());
        d.play(&s, route).unwrap();
        d.volume(ch, 2, Some(-1)).unwrap();
        d.mute(ch, false).unwrap();
        s.with_device(|m, _| m.inject(Some(bolero_model::Fault::Drop(reg.offset))));
        assert_eq!(d.protect(ch, true, Some(6)), Err(missing(reg.offset)));
        assert!(d.playback_pending(ch));
        assert!(d.playing(ch).unwrap().1);
        assert_eq!(d.mute(ch, false), Err(Error::Invalid(Invalid::Busy)));
        assert_eq!(d.volume(ch, 3, Some(3)), Err(Error::Invalid(Invalid::Busy)));
        assert_eq!(d.mute(ch, true), Err(missing(reg.offset)));
        s.with_device(|m, _| {
            assert!(m.playback(ch, false).mute && m.playback(ch, true).mute);
            m.inject(None);
        });
        d.mute(ch, true).unwrap();
        assert!(!d.playback_pending(ch));
        d.mute(ch, false).unwrap();
        s.with_device(|m, _| {
            for branch in [false, true] {
                let wire = m.playback(ch, branch);
                assert!(!wire.mute);
                assert_eq!(wire.gain, -9);
            }
            assert_eq!(m.value(r::RX_RX0_RX_PATH_SEC1) & 1, 1);
        });
    }
}
#[test]
fn lost_gate_and_gain_drift_cannot_pass_as_success() {
    use hw::Mmio;
    let ch = Channel::Left;
    for reg in [r::RX_RX0_RX_PATH_CTL, r::RX_RX0_RX_PATH_MIX_CTL] {
        let (s, mut d) = world();
        let _votes = rx(&s, &mut d);
        let mut route = playback(Output::Left(hp()));
        route.mix = Some(mix());
        d.play(&s, route).unwrap();
        s.with_device(|m, _| m.inject(Some(bolero_model::Fault::Drop(reg.offset))));
        assert_eq!(d.mute(ch, false), Err(missing(reg.offset)));
        assert!(d.playback_pending(ch));
        s.with_device(|m, _| {
            assert!(m.playback(ch, true).mute && m.playback(ch, false).mute);
            m.inject(None);
        });
        d.mute(ch, true).unwrap();
        d.mute(ch, false).unwrap();
        s.with_device(|m, _| m.inject(Some(bolero_model::Fault::Drop(reg.offset))));
        assert_eq!(d.mute(ch, true), Err(missing(reg.offset)));
        assert!(!d.playing(ch).unwrap().1);
        assert!(d.playback_pending(ch));
        s.with_device(|m, _| {
            assert_ne!(m.playback(ch, true).mute, m.playback(ch, false).mute);
            m.inject(None);
        });
        d.mute(ch, true).unwrap();
        s.mmio().write(r::RX_RX0_RX_VOL_CTL, 40);
        assert_eq!(d.mute(ch, false), Err(missing(r::RX_RX0_RX_VOL_CTL.offset)));
        assert!(d.playback_pending(ch));
        d.mute(ch, true).unwrap();
        d.mute(ch, false).unwrap();
        assert_eq!(s.with_device(|m, _| m.playback(ch, false).gain), route.gain);
    }
}
#[test]
fn lost_pmic_identity_blocks_auxiliary_unmute() {
    use hw::Mmio;
    let (s, mut d) = world();
    let _votes = rx(&s, &mut d);
    d.play(&s, playback(aux())).unwrap();
    s.mmio().write(r::RX_BCL_VBAT_DECODE_CFG1, 0);
    let expected = Err(missing(r::RX_BCL_VBAT_DECODE_CFG1.offset));
    assert_eq!(d.mute(Channel::Aux, false), expected);
    assert_eq!(d.set_gsm_mode(true), expected);
    d.mute(Channel::Aux, true).unwrap();
    assert_eq!(d.mute(Channel::Aux, false), expected);
    d.stop_playing(&s, Channel::Aux).unwrap();
}

#[test]
fn retention_and_shutdown_detect_the_pmic_decoder() {
    use hw::Mmio;
    for shutdown in [true, false] {
        let (s, mut d) = world();
        let (mut m, mut p) = start(&s, &mut d);
        let mut slot = m.port(&mut p, 0).unwrap();
        if shutdown {
            let off = r::RX_BCL_VBAT_DECODE_CTL1.offset;
            s.with_device(|m, _| m.inject(Some(bolero_model::Fault::Drop(off))));
            assert_eq!(s.run(d.stop(&mut slot, &s)), Err(missing(off)));
        } else {
            let reg = r::RX_BCL_VBAT_DECODE_CFG1;
            s.mmio().write(reg, 0);
            s.run(d.suspend(&mut slot, &s)).unwrap();
            assert_eq!(s.run(d.resume(&mut slot, &s)), Err(missing(reg.offset)));
        }
        assert_eq!(d.state(), bolero::State::Failed);
        assert!(!lpass_clock::Clocks::requested(&slot).is_empty());
    }
}
