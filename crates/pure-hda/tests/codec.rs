//! Codec enumeration and the generic parser against the model's codecs
//! and against the parameter dump captured from QEMU's `hda-duplex`
//! (`tests/fixtures/qemu_hda_duplex.txt`, recorded by the `boot-qemu`
//! `hda_playback` scenario).

mod common;

use common::*;
use pure_hda::codec::init::{self, AutomutePolicy, JackPresence, OutputMutes, automute_decision};
use pure_hda::codec::path;
use pure_hda::codec::{AutoPinConfig, Codec, InputType, OutType, ParseFlags, Paths};
use pure_hda::wire::verb::{param, verb};
use pure_hda::wire::{
    AmpCaps, PcmCaps, PinCaps, PinConfig, PinCtl, PowerState, StreamCaps, WidgetCaps, WidgetType,
};
use pure_hda_model::{CodecDesc, ModelConfig, QEMU_DUPLEX_ID};

#[test]
fn enumerate_reference_codec() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let c = probe_codec(&sim, &mut ctrl, 0);
    assert_eq!(c.vendor_id, 0x1af4_0099);
    assert_eq!(
        c.subsystem_id, 0x1af4_0001,
        "re-read via GET_SUBSYSTEM_ID when the parameter is 0"
    );
    assert_eq!(c.revision_id, 0x0010_0300);
    assert_eq!(c.afg, Some(1));
    assert!(c.afg_unsol);
    assert_eq!(c.start_nid, 2);
    assert_eq!(c.num_nodes, 6);
    assert_eq!(c.widgets().len(), 6);
    assert_eq!(c.vendor_name(), Some("QEMU"));
    assert_eq!(c.widget_type(2), Some(WidgetType::AudioOut));
    assert_eq!(c.widget_type(3), Some(WidgetType::Mixer));
    assert_eq!(c.conns(3), &[2, 7]);
    assert_eq!(c.widget_type(4), Some(WidgetType::Pin));
    assert_eq!(c.conns(4), &[3]);
    assert_eq!(c.conns(5), &[6]);
    assert!(c.is_jack_detectable(4));
    assert!(c.is_jack_detectable(6));
    assert_eq!(c.pin_cfg(4).device(), pure_hda::wire::JackDevice::HpOut);
    assert!(c.pin_caps(4).is_set(PinCaps::EAPD));
    // Inherited caps: DAC output amp from the AFG, mixer's own input amps.
    assert_eq!(c.amp_caps(2, pure_hda::codec::AmpDir::Output), c.fg_amp_out);
    assert_eq!(
        c.amp_caps(3, pure_hda::codec::AmpDir::Input)
            .get(AmpCaps::NUM_STEPS),
        0x1f
    );
    assert_eq!(c.widget(2).unwrap().pcm, c.fg_pcm);
    assert!(c.power_caps.is_set(pure_hda::wire::PowerStateCaps::EPSS));

    let (cfg, mut paths, out, inp) = parse(&c);
    assert_eq!(cfg.line_out_type, OutType::HpOut);
    assert_eq!(cfg.line_outs(), &[4]);
    assert_eq!(cfg.inputs().len(), 1);
    assert_eq!(cfg.inputs()[0].kind, Some(InputType::Mic));
    assert_eq!(out.dacs[0], 2);
    assert_eq!(paths.get(out.out_paths[0]).unwrap().nids(), &[2, 3, 4]);
    assert_eq!(inp.adcs(), &[5]);
    assert_eq!(paths.get(inp.path(0, 0).unwrap()).unwrap().nids(), &[6, 5]);

    sim.clear_trace();
    init_codec(&sim, &mut ctrl, &c, &cfg, &out, &inp, &mut paths);
    let codec = sim.with_device(|m, _| m.codec(0).unwrap().clone());
    // Pin controls: HP pin OUT|HP, mic pin IN|VREF80.
    assert_eq!(codec.node(4).unwrap().pinctl, PinCtl::HP.0);
    assert_eq!(codec.node(6).unwrap().pinctl, PinCtl::VREF80.0);
    // EAPD on for the HP pin.
    assert_eq!(codec.node(4).unwrap().eapd & 2, 2);
    // Output amp of the DAC at 0 dB (offset 0x40), unmuted; mixer input 0
    // (from the DAC) unmuted at its offset, input 1 (beep) muted.
    assert_eq!(codec.node(2).unwrap().amp_out.gain, [0x40, 0x40]);
    assert_eq!(codec.node(2).unwrap().amp_out.mute, [false, false]);
    assert_eq!(codec.node(3).unwrap().amp_in[0].gain, [0x0b, 0x0b]);
    assert_eq!(codec.node(3).unwrap().amp_in[0].mute, [false, false]);
    assert_eq!(codec.node(3).unwrap().amp_in[1].mute, [true, true]);
    // Power: AFG and the power-capable widgets at D0.
    assert_eq!(codec.node(1).unwrap().power, 0);
    assert_eq!(codec.node(2).unwrap().power, 0);
    assert_eq!(codec.node(5).unwrap().power, 0);
    // The ADC's input amp: the mic path's index unmuted.
    assert_eq!(codec.node(5).unwrap().amp_in[0].mute, [false, false]);
}

#[test]
fn stream_setup_and_power_down() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let c = probe_codec(&sim, &mut ctrl, 0);
    sim.run(init::setup_stream(
        &sim,
        &mut ctrl,
        0,
        2,
        5,
        0,
        FMT_48K_16_2,
        false,
    ))
    .unwrap();
    let codec = sim.with_device(|m, _| m.codec(0).unwrap().clone());
    let conv = codec.converter(0).unwrap();
    assert_eq!(conv.conv.stream, 5);
    assert_eq!(conv.conv.channel, 0);
    assert_eq!(conv.format, FMT_48K_16_2.0);
    // Order: stream id before format (default), both on the DAC.
    let verbs: Vec<_> = codec.verbs.iter().rev().take(2).copied().collect();
    assert_eq!(verbs[1].1, verb::SET_CHANNEL_STREAMID);
    assert_eq!(verbs[0].1, verb::SET_STREAM_FORMAT);
    sim.run(init::cleanup_stream(&sim, &mut ctrl, 0, 2))
        .unwrap();
    let codec = sim.with_device(|m, _| m.codec(0).unwrap().clone());
    assert_eq!(codec.converter(0).unwrap().conv.stream, 0);
    assert_eq!(codec.converter(0).unwrap().format, 0);
    // D3 with the EPSS de-pop delay.
    let t0 = sim.now();
    let st = sim
        .run(init::set_power_state(&sim, &mut ctrl, &c, PowerState::D3))
        .unwrap();
    assert_eq!(st.actual(), PowerState::D3);
    assert!(sim.now().since(t0) >= ms(10) && sim.now().since(t0) < ms(50));
    assert_eq!(
        sim.with_device(|m, _| m.codec(0).unwrap().node(1).unwrap().power),
        3
    );
}

#[test]
fn jack_detect_and_automute() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let c = probe_codec(&sim, &mut ctrl, 0);
    let (mut cfg, _paths, _out, _inp) = parse(&c);
    // Give the reference codec a speaker so auto-mute has two output kinds:
    // emulate a fixup that retasks the mic pin... simpler: a second parse
    // with a pin config override on the beep? Use the real shape instead:
    // HP primary + no speaker => nothing to mute.
    let pol = AutomutePolicy::from_config(&c, &mut cfg);
    assert_eq!(pol, AutomutePolicy::default());
    assert!(
        sim.run(init::jack_present(&sim, &mut ctrl, &c, 4)).unwrap(),
        "HP plugged initially"
    );
    sim.with_device(|m, bus| m.plug_jack(bus, 0, 4, false));
    assert!(!sim.run(init::jack_present(&sim, &mut ctrl, &c, 4)).unwrap());
    // A pin without presence detect reads as present.
    assert!(sim.run(init::jack_present(&sim, &mut ctrl, &c, 7)).unwrap());
    // The decision function with a synthetic speaker configuration.
    let mut c2 = c;
    assert!(c2.set_pin_cfg(6, PinConfig(0x9017_0110)));
    let mut w = *c2.widget(6).unwrap();
    w.pin_caps = PinCaps(1 << 4);
    *c2.widget_mut(6).unwrap() = w;
    let mut cfg2 = AutoPinConfig::parse(&c2, &[], ParseFlags::default());
    cfg2.prefer_hp_primary();
    assert_eq!(cfg2.line_out_type, OutType::HpOut);
    assert_eq!(cfg2.speakers(), &[6]);
    let pol2 = AutomutePolicy::from_config(&c2, &mut cfg2);
    assert!(pol2.detect_hp && pol2.automute_speaker);
    let m = automute_decision(
        &cfg2,
        pol2,
        JackPresence {
            hp: true,
            line: false,
        },
        false,
    );
    assert_eq!(
        m,
        OutputMutes {
            hp: false,
            speaker: true,
            line_out: None
        }
    );
    sim.clear_trace();
    sim.run(init::apply_automute(&sim, &mut ctrl, &c2, &cfg2, m))
        .unwrap();
    let codec = sim.with_device(|m, _| m.codec(0).unwrap().clone());
    assert_eq!(
        codec.node(6).unwrap().pinctl,
        0,
        "speaker pin muted (pinctl 0)"
    );
    assert_eq!(codec.node(4).unwrap().pinctl, PinCtl::HP.0);
    let m = automute_decision(&cfg2, pol2, JackPresence::default(), false);
    sim.run(init::apply_automute(&sim, &mut ctrl, &c2, &cfg2, m))
        .unwrap();
    let codec = sim.with_device(|m, _| m.codec(0).unwrap().clone());
    assert_eq!(
        codec.node(6).unwrap().pinctl,
        PinCtl::OUT.0,
        "speaker unmuted"
    );
}

/// Parse the fixture: `nid param value` rows (hex), `config nid value`,
/// `conn nid a,b,c`, `pinctl nid value`.
struct Fixture {
    params: Vec<(u8, u8, u32)>,
    configs: Vec<(u8, u32)>,
    conns: Vec<(u8, Vec<u8>)>,
}

fn load_fixture() -> Fixture {
    let text = include_str!("fixtures/qemu_hda_duplex.txt");
    let mut f = Fixture {
        params: Vec::new(),
        configs: Vec::new(),
        conns: Vec::new(),
    };
    let hex = |s: &str| u32::from_str_radix(s.trim_start_matches("0x"), 16).unwrap();
    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let f_: Vec<&str> = line.split_whitespace().collect();
        match f_[0] {
            "param" => f
                .params
                .push((hex(f_[1]) as u8, hex(f_[2]) as u8, hex(f_[3]))),
            "config" => f.configs.push((hex(f_[1]) as u8, hex(f_[2]))),
            "conn" => f.conns.push((
                hex(f_[1]) as u8,
                f_[2]
                    .split(',')
                    .filter(|s| !s.is_empty())
                    .map(|s| hex(s) as u8)
                    .collect(),
            )),
            other => panic!("fixture: {other}"),
        }
    }
    f
}

#[test]
fn qemu_duplex_fixture_matches_model_and_parses() {
    let fx = load_fixture();
    // The model's QEMU twin answers every recorded parameter identically.
    let (sim, mut ctrl) = world(ModelConfig::qemu_duplex());
    bring_up(&sim, &mut ctrl);
    for &(nid, p, want) in &fx.params {
        let got = sim.run(ctrl.read_parm(&sim, 0, nid, p)).unwrap();
        assert_eq!(got, want, "nid {nid:#x} param {p:#x}");
    }
    for &(nid, want) in &fx.configs {
        let got = sim
            .run(ctrl.codec_read(&sim, 0, nid, verb::GET_CONFIG_DEFAULT, 0))
            .unwrap();
        assert_eq!(got, want, "config of {nid:#x}");
    }
    // And the driver's enumeration of the twin is the fixture's tree.
    let c = probe_codec(&sim, &mut ctrl, 0);
    assert_eq!(c.vendor_id, QEMU_DUPLEX_ID);
    assert_eq!(c.num_nodes, 4);
    for (nid, conns) in &fx.conns {
        assert_eq!(c.conns(*nid), conns.as_slice(), "conns of {nid:#x}");
    }
    let (cfg, paths, out, inp) = parse(&c);
    assert_eq!(cfg.line_out_type, OutType::LineOut);
    assert_eq!(cfg.line_outs(), &[3]);
    assert_eq!(cfg.inputs()[0].kind, Some(InputType::LineIn));
    assert_eq!(paths.get(out.out_paths[0]).unwrap().nids(), &[2, 3]);
    assert_eq!(paths.get(inp.path(0, 0).unwrap()).unwrap().nids(), &[5, 4]);
    assert_eq!(
        c.widget(2).unwrap().pcm,
        PcmCaps(pure_hda_model::QEMU_PCM_FORMATS)
    );
    assert_eq!(c.widget(2).unwrap().stream, StreamCaps(1));
    assert!(FMT_48K_16_2.is_supported(c.widget(2).unwrap().pcm.0, c.widget(2).unwrap().stream.0));
    assert!(
        !StreamFormat::pcm(2, 24, 48000)
            .unwrap()
            .is_supported(c.widget(2).unwrap().pcm.0, 1)
    );
}

use pure_hda::StreamFormat;

#[test]
fn widget_tree_built_from_fixture_without_a_controller() {
    // The pure parsers work on a Codec assembled by hand from the fixture
    // (what a kernel with its own enumeration could do).
    let fx = load_fixture();
    let mut c = Codec::<8>::empty(0);
    let get = |nid: u8, p: u8| {
        fx.params
            .iter()
            .find(|(n, q, _)| *n == nid && *q == p)
            .map_or(0, |(_, _, v)| *v)
    };
    c.vendor_id = get(0, param::VENDOR_ID);
    c.afg = Some(1);
    c.fg_pcm = PcmCaps(get(1, param::PCM));
    c.fg_stream = StreamCaps(get(1, param::STREAM));
    c.fg_amp_in = AmpCaps(get(1, param::AMP_IN_CAP));
    c.fg_amp_out = AmpCaps(get(1, param::AMP_OUT_CAP));
    let (start, n) = pure_hda::wire::NodeCount(get(1, param::NODE_COUNT)).sub_nodes();
    c.start_nid = start;
    c.num_nodes = n;
    for nid in start..start + n as u8 {
        let conns = fx
            .conns
            .iter()
            .find(|(x, _)| *x == nid)
            .map(|(_, v)| v.clone())
            .unwrap_or_default();
        let mut w =
            Codec::<8>::make_widget(nid, WidgetCaps(get(nid, param::AUDIO_WIDGET_CAP)), &conns);
        w.pin_caps = PinCaps(get(nid, param::PIN_CAP));
        w.pin_cfg = PinConfig(
            fx.configs
                .iter()
                .find(|(x, _)| *x == nid)
                .map_or(0, |(_, v)| *v),
        );
        w.amp_in = AmpCaps(get(nid, param::AMP_IN_CAP));
        w.amp_out = AmpCaps(get(nid, param::AMP_OUT_CAP));
        w.pcm = PcmCaps(get(nid, param::PCM));
        w.stream = StreamCaps(get(nid, param::STREAM));
        let w = c.resolve_widget(w);
        c.push_widget(w).unwrap();
    }
    let cfg = AutoPinConfig::parse(&c, &[], ParseFlags::default());
    let mut paths = Paths::<8>::new();
    let out = path::parse_output_paths(&c, &cfg, &mut paths, None).unwrap();
    assert_eq!(out.dacs[0], 2);
    assert_eq!(paths.get(out.out_paths[0]).unwrap().nids(), &[2, 3]);
    let inp = path::parse_input_paths(&c, &cfg, &mut paths, None).unwrap();
    assert_eq!(inp.adcs(), &[4]);
    let _ = CodecDesc::qemu_duplex(0);
}
