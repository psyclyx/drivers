//! # halos-hda-model
//!
//! A software Intel HD Audio controller with virtual codecs implementing
//! [`sim::Device`], derived from the HDA 1.0a specification and
//! checked against QEMU's `hw/audio/intel-hda.c` / `hda-codec.c`
//! behaviour, for exercising `halos-hda` against something that behaves
//! like silicon:
//!
//! * the register file with the spec's widths, write masks and RW1C bits
//!   (`GCTL`, `STATESTS`, `INTCTL`/`INTSTS`, `WALLCLK` from virtual time,
//!   the CORB/RIRB registers, the immediate command interface, `DPLBASE`,
//!   eight stream descriptors);
//! * link reset timing (`GCTL.CRST` with a configurable latency) and codec
//!   presence in `STATESTS`;
//! * a CORB consumer / RIRB producer with QEMU's `RINTCNT` gating (the
//!   controller stops fetching after `RINTCNT` responses until `RIRBSTS.IRQ`
//!   is acknowledged), `RIRBOIS`, response latency, unsolicited responses;
//! * virtual codecs with a widget tree answering parameters, connection
//!   lists, pin configuration and control, amplifiers, converter
//!   stream/format, power states, pin sense and unsolicited enables:
//!   a QEMU `hda-duplex` twin and a richer reference codec (DAC → mixer →
//!   headphone pin with jack detect, microphone pin → ADC);
//! * stream DMA engines that walk the BDL at the format's byte rate under
//!   virtual time, advance `LPIB` and the position buffer, raise `BCIS` per
//!   IOC entry, honour `SSYNC`, capture playback bytes and synthesise
//!   capture data;
//! * fault injection: no responses, `CRST` stuck, codec absent, `CORBRP`
//!   reset stuck, stream `DESE`/`FIFOE`, position stuck, unsolicited
//!   storm, RIRB overrun, device vanished.
//!
//! The model decodes verbs, responses, BDL entries and format words with
//! `hda::wire`; everything about *behaviour* is written here
//! independently from the driver so the two check each other.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::VecDeque;
use std::time::Duration;

use hda::regs::{self, SdCtl, SdSts};
use hda::wire::verb::{param, verb};
use hda::wire::{
    AmpGet, AmpSet, BdlEntry, ConvStream, PinSense, PowerState, PowerStateStatus, Response,
    StreamFormat, UnsolEnable, UnsolResponse, Verb, VerbForm, WidgetCaps, WidgetType,
};
use hw::{BusAddr, Instant};
use sim::Ctx;
use sim::regfile::DwordRegs;
use sim::{Bus, Device, Presence, Width};

/// Size of the register region (`intel-hda` BAR0 is 0x4000 with the
/// 0x2000 alias; registers live below 0x200).
pub const BAR0_SIZE: usize = 0x4000;
/// Stream descriptors modelled (`GCAP.ISS + OSS` at most this).
pub const MAX_STREAMS: usize = 8;
/// FIFO size reported by `SD_FIFOSIZE` (QEMU `HDA_BUFFER_SIZE`).
pub const FIFO_SIZE: u16 = 256;

/// The register file's dword offsets, from the driver's `hda::regs` map
/// (each named after the register at the dword's low address); the
/// stream rows are offsets within a descriptor block.
mod off {
    use hda::regs::{self, sd};

    pub(crate) const GCAP: usize = regs::GCAP.offset;
    pub(crate) const OUTPAY: usize = regs::OUTPAY.offset;
    pub(crate) const GCTL: usize = regs::GCTL.offset;
    pub(crate) const WAKEEN: usize = regs::WAKEEN.offset;
    pub(crate) const GSTS: usize = regs::GSTS.offset;
    pub(crate) const LLCH: usize = regs::LLCH.offset;
    pub(crate) const OUTSTRMPAY: usize = regs::OUTSTRMPAY.offset;
    pub(crate) const INTCTL: usize = regs::INTCTL.offset;
    pub(crate) const INTSTS: usize = regs::INTSTS.offset;
    pub(crate) const WALLCLK: usize = regs::WALLCLK.offset;
    pub(crate) const OLD_SSYNC: usize = regs::OLD_SSYNC.offset;
    pub(crate) const SSYNC: usize = regs::SSYNC.offset;
    pub(crate) const CORBLBASE: usize = regs::CORBLBASE.offset;
    pub(crate) const CORBUBASE: usize = regs::CORBUBASE.offset;
    pub(crate) const CORBWP: usize = regs::CORBWP.offset;
    pub(crate) const CORBCTL: usize = regs::CORBCTL.offset;
    pub(crate) const RIRBLBASE: usize = regs::RIRBLBASE.offset;
    pub(crate) const RIRBUBASE: usize = regs::RIRBUBASE.offset;
    pub(crate) const RIRBWP: usize = regs::RIRBWP.offset;
    pub(crate) const RIRBCTL: usize = regs::RIRBCTL.offset;
    pub(crate) const IC: usize = regs::IC.offset;
    pub(crate) const IR: usize = regs::IR.offset;
    pub(crate) const IRS: usize = regs::IRS.offset;
    pub(crate) const DPLBASE: usize = regs::DPLBASE.offset;
    pub(crate) const DPUBASE: usize = regs::DPUBASE.offset;
    pub(crate) const SD_CTL: usize = sd::CTL.offset;
    pub(crate) const SD_LPIB: usize = sd::LPIB.offset;
    pub(crate) const SD_CBL: usize = sd::CBL.offset;
    pub(crate) const SD_LVI: usize = sd::LVI.offset;
    pub(crate) const SD_FIFOSIZE: usize = sd::FIFOSIZE.offset;
    pub(crate) const SD_BDLPL: usize = sd::BDLPL.offset;
    pub(crate) const SD_BDLPU: usize = sd::BDLPU.offset;
}

// ---------------------------------------------------------------------------
// Codec descriptions
// ---------------------------------------------------------------------------

/// One widget or function group node of a virtual codec.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NodeDesc {
    /// Node id.
    pub nid: u8,
    /// Name, for logs.
    pub name: &'static str,
    /// `(parameter id, value)` pairs; unlisted parameters answer 0.
    pub params: Vec<(u8, u32)>,
    /// Pin default configuration (pins).
    pub config: u32,
    /// Initial pin widget control (pins).
    pub pinctl: u8,
    /// Connection list.
    pub conns: Vec<u8>,
    /// For converters: which of the codec's stream slots this feeds.
    pub stream_slot: Option<usize>,
    /// For pins with presence detect: a jack is plugged initially.
    pub present: bool,
}

impl NodeDesc {
    fn new(nid: u8, name: &'static str, params: &[(u8, u32)]) -> Self {
        Self {
            nid,
            name,
            params: params.to_vec(),
            config: 0,
            pinctl: 0,
            conns: Vec::new(),
            stream_slot: None,
            present: false,
        }
    }
    /// The value of parameter `id`, if listed.
    #[must_use]
    pub fn param(&self, id: u8) -> Option<u32> {
        self.params.iter().find(|(p, _)| *p == id).map(|(_, v)| *v)
    }
    /// The widget type, if the node has widget capabilities.
    #[must_use]
    pub fn widget_type(&self) -> Option<WidgetType> {
        WidgetCaps(self.param(param::AUDIO_WIDGET_CAP)?).widget_type()
    }
}

/// A virtual codec's description (QEMU `desc_codec`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CodecDesc {
    /// Codec address.
    pub cad: u8,
    /// Subsystem id answered by `GET_SUBSYSTEM_ID`.
    pub subsystem_id: u32,
    /// Nodes, root first.
    pub nodes: Vec<NodeDesc>,
}

/// QEMU vendor id.
pub const QEMU_VENDOR: u32 = 0x1af4;
/// QEMU `hda-duplex` with mixer emulation: vendor id `0x1af40022`.
pub const QEMU_DUPLEX_ID: u32 = (QEMU_VENDOR << 16) | 0x22;
/// QEMU `QEMU_HDA_PCM_FORMATS`: 16-bit, 16..96 kHz.
pub const QEMU_PCM_FORMATS: u32 = (1 << 17) | 0x1fc;
/// QEMU `QEMU_HDA_AMP_STEPS`.
pub const QEMU_AMP_STEPS: u32 = 0x4a;
/// QEMU `QEMU_HDA_AMP_CAPS` (mixer emulation on).
pub const QEMU_AMP_CAPS: u32 = (1 << 31) | QEMU_AMP_STEPS | (QEMU_AMP_STEPS << 8) | (3 << 16);

const WCAP_STEREO: u32 = 1;
const WCAP_IN_AMP: u32 = 1 << 1;
const WCAP_OUT_AMP: u32 = 1 << 2;
const WCAP_AMP_OVRD: u32 = 1 << 3;
const WCAP_FORMAT_OVRD: u32 = 1 << 4;
const WCAP_UNSOL_CAP: u32 = 1 << 7;
const WCAP_CONN_LIST: u32 = 1 << 8;
const WCAP_POWER: u32 = 1 << 10;
const fn wtype(t: u32) -> u32 {
    t << 20
}

impl CodecDesc {
    /// QEMU's `hda-duplex` (`duplex_mixemu` in `hda-codec-common.h`):
    /// root, AFG 1, DAC 2, line-out pin 3 (conn 2), ADC 4 (conn 5),
    /// line-in pin 5. Parameter values are QEMU's exactly.
    #[must_use]
    pub fn qemu_duplex(cad: u8) -> Self {
        let id = QEMU_DUPLEX_ID;
        let root = NodeDesc::new(
            0,
            "root",
            &[
                (param::VENDOR_ID, id),
                (param::SUBSYSTEM_ID, id),
                (param::REV_ID, 0x0010_0101),
                (param::NODE_COUNT, 0x0001_0001),
            ],
        );
        let func = NodeDesc::new(
            1,
            "func",
            &[
                (param::FUNCTION_TYPE, 1),
                (param::SUBSYSTEM_ID, id),
                (param::NODE_COUNT, 0x0002_0004),
                (param::PCM, QEMU_PCM_FORMATS),
                (param::STREAM, 1),
                (param::AMP_IN_CAP, 0),
                (param::AMP_OUT_CAP, 0),
                (param::GPIO_CAP, 0),
                (param::AUDIO_FG_CAP, 0x0000_0808),
                (param::POWER_STATE, 0),
            ],
        );
        let mut dac = NodeDesc::new(
            2,
            "dac",
            &[
                (
                    param::AUDIO_WIDGET_CAP,
                    wtype(0) | WCAP_FORMAT_OVRD | WCAP_AMP_OVRD | WCAP_OUT_AMP | WCAP_STEREO,
                ),
                (param::PCM, QEMU_PCM_FORMATS),
                (param::STREAM, 1),
                (param::AMP_IN_CAP, 0),
                (param::AMP_OUT_CAP, QEMU_AMP_CAPS),
            ],
        );
        dac.stream_slot = Some(0);
        let mut out = NodeDesc::new(
            3,
            "out",
            &[
                (
                    param::AUDIO_WIDGET_CAP,
                    wtype(4) | WCAP_CONN_LIST | WCAP_STEREO,
                ),
                (param::PIN_CAP, 1 << 4),
                (param::CONNLIST_LEN, 1),
                (param::AMP_IN_CAP, 0),
                (param::AMP_OUT_CAP, 0),
            ],
        );
        out.config = 0x0000_4010;
        out.pinctl = 0x40;
        out.conns = vec![2];
        let mut adc = NodeDesc::new(
            4,
            "adc",
            &[
                (
                    param::AUDIO_WIDGET_CAP,
                    wtype(1)
                        | WCAP_CONN_LIST
                        | WCAP_FORMAT_OVRD
                        | WCAP_AMP_OVRD
                        | WCAP_IN_AMP
                        | WCAP_STEREO,
                ),
                (param::CONNLIST_LEN, 1),
                (param::PCM, QEMU_PCM_FORMATS),
                (param::STREAM, 1),
                (param::AMP_IN_CAP, QEMU_AMP_CAPS),
                (param::AMP_OUT_CAP, 0),
            ],
        );
        adc.stream_slot = Some(1);
        adc.conns = vec![5];
        let mut inp = NodeDesc::new(
            5,
            "in",
            &[
                (param::AUDIO_WIDGET_CAP, wtype(4) | WCAP_STEREO),
                (param::PIN_CAP, 1 << 5),
                (param::AMP_IN_CAP, 0),
                (param::AMP_OUT_CAP, 0),
            ],
        );
        inp.config = 0x0080_5020;
        inp.pinctl = 0x20;
        Self {
            cad,
            subsystem_id: id,
            nodes: vec![root, func, dac, out, adc, inp],
        }
    }

    /// A richer reference codec: root, AFG 1 (with power control), DAC 2
    /// (power), mixer 3 (conns 2, 7; input amps), headphone pin 4 (conn 3;
    /// presence detect, unsolicited capable, EAPD, HP drive), ADC 5
    /// (conn 6; power), microphone pin 6 (VREF 80/50), beep 7. Vendor id
    /// `0x1af4_0099`. The headphone jack is plugged initially.
    #[must_use]
    pub fn reference(cad: u8) -> Self {
        let id = (QEMU_VENDOR << 16) | 0x99;
        let pcm = 0x0007_07ff; // 8..192 kHz, 8/16/20/24 bit
        let amp_out = (1u32 << 31) | 0x40 | (0x5f << 8) | (3 << 16);
        let amp_in = (1u32 << 31) | 0x0b | (0x1f << 8) | (5 << 16);
        let root = NodeDesc::new(
            0,
            "root",
            &[
                (param::VENDOR_ID, id),
                (param::SUBSYSTEM_ID, 0),
                (param::REV_ID, 0x0010_0300),
                (param::NODE_COUNT, 0x0001_0001),
            ],
        );
        let func = NodeDesc::new(
            1,
            "afg",
            &[
                (param::FUNCTION_TYPE, 0x101),
                (param::NODE_COUNT, 0x0002_0006),
                (param::PCM, pcm),
                (param::STREAM, 1),
                (param::AMP_IN_CAP, 0),
                (param::AMP_OUT_CAP, amp_out),
                (param::GPIO_CAP, 0),
                (param::AUDIO_FG_CAP, 0x0000_0404),
                (param::POWER_STATE, 0x8000_000f),
            ],
        );
        let mut dac = NodeDesc::new(
            2,
            "dac",
            &[
                (
                    param::AUDIO_WIDGET_CAP,
                    wtype(0) | WCAP_POWER | WCAP_OUT_AMP | WCAP_STEREO,
                ),
                (param::AMP_OUT_CAP, 0),
            ],
        );
        dac.stream_slot = Some(0);
        let mut mixer = NodeDesc::new(
            3,
            "mixer",
            &[
                (
                    param::AUDIO_WIDGET_CAP,
                    wtype(2) | WCAP_CONN_LIST | WCAP_IN_AMP | WCAP_AMP_OVRD | WCAP_STEREO,
                ),
                (param::CONNLIST_LEN, 2),
                (param::AMP_IN_CAP, amp_in),
            ],
        );
        mixer.conns = vec![2, 7];
        let mut hp = NodeDesc::new(
            4,
            "hp",
            &[
                (
                    param::AUDIO_WIDGET_CAP,
                    wtype(4)
                        | WCAP_CONN_LIST
                        | WCAP_UNSOL_CAP
                        | WCAP_OUT_AMP
                        | WCAP_AMP_OVRD
                        | WCAP_STEREO,
                ),
                (param::PIN_CAP, (1 << 16) | (1 << 4) | (1 << 3) | (1 << 2)),
                (param::CONNLIST_LEN, 1),
                (param::AMP_OUT_CAP, 1 << 31),
            ],
        );
        hp.config = 0x0221_401f;
        hp.pinctl = 0;
        hp.conns = vec![3];
        hp.present = true;
        let mut adc = NodeDesc::new(
            5,
            "adc",
            &[
                (
                    param::AUDIO_WIDGET_CAP,
                    wtype(1)
                        | WCAP_CONN_LIST
                        | WCAP_POWER
                        | WCAP_IN_AMP
                        | WCAP_AMP_OVRD
                        | WCAP_STEREO,
                ),
                (param::CONNLIST_LEN, 1),
                (param::AMP_IN_CAP, amp_in),
            ],
        );
        adc.stream_slot = Some(1);
        adc.conns = vec![6];
        let mut mic = NodeDesc::new(
            6,
            "mic",
            &[
                (
                    param::AUDIO_WIDGET_CAP,
                    wtype(4) | WCAP_UNSOL_CAP | WCAP_STEREO,
                ),
                (param::PIN_CAP, ((0x12) << 8) | (1 << 5) | (1 << 2)),
            ],
        );
        mic.config = 0x01a1_9030;
        mic.pinctl = 0;
        mic.present = true;
        let beep = NodeDesc::new(
            7,
            "beep",
            &[
                (
                    param::AUDIO_WIDGET_CAP,
                    wtype(7) | WCAP_OUT_AMP | WCAP_AMP_OVRD,
                ),
                (param::AMP_OUT_CAP, 0),
            ],
        );
        Self {
            cad,
            subsystem_id: 0x1af4_0001,
            nodes: vec![root, func, dac, mixer, hp, adc, mic, beep],
        }
    }
}

/// Per-amp state: `[left, right]` of `(gain, mute)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AmpState {
    /// Gain step per channel.
    pub gain: [u8; 2],
    /// Mute per channel.
    pub mute: [bool; 2],
}

/// Mutable state of one node.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NodeState {
    /// Pin configuration (settable with the four byte verbs).
    pub config: u32,
    /// Pin widget control.
    pub pinctl: u8,
    /// Connection select.
    pub conn_sel: u8,
    /// Output amp.
    pub amp_out: AmpState,
    /// Input amps by index (16 is the architectural maximum).
    pub amp_in: [AmpState; 16],
    /// Power state setting (actual follows it).
    pub power: u8,
    /// Converter stream tag and channel.
    pub conv: ConvStream,
    /// Converter format.
    pub format: u16,
    /// Unsolicited response enable byte.
    pub unsol: u8,
    /// EAPD/BTL byte.
    pub eapd: u8,
    /// Jack present (pins with presence detect).
    pub present: bool,
    /// Processing coefficient index (vendor verbs accepted and stored).
    pub coef_index: u16,
}

/// A virtual codec: description plus state.
#[derive(Debug, Clone)]
pub struct VirtualCodec {
    desc: CodecDesc,
    state: Vec<NodeState>,
    /// Every verb received: `(nid, verb12, payload)`.
    pub verbs: Vec<(u8, u16, u16)>,
}

impl VirtualCodec {
    fn new(desc: CodecDesc) -> Self {
        let state = desc
            .nodes
            .iter()
            .map(|n| NodeState {
                config: n.config,
                pinctl: n.pinctl,
                conn_sel: 0,
                amp_out: AmpState::default(),
                amp_in: [AmpState::default(); 16],
                power: 0,
                conv: ConvStream::default(),
                format: 0,
                unsol: 0,
                eapd: 0,
                present: n.present,
                coef_index: 0,
            })
            .collect();
        Self {
            desc,
            state,
            verbs: Vec::new(),
        }
    }
    /// The description.
    #[must_use]
    pub fn desc(&self) -> &CodecDesc {
        &self.desc
    }
    fn index(&self, nid: u8) -> Option<usize> {
        self.desc.nodes.iter().position(|n| n.nid == nid)
    }
    /// The state of node `nid`.
    #[must_use]
    pub fn node(&self, nid: u8) -> Option<&NodeState> {
        self.index(nid).map(|i| &self.state[i])
    }
    /// The converter node feeding stream slot `slot` (0 = DAC, 1 = ADC in
    /// the built-in codecs).
    #[must_use]
    pub fn converter(&self, slot: usize) -> Option<&NodeState> {
        self.desc
            .nodes
            .iter()
            .position(|n| n.stream_slot == Some(slot))
            .map(|i| &self.state[i])
    }
    /// Reset every node to its description (`SET_CODEC_RESET`, link reset).
    fn reset(&mut self) {
        let fresh = Self::new(self.desc.clone());
        self.state = fresh.state;
    }

    /// Execute one verb (QEMU `hda_audio_command`): `Some(response)`, or
    /// `None` for a node the codec does not have (QEMU answers 0; a real
    /// codec answers nothing — the model answers 0 like QEMU unless
    /// `strict`).
    fn command(&mut self, nid: u8, data: u32, strict: bool) -> Option<u32> {
        let v = Verb(data & 0xf_ffff);
        let (verb12, payload) = match v.form() {
            VerbForm::Short { verb, payload } => (verb, u16::from(payload)),
            VerbForm::Long { verb, payload } => (verb, payload),
        };
        self.verbs.push((nid, verb12, payload));
        let Some(i) = self.index(nid) else {
            return if strict { None } else { Some(0) };
        };
        let kind = self.desc.nodes[i].widget_type();
        let resp = match verb12 {
            verb::PARAMETERS => self.desc.nodes[i].param(payload as u8).unwrap_or(0),
            verb::GET_SUBSYSTEM_ID => self.desc.subsystem_id,
            verb::GET_CONNECT_LIST => {
                let conns = &self.desc.nodes[i].conns;
                let long = self.desc.nodes[i].param(param::CONNLIST_LEN).unwrap_or(0) & 0x80 != 0;
                let (shift, per) = if long { (16, 2) } else { (8, 4) };
                let mut r = 0u32;
                let mut idx = payload as usize;
                let mut s = 0;
                while idx < conns.len() && s < per {
                    r |= u32::from(conns[idx]) << (s * shift);
                    idx += 1;
                    s += 1;
                }
                r
            }
            verb::GET_CONNECT_SEL => u32::from(self.state[i].conn_sel),
            verb::SET_CONNECT_SEL => {
                self.state[i].conn_sel = payload as u8;
                0
            }
            verb::GET_CONFIG_DEFAULT => self.state[i].config,
            verb::SET_CONFIG_DEFAULT_BYTES_0 => {
                self.state[i].config = (self.state[i].config & !0xff) | u32::from(payload & 0xff);
                0
            }
            verb::SET_CONFIG_DEFAULT_BYTES_1 => {
                self.state[i].config =
                    (self.state[i].config & !0xff00) | (u32::from(payload & 0xff) << 8);
                0
            }
            verb::SET_CONFIG_DEFAULT_BYTES_2 => {
                self.state[i].config =
                    (self.state[i].config & !0xff_0000) | (u32::from(payload & 0xff) << 16);
                0
            }
            verb::SET_CONFIG_DEFAULT_BYTES_3 => {
                self.state[i].config =
                    (self.state[i].config & !0xff00_0000) | (u32::from(payload & 0xff) << 24);
                0
            }
            verb::GET_PIN_WIDGET_CONTROL => u32::from(self.state[i].pinctl),
            verb::SET_PIN_WIDGET_CONTROL => {
                self.state[i].pinctl = payload as u8;
                0
            }
            verb::GET_PIN_SENSE => {
                if kind == Some(WidgetType::Pin) && self.state[i].present {
                    PinSense(0).with(PinSense::PRESENCE, 1).0
                } else {
                    0
                }
            }

            verb::GET_UNSOLICITED_RESPONSE => u32::from(self.state[i].unsol),
            verb::SET_UNSOLICITED_ENABLE => {
                self.state[i].unsol = payload as u8;
                0
            }
            verb::GET_EAPD_BTLENABLE => u32::from(self.state[i].eapd),
            verb::SET_EAPD_BTLENABLE => {
                self.state[i].eapd = payload as u8;
                0
            }
            verb::SET_CHANNEL_STREAMID => {
                self.state[i].conv = ConvStream::from_payload(payload as u8);
                0
            }
            verb::GET_CONV => u32::from(self.state[i].conv.payload()),
            verb::SET_STREAM_FORMAT => {
                self.state[i].format = payload;
                0
            }
            verb::GET_STREAM_FORMAT => u32::from(self.state[i].format),
            verb::GET_AMP_GAIN_MUTE => {
                let g = AmpGet::from_payload(payload);
                let st = if g.output {
                    self.state[i].amp_out
                } else {
                    self.state[i].amp_in[usize::from(g.index & 0xf)]
                };
                let ch = usize::from(!g.left);
                u32::from(st.gain[ch] & 0x7f) | (u32::from(st.mute[ch]) << 7)
            }
            verb::SET_AMP_GAIN_MUTE => {
                let s = AmpSet::from_payload(payload);
                let st = &mut self.state[i];
                let apply = |a: &mut AmpState| {
                    if s.left {
                        a.gain[0] = s.gain;
                        a.mute[0] = s.mute;
                    }
                    if s.right {
                        a.gain[1] = s.gain;
                        a.mute[1] = s.mute;
                    }
                };
                if s.output {
                    apply(&mut st.amp_out);
                }
                if s.input {
                    apply(&mut st.amp_in[usize::from(s.index & 0xf)]);
                }
                0
            }
            verb::SET_POWER_STATE => {
                self.state[i].power = (payload & 0xf) as u8;
                0
            }
            verb::GET_POWER_STATE => {
                PowerStateStatus::settled(PowerState::from_code(self.state[i].power)).0
            }
            verb::SET_CODEC_RESET => {
                self.reset();
                0
            }
            verb::GET_COEF_INDEX => u32::from(self.state[i].coef_index),
            verb::SET_COEF_INDEX => {
                self.state[i].coef_index = payload;
                0
            }
            _ => 0,
        };
        Some(resp)
    }
}

// ---------------------------------------------------------------------------
// Controller model
// ---------------------------------------------------------------------------

/// Static controller properties and timing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// Input stream descriptors (`GCAP.ISS`).
    pub input_streams: u8,
    /// Output stream descriptors (`GCAP.OSS`).
    pub output_streams: u8,
    /// 64-bit addressing (`GCAP.64OK`).
    pub addr64: bool,
    /// `VMAJ`/`VMIN`.
    pub version: (u8, u8),
    /// `OUTPAY`/`INPAY` (QEMU: 0x3c / 0x1d).
    pub outpay: u16,
    /// Input payload capability.
    pub inpay: u16,
    /// The codecs on the link.
    pub codecs: Vec<CodecDesc>,
    /// Time for `GCTL.CRST` to follow a write, both directions.
    pub crst_latency: Duration,
    /// Time from a CORB fetch (or immediate command) to the response.
    pub response_latency: Duration,
    /// DMA engine granularity under virtual time.
    pub dma_tick: Duration,
    /// Answer verbs to unknown nodes with 0 (QEMU) rather than silence.
    pub lenient_nodes: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            input_streams: 4,
            output_streams: 4,
            addr64: true,
            version: (1, 0),
            outpay: 0x3c,
            inpay: 0x1d,
            codecs: vec![CodecDesc::reference(0)],
            crst_latency: Duration::from_micros(50),
            response_latency: Duration::ZERO,
            dma_tick: Duration::from_millis(1),
            lenient_nodes: true,
        }
    }
}

impl ModelConfig {
    /// QEMU's `-device intel-hda -device hda-duplex`: ICH6, one duplex
    /// codec at address 0, immediate `CRST`, immediate responses.
    #[must_use]
    pub fn qemu_duplex() -> Self {
        Self {
            codecs: vec![CodecDesc::qemu_duplex(0)],
            crst_latency: Duration::ZERO,
            ..Self::default()
        }
    }
}

/// A fault to inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Codecs stop answering: CORB entries are consumed, nothing reaches
    /// the RIRB or `IR`.
    RirbNeverResponds,
    /// `GCTL.CRST` never changes after a write.
    CrstStuck,
    /// Codec `cad` is gone: no `STATESTS` bit, no answers.
    CodecAbsent(u8),
    /// Codec `cad` claims presence in `STATESTS` but never answers (a BIOS
    /// reporting a slot that does not exist).
    CodecSilent(u8),
    /// `CORBRP.RST` never reads back set.
    CorbRpResetStuck,
    /// Stream `index` reports a descriptor error at its next DMA step and
    /// stops.
    StreamDese(u8),
    /// Stream `index` reports a FIFO error at its next DMA step (and keeps going).
    StreamFifoe(u8),
    /// Stream `index`'s position stops advancing (BDL still consumed? no:
    /// nothing moves, no interrupts).
    PositionStuck(u8),
    /// Codec `cad` emits `count` unsolicited responses (tag `tag`) on the
    /// next tick.
    UnsolStorm {
        /// Codec address.
        cad: u8,
        /// Responses to emit.
        count: u16,
        /// Tag in each response.
        tag: u8,
    },
    /// The next RIRB write reports an overrun (`RIRBOIS`).
    RirbOverrun,
}

#[derive(Debug, Clone, Default)]
struct StreamModel {
    ctl: u32,
    lpib: u32,
    cbl: u32,
    lvi: u32,
    fmt: u32,
    bdlpl: u32,
    bdlpu: u32,
    bdl: Vec<BdlEntry>,
    entry: usize,
    entry_pos: u32,
    started_at: Option<Instant>,
    /// Bytes the engine should have moved since start.
    moved: u64,
    dese_pending: bool,
    fifoe_pending: bool,
    stuck: bool,
    /// Playback bytes read from guest memory.
    sink: Vec<u8>,
    /// Capture sample counter.
    capture_phase: u32,
}

impl StreamModel {
    fn running(&self) -> bool {
        self.ctl & 2 != 0
    }
}

/// The controller model.
#[derive(Debug)]
pub struct HdaModel {
    cfg: ModelConfig,
    presence: Presence,
    now: Instant,
    gctl: u32,
    crst_actual: bool,
    crst_change_at: Option<Instant>,
    crst_stuck: bool,
    wake_en: u32,
    state_sts: u32,
    int_ctl: u32,
    wall_base: Instant,
    ssync: u32,
    old_ssync: u32,
    corb_lbase: u32,
    corb_ubase: u32,
    corb_rp: u32,
    corb_wp: u32,
    corb_ctl: u32,
    corb_sts: u32,
    corbrp_rst_stuck: bool,
    rirb_lbase: u32,
    rirb_ubase: u32,
    rirb_wp: u32,
    rirb_cnt: u32,
    rirb_ctl: u32,
    rirb_sts: u32,
    rirb_count: u32,
    dp_lbase: u32,
    dp_ubase: u32,
    icw: u32,
    irr: u32,
    ics: u32,
    streams: Vec<StreamModel>,
    codecs: Vec<VirtualCodec>,
    absent: Vec<u8>,
    silent: Vec<u8>,
    no_responses: bool,
    rirb_overrun_once: bool,
    pending: VecDeque<(Instant, Response)>,
    unsol_storm: Vec<(u8, u16, u8)>,
    /// Every CORB verb fetched, in order.
    pub fetched: Vec<Verb>,
    /// Responses written to the RIRB.
    pub rirb_writes: u64,
    /// Immediate commands executed.
    pub immediate_cmds: u64,
    /// Register writes to read-only registers.
    pub ro_writes: u64,
}

impl HdaModel {
    /// A model with `cfg`, as after power-on: link in reset (`CRST` = 0).
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let n = usize::from(cfg.input_streams + cfg.output_streams).min(MAX_STREAMS);
        let codecs = cfg.codecs.iter().cloned().map(VirtualCodec::new).collect();
        let mut m = Self {
            cfg,
            presence: Presence::new(BAR0_SIZE),
            now: Instant::ZERO,
            gctl: 0,
            crst_actual: false,
            crst_change_at: None,
            crst_stuck: false,
            wake_en: 0,
            state_sts: 0,
            int_ctl: 0,
            wall_base: Instant::ZERO,
            ssync: 0,
            old_ssync: 0,
            corb_lbase: 0,
            corb_ubase: 0,
            corb_rp: 0,
            corb_wp: 0,
            corb_ctl: 0,
            corb_sts: 0,
            corbrp_rst_stuck: false,
            rirb_lbase: 0,
            rirb_ubase: 0,
            rirb_wp: 0,
            rirb_cnt: 0,
            rirb_ctl: 0,
            rirb_sts: 0,
            rirb_count: 0,
            dp_lbase: 0,
            dp_ubase: 0,
            icw: 0,
            irr: 0,
            ics: 0,
            streams: (0..n).map(|_| StreamModel::default()).collect(),
            codecs,
            absent: Vec::new(),
            silent: Vec::new(),
            no_responses: false,
            rirb_overrun_once: false,
            pending: VecDeque::new(),
            unsol_storm: Vec::new(),
            fetched: Vec::new(),
            rirb_writes: 0,
            immediate_cmds: 0,
            ro_writes: 0,
        };
        m.cold_reset();
        m
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::RirbNeverResponds => self.no_responses = true,
            Fault::CrstStuck => self.crst_stuck = true,
            Fault::CodecAbsent(cad) => {
                self.absent.push(cad);
                self.state_sts &= !(1 << cad);
            }
            Fault::CodecSilent(cad) => self.silent.push(cad),
            Fault::CorbRpResetStuck => self.corbrp_rst_stuck = true,
            Fault::StreamDese(i) => {
                if let Some(s) = self.streams.get_mut(usize::from(i)) {
                    s.dese_pending = true;
                }
            }
            Fault::StreamFifoe(i) => {
                if let Some(s) = self.streams.get_mut(usize::from(i)) {
                    s.fifoe_pending = true;
                }
            }
            Fault::PositionStuck(i) => {
                if let Some(s) = self.streams.get_mut(usize::from(i)) {
                    s.stuck = true;
                }
            }
            Fault::UnsolStorm { cad, count, tag } => self.unsol_storm.push((cad, count, tag)),
            Fault::RirbOverrun => self.rirb_overrun_once = true,
        }
    }
    /// Clear every sticky fault (a vanished device stays gone).
    pub fn clear_faults(&mut self) {
        self.no_responses = false;
        self.crst_stuck = false;
        self.corbrp_rst_stuck = false;
        self.rirb_overrun_once = false;
        for s in &mut self.streams {
            s.stuck = false;
            s.dese_pending = false;
            s.fifoe_pending = false;
        }
    }
    /// The device leaves the bus: every read returns all ones, writes are dropped.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Codec `cad`, if present.
    #[must_use]
    pub fn codec(&self, cad: u8) -> Option<&VirtualCodec> {
        self.codecs.iter().find(|c| c.desc.cad == cad)
    }
    /// Plug or unplug the jack of pin `nid` on codec `cad`; emits an
    /// unsolicited response if the pin has it enabled and the controller
    /// accepts them (`GCTL.UNSOL`).
    pub fn plug_jack(&mut self, bus: &mut Bus, cad: u8, nid: u8, present: bool) {
        let Some(ci) = self.codecs.iter().position(|c| c.desc.cad == cad) else {
            return;
        };
        let Some(ni) = self.codecs[ci].index(nid) else {
            return;
        };
        self.codecs[ci].state[ni].present = present;
        let en = UnsolEnable::from_payload(self.codecs[ci].state[ni].unsol);
        if en.enabled && self.gctl & 0x100 != 0 {
            let r = Response::unsolicited(cad, UnsolResponse::pin_sense(en.tag, present).0);
            self.deliver_response(bus, r);
        }
    }
    /// Bytes stream `index` has played (read from guest memory) so far.
    #[must_use]
    pub fn played(&self, index: u8) -> &[u8] {
        self.streams
            .get(usize::from(index))
            .map_or(&[], |s| &s.sink)
    }
    /// Forget the played bytes of stream `index`.
    pub fn clear_played(&mut self, index: u8) {
        if let Some(s) = self.streams.get_mut(usize::from(index)) {
            s.sink.clear();
        }
    }
    /// Is stream `index`'s DMA engine running?
    #[must_use]
    pub fn stream_running(&self, index: u8) -> bool {
        self.streams
            .get(usize::from(index))
            .is_some_and(StreamModel::running)
    }
    /// The BDL stream `index` parsed at its last start.
    #[must_use]
    pub fn stream_bdl(&self, index: u8) -> &[BdlEntry] {
        self.streams.get(usize::from(index)).map_or(&[], |s| &s.bdl)
    }
    /// `CORBRP` as the controller holds it (the last entry fetched).
    #[must_use]
    pub fn corb_rp(&self) -> u32 {
        self.corb_rp & 0xff
    }
    /// `RIRBWP`.
    #[must_use]
    pub fn rirb_wp(&self) -> u32 {
        self.rirb_wp & 0xff
    }
    /// `GCTL` as the controller holds it.
    #[must_use]
    pub fn gctl(&self) -> u32 {
        (self.gctl & !1) | u32::from(self.crst_actual)
    }
    /// `INTSTS` as computed now.
    #[must_use]
    pub fn intsts(&self) -> u32 {
        self.compute_intsts()
    }

    fn present_mask(&self) -> u32 {
        self.codecs
            .iter()
            .filter(|c| !self.absent.contains(&c.desc.cad))
            .fold(0, |m, c| m | (1 << c.desc.cad))
    }

    /// `intel_hda_reset` / `device_cold_reset`: registers to reset values,
    /// codecs to their descriptions, `STATESTS` with the present codecs.
    fn cold_reset(&mut self) {
        self.gctl &= 1; // keep CRST bit as written
        self.wake_en = 0;
        self.int_ctl = 0;
        self.wall_base = self.now;
        self.ssync = 0;
        self.old_ssync = 0;
        self.corb_lbase = 0;
        self.corb_ubase = 0;
        self.corb_rp = 0;
        self.corb_wp = 0;
        self.corb_ctl = 0;
        self.corb_sts = 0;
        self.rirb_lbase = 0;
        self.rirb_ubase = 0;
        self.rirb_wp = 0;
        self.rirb_cnt = 0;
        self.rirb_ctl = 0;
        self.rirb_sts = 0;
        self.rirb_count = 0;
        self.dp_lbase = 0;
        self.dp_ubase = 0;
        self.icw = 0;
        self.irr = 0;
        self.ics = 0;
        for s in &mut self.streams {
            let sink = std::mem::take(&mut s.sink);
            *s = StreamModel {
                ctl: u32::from(SdSts::FIFORDY.mask()) << 24,
                sink,
                ..StreamModel::default()
            };
        }
        for c in &mut self.codecs {
            c.reset();
        }
        self.pending.clear();
        self.state_sts = self.present_mask();
    }

    // -- interrupts ---------------------------------------------------------

    fn compute_intsts(&self) -> u32 {
        let mut sts = 0u32;
        let rirb_irq = self.rirb_sts & 1 != 0 || (self.rirb_sts & 4 != 0 && self.rirb_ctl & 4 != 0);
        if rirb_irq || self.corb_sts & 1 != 0 || self.state_sts & self.wake_en != 0 {
            sts |= 1 << 30;
        }
        for (i, s) in self.streams.iter().enumerate() {
            let ctl = SdCtl(s.ctl);
            let bcis = ctl.is_set(SdCtl::BCIS) && ctl.is_set(SdCtl::IOCE);
            let fifoe = ctl.is_set(SdCtl::FIFOE) && ctl.is_set(SdCtl::FEIE);
            let dese = ctl.is_set(SdCtl::DESE) && ctl.is_set(SdCtl::DEIE);
            if bcis || fifoe || dese {
                sts |= 1 << i;
            }
        }
        if sts & self.int_ctl != 0 {
            sts |= 1 << 31;
        }
        sts
    }

    // -- CORB / RIRB --------------------------------------------------------

    fn corb_addr(&self) -> BusAddr {
        BusAddr((u64::from(self.corb_ubase) << 32) | u64::from(self.corb_lbase))
    }
    fn rirb_addr(&self) -> BusAddr {
        BusAddr((u64::from(self.rirb_ubase) << 32) | u64::from(self.rirb_lbase))
    }
    fn rintcnt(&self) -> u32 {
        let n = self.rirb_cnt & 0xff;
        if n == 0 { 256 } else { n }
    }

    /// `intel_hda_send_command`: route a verb to its codec.
    fn send_command(&mut self, bus: &mut Bus, v: Verb) {
        let cad = v.cad();
        if v.indirect() {
            return;
        }
        if self.absent.contains(&cad) || self.silent.contains(&cad) || self.no_responses {
            if self.ics & 1 != 0 && !self.no_responses {
                // an immediate command to nowhere: the controller never
                // sets IRV; leave ICB set so the driver times out
            }
            return;
        }
        let Some(ci) = self.codecs.iter().position(|c| c.desc.cad == cad) else {
            return;
        };
        let lenient = self.cfg.lenient_nodes;
        let Some(resp) = self.codecs[ci].command(v.nid(), v.data(), !lenient) else {
            return;
        };
        let r = Response::solicited(cad, resp);
        if self.cfg.response_latency.is_zero() {
            self.deliver_response(bus, r);
        } else {
            let at = self.now + self.cfg.response_latency;
            self.pending.push_back((at, r));
        }
    }

    /// `intel_hda_response`: into `IR` for an immediate command, else into
    /// the RIRB with QEMU's `RINTCNT` accounting.
    fn deliver_response(&mut self, bus: &mut Bus, r: Response) {
        if self.ics & 1 != 0 && !r.is_unsolicited() {
            self.irr = r.resp;
            self.ics &= !(1 | 0xf0);
            self.ics |= 2 | (u32::from(r.cad()) << 4);
            return;
        }
        if self.rirb_ctl & 2 == 0 {
            // "rirb dma disabled, drop codec response"
            return;
        }
        let wp = (self.rirb_wp + 1) & 0xff;
        let addr = self.rirb_addr().offset(u64::from(wp) * 8);
        bus.write(addr, &r.to_le_bytes());
        self.rirb_wp = wp;
        self.rirb_writes += 1;
        if self.rirb_overrun_once {
            // RIRBOIS is status; RIRBOIC only gates the interrupt (spec
            // §3.3.29; QEMU gates the status too).
            self.rirb_overrun_once = false;
            self.rirb_sts |= 4;
        }
        self.rirb_count += 1;
        if self.rirb_count == self.rintcnt() {
            if self.rirb_ctl & 1 != 0 {
                self.rirb_sts |= 1;
            }
        } else if (self.corb_rp & 0xff) == (self.corb_wp & 0xff) && self.rirb_ctl & 1 != 0 {
            self.rirb_sts |= 1;
        }
    }

    /// `intel_hda_corb_run`.
    fn corb_run(&mut self, bus: &mut Bus) {
        if self.ics & 1 != 0 {
            let v = Verb(self.icw);
            self.immediate_cmds += 1;
            self.send_command(bus, v);
            // ICB clears once the command went out on the link whether or
            // not a response ever arrives (IRV says that); Linux waits for
            // ICB, then for IRV (azx_single_send_cmd).
            self.ics &= !1;
            return;
        }
        loop {
            if self.corb_ctl & 2 == 0 {
                return;
            }
            if (self.corb_rp & 0xff) == (self.corb_wp & 0xff) {
                return;
            }
            if self.rirb_count == self.rintcnt() {
                return;
            }
            let rp = (self.corb_rp + 1) & 0xff;
            let verb = Verb(bus.read_u32_le(self.corb_addr().offset(u64::from(rp) * 4)));
            self.corb_rp = (self.corb_rp & 0x8000) | rp;
            self.fetched.push(verb);
            self.send_command(bus, verb);
        }
    }

    // -- streams ------------------------------------------------------------

    fn parse_bdl(&mut self, bus: &mut Bus, i: usize) {
        let s = &self.streams[i];
        let base = BusAddr((u64::from(s.bdlpu) << 32) | u64::from(s.bdlpl));
        let n = (s.lvi & 0xff) as usize + 1;
        let mut bdl = Vec::with_capacity(n);
        for k in 0..n {
            let mut b = [0u8; 16];
            bus.read(base.offset(k as u64 * 16), &mut b);
            bdl.push(BdlEntry::from_le_bytes(b));
        }
        let s = &mut self.streams[i];
        s.bdl = bdl;
        s.lpib = 0;
        s.entry = 0;
        s.entry_pos = 0;
        s.moved = 0;
        s.started_at = Some(self.now);
    }

    fn bytes_per_second(fmt: u32) -> u64 {
        u64::from(StreamFormat(fmt as u16).bytes_per_second().unwrap_or(0))
    }

    /// Move `len` bytes through stream `i`'s BDL (`intel_hda_xfer`).
    fn xfer(&mut self, bus: &mut Bus, i: usize, mut len: u32) {
        let output = i >= usize::from(self.cfg.input_streams);
        let dp_enabled = self.dp_lbase & 1 != 0;
        let dp_addr = BusAddr((u64::from(self.dp_ubase) << 32) | u64::from(self.dp_lbase & !1));
        let s = &mut self.streams[i];
        if s.bdl.is_empty() || s.cbl == 0 {
            return;
        }
        if s.dese_pending {
            s.dese_pending = false;
            s.ctl |= u32::from(SdSts::DESE.mask()) << 24;
            s.ctl &= !2; // the DMA engine stops on a descriptor error
            return;
        }
        if s.fifoe_pending {
            s.fifoe_pending = false;
            s.ctl |= u32::from(SdSts::FIFOE.mask()) << 24;
        }
        let mut irq = false;
        let mut guard = s.bdl.len() * 2 + 2;
        while len > 0 && guard > 0 {
            guard -= 1;
            let e = s.bdl[s.entry];
            let mut copy = len.min(s.cbl - s.lpib);
            copy = copy.min(e.len - s.entry_pos);
            if copy > 0 {
                let addr = BusAddr(e.addr + u64::from(s.entry_pos));
                if output {
                    let mut buf = vec![0u8; copy as usize];
                    bus.read(addr, &mut buf);
                    s.sink.extend_from_slice(&buf);
                } else {
                    let mut buf = vec![0u8; copy as usize];
                    for (k, b) in buf.iter_mut().enumerate() {
                        // a sawtooth per sample word, deterministic
                        let pos = s.capture_phase.wrapping_add(k as u32);
                        let sample = pos >> 1;
                        *b = if pos.is_multiple_of(2) {
                            (sample & 0xff) as u8
                        } else {
                            ((sample >> 8) & 0xff) as u8
                        };
                    }
                    s.capture_phase = s.capture_phase.wrapping_add(copy);
                    bus.write(addr, &buf);
                }
                s.lpib += copy;
                s.entry_pos += copy;
                len -= copy;
            }
            if s.entry_pos >= e.len {
                if e.ioc {
                    irq = true;
                }
                s.entry_pos = 0;
                s.entry += 1;
                if s.entry >= s.bdl.len() {
                    s.entry = 0;
                    s.lpib = 0;
                }
            }
            if s.lpib >= s.cbl {
                s.lpib = 0;
                s.entry = 0;
                s.entry_pos = 0;
            }
        }
        if dp_enabled {
            bus.write_u32_le(dp_addr.offset(i as u64 * 8), s.lpib);
        }
        if irq {
            s.ctl |= u32::from(SdSts::BCIS.mask()) << 24;
        }
    }

    fn advance_streams(&mut self, bus: &mut Bus) {
        for i in 0..self.streams.len() {
            let s = &self.streams[i];
            if !s.running() || s.stuck {
                continue;
            }
            let synced = if i < 30 {
                (self.ssync | self.old_ssync) & (1 << i) != 0
            } else {
                false
            };
            if synced {
                continue;
            }
            let Some(start) = s.started_at else {
                continue;
            };
            let bps = Self::bytes_per_second(s.fmt);
            let elapsed = self.now.since(start).as_nanos() as u64;
            let should = elapsed * bps / 1_000_000_000;
            let due = should.saturating_sub(s.moved) & !3; // whole samples
            if due == 0 {
                continue;
            }
            self.streams[i].moved += due;
            self.xfer(bus, i, due.min(u64::from(u32::MAX)) as u32);
        }
    }

    fn set_st_ctl(&mut self, bus: &mut Bus, i: usize, old: u32) {
        let s = &mut self.streams[i];
        if s.ctl & 1 != 0 {
            // reset: everything but SRST cleared, FIFO ready
            s.ctl = (u32::from(SdSts::FIFORDY.mask()) << 24) | 1;
            s.lpib = 0;
            s.started_at = None;
        }
        let s = &self.streams[i];
        if (s.ctl & 2) != (old & 2) {
            if s.ctl & 2 != 0 {
                self.parse_bdl(bus, i);
            } else {
                self.streams[i].started_at = None;
            }
        }
    }

    // -- register file -------------------------------------------------------

    fn wallclk(&self) -> u32 {
        let ns = self.now.since(self.wall_base).as_nanos();
        ((ns * 24 / 1000) & 0xffff_ffff) as u32
    }

    fn stream_index(offset: usize) -> Option<(usize, usize)> {
        if !(regs::SD_BASE..regs::SD_BASE + regs::SD_STRIDE * MAX_STREAMS).contains(&offset) {
            return None;
        }
        let i = (offset - regs::SD_BASE) / regs::SD_STRIDE;
        Some((i, (offset - regs::SD_BASE) % regs::SD_STRIDE))
    }

    fn read_dword_inner(&mut self, offset: usize) -> u32 {
        match offset {
            off::GCAP => {
                let gcap = u32::from(self.cfg.addr64)
                    | (u32::from(self.cfg.input_streams) << 8)
                    | (u32::from(self.cfg.output_streams) << 12);
                gcap | (u32::from(self.cfg.version.1) << 16) | (u32::from(self.cfg.version.0) << 24)
            }
            off::OUTPAY => u32::from(self.cfg.outpay) | (u32::from(self.cfg.inpay) << 16),
            off::GCTL => self.gctl(),
            off::WAKEEN => self.wake_en | (self.state_sts << 16),
            off::GSTS | off::LLCH => 0,
            off::OUTSTRMPAY => 0x3c | (0x1d << 16),
            off::INTCTL => self.int_ctl,
            off::INTSTS => self.compute_intsts(),
            off::WALLCLK => self.wallclk(),
            off::OLD_SSYNC => self.old_ssync,
            off::SSYNC => self.ssync,
            off::CORBLBASE => self.corb_lbase,
            off::CORBUBASE => self.corb_ubase,
            off::CORBWP => {
                let rst = if self.corbrp_rst_stuck {
                    0
                } else {
                    self.corb_rp & 0x8000
                };
                (self.corb_wp & 0xff) | (((self.corb_rp & 0xff) | rst) << 16)
            }
            off::CORBCTL => self.corb_ctl | (self.corb_sts << 8) | (0x42 << 16),
            off::RIRBLBASE => self.rirb_lbase,
            off::RIRBUBASE => self.rirb_ubase,
            off::RIRBWP => (self.rirb_wp & 0xff) | ((self.rirb_cnt & 0xff) << 16),
            off::RIRBCTL => self.rirb_ctl | (self.rirb_sts << 8) | (0x42 << 16),
            off::IC => self.icw,
            off::IR => self.irr,
            off::IRS => self.ics,
            off::DPLBASE => self.dp_lbase,
            off::DPUBASE => self.dp_ubase,
            _ => match Self::stream_index(offset) {
                Some((i, r)) if i < self.streams.len() => {
                    let s = &self.streams[i];
                    match r {
                        off::SD_CTL => s.ctl,
                        off::SD_LPIB => s.lpib,
                        off::SD_CBL => s.cbl,
                        off::SD_LVI => s.lvi & 0xff,
                        off::SD_FIFOSIZE => {
                            let fifos = if s.fmt != 0 { u32::from(FIFO_SIZE) } else { 0 };
                            fifos | (s.fmt << 16)
                        }

                        off::SD_BDLPL => s.bdlpl,
                        off::SD_BDLPU => s.bdlpu,
                        _ => 0,
                    }
                }
                _ => 0,
            },
        }
    }

    /// A write of `width` at `offset`, applied with the register's write
    /// mask and RW1C bits, byte-granular (`intel_hda_reg_write`).
    fn write_inner(&mut self, bus: &mut Bus, offset: usize, width: Width, value: u64) {
        let base = offset & !3;
        let shift = ((offset & 3) * 8) as u32;
        let bits = (width.mask() as u32) << shift;
        let val = ((value as u32) << shift) & bits;
        // (wmask, wclear) per dword
        let (wmask, wclear): (u32, u32) = match base {
            off::GCTL => (0x0103, 0),
            off::WAKEEN => (0x7fff | (0x7fff << 16), 0x7fff << 16),
            off::INTCTL => (0xc000_00ff, 0),
            off::INTSTS => (0, 0),
            off::OLD_SSYNC | off::SSYNC => (0x3fff_ffff, 0),
            off::CORBLBASE | off::RIRBLBASE => (0xffff_ff80, 0),
            off::CORBUBASE | off::RIRBUBASE | off::IC | off::DPUBASE => (0xffff_ffff, 0),
            off::CORBWP => (0xff | (0x80ff << 16), 0),
            off::CORBCTL => (0x03 | (0x01 << 8), 0x01 << 8),
            off::RIRBWP => (0x8000 | (0xff << 16), 0),
            off::RIRBCTL => (0x07 | (0x05 << 8), 0x05 << 8),
            off::IRS => (0x0003, 0x0002),
            off::DPLBASE => (0xffff_ff81, 0),
            _ => match Self::stream_index(base) {
                Some((i, r)) if i < self.streams.len() => match r {
                    off::SD_CTL => (0x1cff_001f, 0x1c00_0000),
                    off::SD_CBL | off::SD_BDLPU => (0xffff_ffff, 0),
                    off::SD_LVI => (0xff, 0),
                    off::SD_FIFOSIZE => (0x7f7f << 16, 0),
                    off::SD_BDLPL => (0xffff_ff80, 0),
                    _ => (0, 0),
                },
                _ => (0, 0),
            },
        };
        if wmask & bits == 0 {
            self.ro_writes += 1;
            return;
        }
        let m = wmask & bits;
        let apply = |cur: u32| ((cur & !m) | (val & m)) & !(val & wclear & bits);
        match base {
            off::GCTL => {
                let old = self.gctl;
                self.gctl = apply(old);
                let want = self.gctl & 1 != 0;
                if want != self.crst_actual && !self.crst_stuck {
                    if self.cfg.crst_latency.is_zero() {
                        self.apply_crst(want);
                    } else {
                        self.crst_change_at = Some(self.now + self.cfg.crst_latency);
                    }
                }
            }
            off::WAKEEN => {
                let cur = self.wake_en | (self.state_sts << 16);
                let new = apply(cur);
                self.wake_en = new & 0xffff;
                self.state_sts = new >> 16;
            }
            off::INTCTL => self.int_ctl = apply(self.int_ctl),
            off::OLD_SSYNC => self.old_ssync = apply(self.old_ssync),
            off::SSYNC => self.ssync = apply(self.ssync),
            off::CORBLBASE => self.corb_lbase = apply(self.corb_lbase),
            off::CORBUBASE => self.corb_ubase = apply(self.corb_ubase),
            off::CORBWP => {
                let cur = (self.corb_wp & 0xff) | ((self.corb_rp & 0x80ff) << 16);
                let new = apply(cur);
                let new_wp = new & 0xff;
                let new_rp = new >> 16;
                if new_rp & 0x8000 != 0 && self.corb_rp & 0x8000 == 0 {
                    // RP reset: the hardware clears the pointer and keeps
                    // the bit set until the driver clears it
                    self.corb_rp = 0x8000;
                } else if new_rp & 0x8000 == 0 {
                    self.corb_rp &= 0xff;
                }
                if bits & 0xff != 0 {
                    self.corb_wp = new_wp;
                    self.corb_run(bus);
                }
            }
            off::CORBCTL => {
                let cur = self.corb_ctl | (self.corb_sts << 8);
                let new = apply(cur);
                self.corb_ctl = new & 0xff;
                self.corb_sts = (new >> 8) & 0xff;
                self.corb_run(bus);
            }
            off::RIRBLBASE => self.rirb_lbase = apply(self.rirb_lbase),
            off::RIRBUBASE => self.rirb_ubase = apply(self.rirb_ubase),
            off::RIRBWP => {
                let cur = (self.rirb_wp & 0xff) | ((self.rirb_cnt & 0xff) << 16);
                let new = apply(cur);
                if new & 0x8000 != 0 {
                    self.rirb_wp = 0;
                }
                self.rirb_cnt = (new >> 16) & 0xff;
            }
            off::RIRBCTL => {
                let cur = self.rirb_ctl | (self.rirb_sts << 8);
                let old_sts = self.rirb_sts;
                let new = apply(cur);
                self.rirb_ctl = new & 0xff;
                self.rirb_sts = (new >> 8) & 0xff;
                if old_sts & 1 != 0 && self.rirb_sts & 1 == 0 {
                    // "cleared ICH6_RBSTS_IRQ"
                    self.rirb_count = 0;
                    self.corb_run(bus);
                }
            }
            off::IC => self.icw = apply(self.icw),
            off::IRS => {
                self.ics = apply(self.ics);
                if self.ics & 1 != 0 {
                    self.corb_run(bus);
                }
            }
            off::DPLBASE => self.dp_lbase = apply(self.dp_lbase),
            off::DPUBASE => self.dp_ubase = apply(self.dp_ubase),
            _ => {
                if let Some((i, r)) = Self::stream_index(base)
                    && i < self.streams.len()
                {
                    let s = &mut self.streams[i];
                    match r {
                        off::SD_CTL => {
                            let old = s.ctl;
                            s.ctl = apply(old);
                            self.set_st_ctl(bus, i, old);
                        }
                        off::SD_CBL => s.cbl = apply(s.cbl),
                        off::SD_LVI => s.lvi = apply(s.lvi),
                        off::SD_FIFOSIZE => s.fmt = apply(s.fmt << 16) >> 16,
                        off::SD_BDLPL => s.bdlpl = apply(s.bdlpl),
                        off::SD_BDLPU => s.bdlpu = apply(s.bdlpu),
                        _ => {}
                    }
                }
            }
        }
    }

    /// `CRST` takes effect: entering reset cold-resets the controller,
    /// leaving it brings the codecs up (`STATESTS`).
    fn apply_crst(&mut self, up: bool) {
        self.crst_actual = up;
        self.crst_change_at = None;
        if up {
            self.state_sts |= self.present_mask();
        } else {
            self.cold_reset();
            self.gctl &= !1;
        }
    }

    fn advance(&mut self, bus: &mut Bus, now: Instant) {
        self.now = now;
        if let Some(at) = self.crst_change_at
            && now >= at
        {
            let want = self.gctl & 1 != 0;
            self.apply_crst(want);
        }
        while let Some((at, _)) = self.pending.front() {
            if *at > now {
                break;
            }
            let (_, r) = self.pending.pop_front().unwrap();
            self.deliver_response(bus, r);
        }
        if !self.unsol_storm.is_empty() && self.gctl & 0x100 != 0 {
            let storm = std::mem::take(&mut self.unsol_storm);
            for (cad, count, tag) in storm {
                for _ in 0..count {
                    let r = Response::unsolicited(cad, UnsolResponse::pin_sense(tag, true).0);
                    self.deliver_response(bus, r);
                }
            }
        }
        self.advance_streams(bus);
    }
}

impl DwordRegs for HdaModel {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        self.read_dword_inner(offset)
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        self.write_inner(cx, offset, Width::W32, u64::from(value));
    }
}

impl Device for HdaModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        // BAR0 aliases the 0x2000 register block (intel_hda_realize).
        let offset = offset & 0x1fff;
        self.read_dwords(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        let offset = offset & 0x1fff;
        if width == Width::W64 {
            self.write_inner(cx, offset, Width::W32, value & 0xffff_ffff);
            self.write_inner(cx, offset + 4, Width::W32, value >> 32);
        } else {
            self.write_inner(cx, offset, width, value);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.advance(cx, now);
        let mut next: Option<Instant> = None;
        let mut want = |t: Instant| {
            next = Some(next.map_or(t, |n| n.min(t)));
        };
        if let Some(at) = self.crst_change_at {
            want(at);
        }
        if let Some((at, _)) = self.pending.front() {
            want(*at);
        }
        // Always stay scheduled: the model's clock (WALLCLK, the DMA
        // engines) only moves when it is ticked, and a driver reads
        // WALLCLK between ticks.
        want(now + self.cfg.dma_tick);
        next
    }
    fn irq_asserted(&self) -> bool {
        let sts = self.compute_intsts();
        sts & (1 << 31) != 0 && self.int_ctl & (1 << 31) != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::Mmio;
    use sim::Sim;

    #[test]
    fn reset_and_statests() {
        let sim = Sim::new(HdaModel::new(ModelConfig::qemu_duplex()), sim::DMA_BASE);
        let m = sim.mmio();

        assert_eq!(
            m.read16(regs::GCAP.offset),
            0x4401,
            "GCAP like QEMU: 4 in, 4 out, 64-bit"
        );
        assert_eq!(m.read8(regs::VMAJ.offset), 1);
        assert_eq!(m.read32(regs::GCTL.offset) & 1, 0, "in reset at power-on");
        m.write8(regs::GCTL.offset, 1);
        assert_eq!(m.read32(regs::GCTL.offset) & 1, 1);
        assert_eq!(m.read16(regs::STATESTS.offset), 1, "codec 0 present");
        m.write16(regs::STATESTS.offset, 0xff);
        assert_eq!(m.read16(regs::STATESTS.offset), 0, "RW1C");
        // byte write to RIRBCTL must not clear RIRBSTS bits in the same dword
        sim.with_device(|d, _| d.rirb_sts = 1);
        m.write8(regs::RIRBCTL.offset, 0x03);
        assert_eq!(m.read8(regs::RIRBSTS.offset), 1);
        m.write8(regs::RIRBSTS.offset, 0x01);
        assert_eq!(m.read8(regs::RIRBSTS.offset), 0);
        // CORBRP reset dance
        m.write16(regs::CORBRP.offset, 0x8000);
        assert_eq!(m.read16(regs::CORBRP.offset), 0x8000);
        m.write16(regs::CORBRP.offset, 0);
        assert_eq!(m.read16(regs::CORBRP.offset), 0);
        // a 16-bit CORBWP write must not disturb CORBRP
        sim.with_device(|d, _| d.corb_rp = 5);
        m.write16(regs::CORBWP.offset, 7);
        assert_eq!(m.read16(regs::CORBRP.offset), 5);
        assert_eq!(m.read32(regs::INTSTS.offset), 0);
    }

    #[test]
    fn codec_answers_parameters() {
        let mut c = VirtualCodec::new(CodecDesc::qemu_duplex(0));
        let v = Verb::get_parameter(0, 0, param::VENDOR_ID).unwrap();
        assert_eq!(c.command(v.nid(), v.data(), true), Some(QEMU_DUPLEX_ID));
        let v = Verb::new(0, 3, verb::GET_CONNECT_LIST, 0).unwrap();
        assert_eq!(c.command(3, v.data(), true), Some(2));
        let v = Verb::new(
            0,
            2,
            verb::SET_AMP_GAIN_MUTE,
            AmpSet::output_stereo(true, 0x20).payload(),
        )
        .unwrap();
        assert_eq!(c.command(2, v.data(), true), Some(0));
        let g = AmpGet {
            output: true,
            left: true,
            index: 0,
        };
        let v = Verb::new(0, 2, verb::GET_AMP_GAIN_MUTE, g.payload()).unwrap();
        assert_eq!(c.command(2, v.data(), true), Some(0xa0));
        assert_eq!(c.command(9, v.data(), true), None);
        assert_eq!(c.command(9, v.data(), false), Some(0));
        let r = CodecDesc::reference(0);
        assert_eq!(r.nodes.len(), 8);
        assert_eq!(r.nodes[4].widget_type(), Some(WidgetType::Pin));
    }
}
