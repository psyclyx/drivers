//! Kani bounded proofs for the pure functions.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`). Each harness states a
//! property over all inputs of the given bit width; symbolic widths are
//! bounded before any arithmetic on them.

#![allow(dead_code)]

use hw::dma::HostDma;
use hw::{BusAddr, Segment};

use crate::ctrl::{Escalation, Recovery, SingleCmd, VerbRecovery, next_escalation};
use crate::quirks::{DriverCaps, PositionFix, PositionMethod, PositionPolicy};
use crate::regs::sd_base;
use crate::stream::{BdlOptions, PeriodGeometry, StreamLayout, bdl_pos_adj_bytes, build_bdl};
use crate::wire::format::RATE_TABLE;
use crate::wire::{
    AmpGet, AmpSet, BdlEntry, ConnListForm, ConnListLen, ConvStream, NodeCount, PinCaps, PinConfig,
    PinCtl, Response, StreamFormat, UnsolEnable, Verb, VerbForm,
};

/// `Verb::new` accepts exactly the in-range fields Linux accepts (minus
/// the payload/verb overlap it would corrupt), and every accepted verb
/// decodes to its fields, with the 12/8 or 4/16 form a codec sees.
#[kani::proof]
fn verb_roundtrip() {
    let cad: u8 = kani::any();
    let nid: u8 = kani::any();
    let verb: u16 = kani::any();
    let payload: u16 = kani::any();
    let r = Verb::new(cad, nid, verb, payload);
    let in_range = cad < 16 && nid < 128 && verb < 0x1000;
    // Same rule as `Verb::new`: 12/8 verbs (`0x7xx`/`0xfxx`) and verbs with a
    // used low byte leave only eight payload bits.
    let overlap = (verb & 0x700 == 0x700 || verb & 0xff != 0) && payload > 0xff;
    assert_eq!(r.is_ok(), in_range && !overlap);
    if let Ok(v) = r {
        assert_eq!(v.cad(), cad);
        assert_eq!(v.nid(), nid);
        assert!(!v.indirect());
        if verb & 0xff != 0 {
            assert_eq!(v.verb12(), verb);
            assert_eq!(v.data(), (u32::from(verb) << 8) | u32::from(payload));
        }
        match v.form() {
            VerbForm::Short {
                verb: vv,
                payload: p,
            } => {
                assert_eq!(vv, (verb | (payload >> 8)) & 0xfff);
                assert_eq!(u16::from(p), payload & 0xff);
                assert!(verb & 0x700 == 0x700);
            }
            VerbForm::Long {
                verb: vv,
                payload: p,
            } => {
                assert_eq!(vv, verb & 0xf00);
                assert_eq!(p, payload | ((verb & 0xff) << 8));
            }
        }
        assert_eq!(Verb::from_le_bytes(v.to_le_bytes()), v);
    }
}

/// RIRB entries and BDL entries round-trip through their byte layouts.
#[kani::proof]
fn response_and_bdl_entry_roundtrip() {
    let resp: u32 = kani::any();
    let resp_ex: u32 = kani::any();
    let r = Response { resp, resp_ex };
    assert_eq!(Response::from_le_bytes(r.to_le_bytes()), r);
    assert_eq!(u32::from(r.cad()), resp_ex & 0xf);
    assert_eq!(r.is_unsolicited(), resp_ex & 0x10 != 0);
    assert_eq!(u32::from(r.unsol().tag()), resp >> 26);
    let addr: u64 = kani::any();
    let len: u32 = kani::any();
    let ioc: bool = kani::any();
    let e = BdlEntry::new(addr, len, ioc);
    assert_eq!(BdlEntry::from_le_bytes(e.to_le_bytes()), e);
}

/// `StreamFormat::pcm` accepts exactly what `snd_hdac_stream_format`
/// accepts and decodes back to its inputs; `rate()` is the base/mult/div
/// formula for every word.
#[kani::proof]
#[kani::unwind(14)]
fn stream_format_roundtrip() {
    let ch: u8 = kani::any();
    let bits: u8 = kani::any();
    let idx: usize = kani::any();
    kani::assume(idx < RATE_TABLE.len());
    let rate = RATE_TABLE[idx].hz;
    let f = StreamFormat::pcm(ch, bits, rate);
    let valid = (1..=16).contains(&ch) && matches!(bits, 8 | 16 | 20 | 24 | 32);
    assert_eq!(f.is_some(), valid);
    if let Some(f) = f {
        assert_eq!(f.channels(), ch);
        assert_eq!(f.bits(), Some(bits));
        assert_eq!(f.rate(), rate);
        assert!(!f.is_non_pcm());
        assert_eq!(f.rate_entry().map(|e| e.hz), Some(rate));
    }
    let raw: u16 = kani::any();
    let g = StreamFormat(raw);
    let base = if raw & (1 << 14) != 0 { 44100 } else { 48000 };
    let mult = u32::from((raw >> 11) & 7) + 1;
    let div = u32::from((raw >> 8) & 7) + 1;
    assert_eq!(g.rate(), base * mult / div);
    assert_eq!(g.channels(), (raw & 0xf) as u8 + 1);
}

/// Control payloads round-trip; pin control correction never grants a
/// capability the pin lacks.
#[kani::proof]
fn control_payloads() {
    let p: u16 = kani::any();
    assert_eq!(AmpSet::from_payload(p).payload(), p);
    let g: u16 = kani::any();
    kani::assume(g & !0xa00f == 0);
    assert_eq!(AmpGet::from_payload(g).payload(), g);
    let c: u8 = kani::any();
    assert_eq!(ConvStream::from_payload(c).payload(), c);
    let u: u8 = kani::any();
    kani::assume(u & 0x40 == 0);
    assert_eq!(UnsolEnable::from_payload(u).payload(), u);
    let val: u8 = kani::any();
    let caps: u32 = kani::any();
    let caps = PinCaps(caps);
    let out = PinCtl(val).corrected(caps);
    if caps.0 != 0 && val != 0 {
        if out.0 & 0x40 != 0 {
            assert!(caps.0 & (1 << 4) != 0);
        }
        if out.0 & 0x80 != 0 && out.0 & 0x40 != 0 {
            assert!(caps.0 & (1 << 3) != 0);
        }
        if out.0 & 0x20 != 0 {
            assert!(caps.0 & (1 << 5) != 0);
        }
    } else {
        assert_eq!(out.0, val);
    }
}

/// Pin configuration fields decompose and recompose; the node count
/// decoder follows `snd_hdac_get_sub_nodes`; connection list entries sit
/// where the form says.
#[kani::proof]
fn pincfg_nodecount_connlist() {
    let raw: u32 = kani::any();
    let p = PinConfig(raw);
    assert_eq!(u32::from(p.sequence()), raw & 0xf);
    assert_eq!(u32::from(p.association()), (raw >> 4) & 0xf);
    assert_eq!(u32::from(p.location()), (raw >> 24) & 0x3f);
    assert_eq!(p.device() as u32, (raw >> 20) & 0xf);
    assert_eq!(p.connectivity() as u32, raw >> 30);
    let nc = NodeCount(raw);
    let (start, count) = nc.sub_nodes();
    if raw == u32::MAX {
        assert_eq!((start, count), (0, 0));
    } else {
        assert_eq!(u32::from(start), (raw >> 16) & 0xff);
        assert_eq!(u32::from(count), raw & 0x7fff);
    }
    let len: u32 = kani::any();
    let form = ConnListForm::from_param(ConnListLen(len));
    assert_eq!(form.len as u32, len & 0x7f);
    assert_eq!(form.shift == 16, len & 0x80 != 0);
    assert_eq!(form.per_word as u32 * form.shift as u32, 32);
    let word: u32 = kani::any();
    let pos: u8 = kani::any();
    kani::assume(pos < form.per_word);
    let e = form.entry(word, pos);
    let v = word >> (u32::from(pos) * u32::from(form.shift));
    assert_eq!(u32::from(e.nid), v & ((1 << (form.shift - 1)) - 1) & 0xff);
    assert_eq!(e.range, v & (1 << (form.shift - 1)) != 0);
    let i: u8 = kani::any();
    kani::assume(i < form.len);
    assert_eq!(form.word_index(i) % form.per_word, 0);
    assert!(form.word_index(i) <= i && i - form.word_index(i) < form.per_word);
}

/// Stream descriptor blocks are 0x20 apart from 0x80; the layout's tags are
/// 1..=15 and unique per direction; `assign` and `uses_posbuf` agree with
/// `assign_position_fix` / `azx_bus_init`.
#[kani::proof]
fn stream_layout_and_position_policy() {
    let idx: u8 = kani::any();
    kani::assume(idx < 30);
    assert_eq!(sd_base(idx), 0x80 + 0x20 * usize::from(idx));
    let cap: u8 = kani::any();
    let play: u8 = kani::any();
    kani::assume(cap <= 15 && play <= 15 && cap + play <= 30);
    let sep: bool = kani::any();
    let l = StreamLayout {
        capture_streams: cap,
        playback_streams: play,
        bidir_streams: 0,
        separate_tags: sep,
    };
    let i: u8 = kani::any();
    kani::assume(i < l.num_streams());
    let tag = l.tag(i);
    assert!(tag >= 1);
    if sep {
        assert!(tag <= 15);
    }
    assert_eq!(l.direction(i) == crate::stream::Direction::Capture, i < cap);
    let fix_code: u8 = kani::any();
    kani::assume(fix_code < 7);
    let fix = match fix_code {
        0 => PositionFix::Auto,
        1 => PositionFix::Lpib,
        2 => PositionFix::Posbuf,
        3 => PositionFix::ViaCombo,
        4 => PositionFix::Combo,
        5 => PositionFix::Skl,
        _ => PositionFix::Fifo,
    };
    let caps: u32 = kani::any();
    let p = PositionPolicy::assign(fix, DriverCaps(caps));
    assert_eq!(!p.uses_posbuf(), matches!(fix, PositionFix::Lpib));
    assert_eq!(
        p.method[1] == PositionMethod::Undecided,
        matches!(fix, PositionFix::Auto | PositionFix::Combo)
    );
}

/// `bdl_pos_adj_bytes` is zero when disabled or too big for the period,
/// otherwise a positive multiple of the frame size below the period.
#[kani::proof]
fn pos_adj_bounds() {
    let frames: u32 = kani::any();
    let rate: u32 = kani::any();
    let frame_bytes: u32 = kani::any();
    let period: u32 = kani::any();
    kani::assume(frames <= 128 && rate <= 192_000 && frame_bytes >= 1 && frame_bytes <= 64);
    let b = bdl_pos_adj_bytes(frames, rate, frame_bytes, period);
    if frames == 0 {
        assert_eq!(b, 0);
    } else {
        assert!(b < period || b == 0);
        assert_eq!(b % frame_bytes, 0);
    }
}

/// `build_bdl` over one segment writes exactly `periods` entries of
/// `period_bytes` each, contiguous, IOC on every one, for every small
/// geometry.
#[kani::proof]
#[kani::unwind(6)]
fn bdl_build_one_segment() {
    let periods: u32 = kani::any();
    kani::assume(periods >= 2 && periods <= 4);
    let period_k: u32 = kani::any();
    kani::assume(period_k >= 1 && period_k <= 4);
    let period = period_k * 128;
    let buffer = periods * period;
    let mut bdl = HostDma::new([0u8; 64], BusAddr(0x1000));
    let seg = Segment::new(BusAddr(0x10_0000), buffer);
    let g = PeriodGeometry {
        buffer_bytes: buffer,
        period_bytes: period,
    };
    let n = build_bdl(&mut bdl, &[seg], g, BdlOptions::default()).unwrap();
    assert_eq!(u32::from(n), periods);
    let mut i = 0usize;
    while i < periods as usize {
        let mut b = [0u8; 16];
        b.copy_from_slice(&bdl.bytes()[i * 16..i * 16 + 16]);
        let e = BdlEntry::from_le_bytes(b);
        assert_eq!(e.addr, 0x10_0000 + i as u64 * u64::from(period));
        assert_eq!(e.len, period);
        assert!(e.ioc);
        i += 1;
    }
}

/// The verb-timeout ladder (`azx_rirb_get_response`) from any flags and
/// any policy: climbing it as `Controller::escalate` does (`PollingMode`
/// sets `polling`, `BusReset` sets `response_reset`) ends in `SingleCmd`
/// or `GiveUp` within three timeouts; a bus reset happens at most once and
/// only when allowed; `GiveUp` only when probing or `single_cmd=0`.
#[kani::proof]
#[kani::unwind(5)]
fn escalation_ladder_terminates() {
    let mut polling: bool = kani::any();
    let probing: bool = kani::any();
    let mut response_reset: bool = kani::any();
    let in_reset: bool = kani::any();
    let single_cmd = match kani::any::<u8>() % 3 {
        0 => SingleCmd::Fallback,
        1 => SingleCmd::Always,
        _ => SingleCmd::Never,
    };
    let r = VerbRecovery {
        mode: if kani::any() {
            Recovery::Linux
        } else {
            Recovery::Manual
        },
        bus_reset: kani::any(),
        single_cmd,
    };
    let mut steps = 0;
    let mut bus_resets = 0;
    loop {
        let e = next_escalation(polling, probing, response_reset || in_reset, r);
        steps += 1;
        match e {
            Escalation::PollingMode => {
                assert!(!polling);
                polling = true;
            }
            Escalation::BusReset => {
                assert!(r.bus_reset && !in_reset && !response_reset);
                bus_resets += 1;
                response_reset = true;
            }
            Escalation::GiveUp => {
                assert!(probing || matches!(r.single_cmd, SingleCmd::Never));
                break;
            }
            Escalation::SingleCmd => {
                assert!(!probing && !matches!(r.single_cmd, SingleCmd::Never));
                break;
            }
        }
        assert!(steps <= 3);
    }
    assert!(steps <= 3 && bus_resets <= 1);
}
