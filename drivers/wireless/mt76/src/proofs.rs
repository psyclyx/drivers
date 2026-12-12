//! Kani bounded proofs for the pure functions: the descriptor packing and
//! its read-back, the MCU sequence, descriptor and event header codecs,
//! the response classifier, the chip-address remap, the firmware file
//! decoders over adversarial bytes, the download chunking and mode words,
//! the transmit reclaim arithmetic, and the escalation table.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p mt76`. Symbolic lengths are bounded with
//! `kani::assume` before they index anything, and loops carry an explicit
//! `#[kani::unwind(n)]`.

#![allow(dead_code)]

use hw::{BusAddr, Segment};

use crate::chip::{MT7915, MT7921};
use crate::ctrl::{Escalation, escalation};
use crate::error::{Error, Fault, Wait};
use crate::queue::Reclaimed;
use crate::regs::BAR_SIZE;
use crate::remap::{
    MT7915_REMAP, MT7916_REMAP, MT7921_FIXED_MAP, MT7921_REMAP, MT7925_REMAP, MT7928_REMAP, Remap,
    Route, l1_split, route, translate, translate_in, window_target,
};
use crate::wire::desc::{self, Ctrl, Desc, MAX_ADDR, MAX_LEN};
use crate::wire::fw::{
    self, PATCH_HDR_LEN, PATCH_SEC_LEN, Patch, PatchSection, Ram, RamRegion, dl_mode,
};
use crate::wire::mcu::{self, Class, Cmd, Framing, Parse, Rxd, Txd};

fn any_segment() -> Segment {
    let len: u32 = kani::any();
    let addr: u64 = kani::any();
    kani::assume(len >= 1 && len <= MAX_LEN);
    kani::assume(addr <= MAX_ADDR - u64::from(MAX_LEN));
    Segment::new(BusAddr(addr), len)
}

/// Every frame of one to four segments packs into `ceil(n / 2)`
/// descriptors that read back as the same segments, in order, with
/// exactly the last descriptor ending the frame and `DMA_DONE` clear.
#[kani::proof]
#[kani::unwind(5)]
fn tx_packing_reads_back() {
    let segs = [any_segment(), any_segment(), any_segment(), any_segment()];
    let n: usize = kani::any();
    kani::assume(n >= 1 && n <= 4);
    let f = &segs[..n];
    let d = desc::descs_for(n);
    assert!(d >= 1 && d <= 2);
    let mut k = 0;
    for i in 0..d {
        let x = Desc::from_bytes(&desc::tx_desc(f, i).to_bytes());
        assert!(!x.ctrl.is_set(Ctrl::DMA_DONE));
        assert_eq!(desc::tx_last(&x), i == d - 1);
        assert_eq!(desc::tx_buffer(&x, 0), Some(f[k]));
        k += 1;
        match desc::tx_buffer(&x, 1) {
            Some(s) => {
                assert_eq!(s, f[k]);
                k += 1;
            }
            None => assert_eq!(k, n),
        }
    }
    assert_eq!(k, n);
}

/// A receive descriptor offers exactly its buffer, and the device's
/// answer reads back as written.
#[kani::proof]
fn rx_descriptor_round_trip() {
    let s = any_segment();
    let d = desc::rx_desc(s);
    assert_eq!(desc::rx_addr(&d), s.addr);
    assert_eq!(desc::rx_done(&d).len, s.len);
    assert!(!d.ctrl.is_set(Ctrl::DMA_DONE));
    let raw: [u8; 16] = kani::any();
    let x = Desc::from_bytes(&raw);
    assert_eq!(x.to_bytes(), raw);
    let done = desc::rx_done(&x);
    assert!(done.len <= MAX_LEN);
    assert_eq!(done.more, x.ctrl.0 & (1 << 30) == 0);
}

/// The sequence is never 0 and always the counter's low nibble.
#[kani::proof]
fn sequence_never_zero() {
    let c: u32 = kani::any();
    let (n, s) = mcu::next_seq(c);
    assert!(s >= 1 && s <= 15);
    assert_eq!(u32::from(s), n & 0xf);
    let step = n.wrapping_sub(c);
    assert!(step == 1 || step == 2);
}

/// Any command descriptor decodes to what was encoded.
#[kani::proof]
fn command_descriptor_round_trip() {
    let raw: u32 = kani::any();
    let seq: u8 = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 8192);
    let mut cmd = Cmd(raw & 0x1f_ffff);
    kani::assume(!cmd.is_scatter());
    if cmd.is_uni() {
        cmd = Cmd(cmd.0 & !0xff00);
    }
    let mut b = [0u8; 64];
    let n = mcu::encode_txd(cmd, seq, len, &mut b);
    assert_eq!(n, mcu::txd_len(cmd));
    let t = Txd::decode(&b[..n]).unwrap();
    assert_eq!(t.uni, cmd.is_uni());
    assert_eq!(t.seq, seq);
    assert_eq!(usize::from(t.tx_bytes), n + len);
    assert_eq!(t.cid, u16::from(cmd.id()));
}

/// Any event header round-trips, and classification is total.
#[kani::proof]
fn event_header_round_trip() {
    let raw: [u8; mcu::RXD_LEN] = kani::any();
    let r = Rxd::decode(&raw).unwrap();
    let mut b = [0u8; mcu::RXD_LEN];
    r.encode(&mut b);
    assert_eq!(Rxd::decode(&b), Some(r));
    let c = mcu::classify(Parse::Mt7921, &r);
    if r.pkt_type != mcu::pkt_type::RX_EVENT {
        assert_eq!(c, Class::Packet);
    }
    if c == Class::Response {
        assert!(r.seq != 0 || r.eid == mcu::eid::RESPONSE_6);
    }
}

/// An answer is only ever matched to its own sequence (MT7921).
#[kani::proof]
fn answers_match_their_sequence() {
    let raw: [u8; 44] = kani::any();
    let r = Rxd::decode(&raw).unwrap();
    let seq: u8 = kani::any();
    let id: u8 = kani::any();
    let cmd = Cmd::new(id);
    if let mcu::Answer::Value(_) = mcu::answer(mcu::Parse::Mt7921, cmd, seq, &r, &raw) {
        assert_eq!(r.seq, seq);
    }
}

/// Every fixed-map translation lands inside BAR0 and inside the row's
/// window (MT7921's inclusive bound), and below 1 MiB is identity.
#[kani::proof]
#[kani::unwind(46)]
fn fixed_map_stays_in_the_bar() {
    let addr: u32 = kani::any();
    match translate(&MT7921_FIXED_MAP, addr) {
        Some(o) => {
            assert!((o as usize) < BAR_SIZE);
            if (addr as usize) < BAR_SIZE {
                assert_eq!(o, addr);
            }
        }
        None => assert!(addr as usize >= BAR_SIZE),
    }
}

/// An L1 route recomposes to its address and its window offset lies in
/// BAR0.
#[kani::proof]
#[kani::unwind(46)]
fn l1_routes_recompose() {
    let addr: u32 = kani::any();
    let (b, o) = l1_split(addr);
    assert_eq!((u32::from(b) << 16) | u32::from(o), addr);
    if let Route::Window { sel, value, at, .. } = route(&MT7921_REMAP, addr) {
        assert_eq!(sel, MT7921_REMAP.l1_sel.reg);
        assert_eq!(
            (value, at),
            (addr >> 16, MT7921_REMAP.l1_window + (addr & 0xffff))
        );
        assert!((at as usize) < BAR_SIZE);
    }
}

/// Chunks of the PCIe scatter size (`max_len` 4096) tile a download of
/// up to 16 MiB exactly. (A symbolic `max` makes the division intractable
/// for the solver; `wire::fw`'s proptest covers every `max`.)
#[kani::proof]
fn chunks_tile() {
    let len: usize = kani::any();
    let k: usize = kani::any();
    let max = fw::SCATTER_CHUNK;
    kani::assume(len <= 1 << 24 && k <= 1 << 12);
    match fw::chunk(len, max, k) {
        Some((off, n)) => {
            assert_eq!(off, k * max);
            assert!(n >= 1 && n <= max && off + n <= len);
            assert!(k < fw::chunks(len, max));
            if off + n < len {
                assert_eq!(fw::chunk(len, max, k + 1).map(|c| c.0), Some(off + n));
            }
        }
        None => assert!(k >= fw::chunks(len, max)),
    }
}

/// Every download mode asks for an answer and sets only `DL_MODE_*` bits.
#[kani::proof]
fn download_modes() {
    let info: u32 = kani::any();
    let fs: u8 = kani::any();
    let c: bool = kani::any();
    let wa: bool = kani::any();
    let known = dl_mode::ENCRYPT
        | dl_mode::KEY_IDX
        | dl_mode::RESET_SEC_IV
        | dl_mode::WORKING_PDA_CR4
        | dl_mode::ENCRY_MODE_SEL
        | dl_mode::NEED_RSP;
    let p = fw::patch_data_mode(c, info).mode;
    assert!(p & dl_mode::NEED_RSP != 0 && p & !known == 0);
    let r = fw::ram_dl_mode(c, fs, wa);
    assert!(r & dl_mode::NEED_RSP != 0 && r & !known == 0);
    assert_eq!(r & dl_mode::WORKING_PDA_CR4 != 0, wa);
}

/// Section and region records round-trip.
#[kani::proof]
fn file_records_round_trip() {
    let s = PatchSection {
        ty: kani::any(),
        offs: kani::any(),
        size: kani::any(),
        addr: kani::any(),
        len: kani::any(),
        sec_key_idx: kani::any(),
        align_len: kani::any(),
    };
    assert_eq!(PatchSection::decode(&s.encode()), s);
    let r = RamRegion {
        decomp_crc: kani::any(),
        decomp_len: kani::any(),
        decomp_blk_sz: kani::any(),
        addr: kani::any(),
        len: kani::any(),
        feature_set: kani::any(),
        ty: kani::any(),
    };
    assert_eq!(RamRegion::decode(&r.encode()), r);
}

/// Any 168-byte file: the patch parser never reads outside it, and every
/// download it plans lies inside it.
#[kani::proof]
#[kani::unwind(3)]
fn patch_parser_stays_in_bounds() {
    let f: [u8; PATCH_HDR_LEN + PATCH_SEC_LEN + 8] = kani::any();
    let c: bool = kani::any();
    if let Ok(p) = Patch::parse(&f, c) {
        assert!(p.header.n_region <= 1);
        if p.header.n_region == 1 {
            let d = p.section(0).unwrap();
            assert!(d.data.start <= d.data.end && d.data.end <= f.len());
        }
    }
}

/// Any 232-byte file (room for a two-section table): the CBMCU patch
/// parser never reads outside it, and the signature image and the other
/// section it plans lie inside it.
#[kani::proof]
#[kani::unwind(3)]
fn cb_patch_parser_stays_in_bounds() {
    use crate::wire::cbpatch::{CB_HDR_LEN, CB_SEC_LEN, CbPatch};
    let f: [u8; CB_HDR_LEN + 2 * CB_SEC_LEN + 8] = kani::any();
    if let Ok(p) = CbPatch::parse(&f) {
        assert!(p.sec_num == 2);
        assert!(p.cert().start <= p.cert().end && p.cert().end <= f.len());
        let s = p.section(1);
        assert!(s.start <= s.end && s.end <= f.len());
    }
}

/// Any 100-byte file: the RAM parser never reads outside it, and its
/// one possible region's bytes lie before the region table.
#[kani::proof]
#[kani::unwind(3)]
fn ram_parser_stays_in_bounds() {
    let f: [u8; 100] = kani::any();
    let c: bool = kani::any();
    let wa: bool = kani::any();
    if let Ok(r) = Ram::parse(&f, c, wa) {
        assert!(r.trailer.n_region <= 1);
        if r.trailer.n_region == 1 {
            let reg = r.region(0);
            assert!(reg.len as usize <= f.len() - fw::RAM_TRAILER_LEN - fw::RAM_REGION_LEN);
        }
        let (option, _) = r.start();
        assert_eq!(option & fw::start::WORKING_PDA_CR4 != 0, wa);
    }
}

/// `covers` is membership in the released arc `from..from+count`.
#[kani::proof]
fn reclaimed_covers_the_released_arc() {
    let size: u32 = kani::any();
    let from: u32 = kani::any();
    let count: u32 = kani::any();
    let slot: u32 = kani::any();
    kani::assume(size >= 2 && size <= 4096 && from < size && count < size && slot < size);
    let r = Reclaimed::for_proof(from, count, size);
    let d = (slot + size - from) % size;
    assert_eq!(r.covers(hw::Slot(slot)), d < count);
}

/// The escalation table: a vanished device or a bad argument never asks
/// for a reset; a lost response does (a full restart on MT7915).
#[kani::proof]
fn escalation_table() {
    let t = Error::Timeout {
        waiting_for: Wait::Response(Cmd::FW_START_REQ),
        timeout: hw::Timeout::new(core::time::Duration::from_millis(1)),
    };
    assert_eq!(escalation(&Error::Gone, &MT7921), Escalation::None);
    assert_eq!(escalation(&t, &MT7921), Escalation::Reset);
    assert_eq!(escalation(&t, &MT7915), Escalation::FullRestart);
    let v: u32 = kani::any();
    assert_eq!(
        escalation(&Fault::Ser { mcu_cmd: v }.into(), &MT7915),
        Escalation::Ser { mcu_cmd: v }
    );
}

/// Every route under `r` lands inside its BAR, programs only its
/// selector's field, and the chip decodes the selector it programs back
/// to the address (after the L1 alias, MT7915's `CONN_INFRA`).
fn routes_land_and_decode(r: &Remap, addr: u32) {
    match route(r, addr) {
        Route::Bar(o) => {
            assert!(o < r.bar);
            if addr < r.direct {
                assert_eq!(o, addr);
            }
        }
        Route::Window {
            sel,
            mask,
            value,
            then,
            at,
        } => {
            assert!(at < r.bar && sel < r.bar);
            assert_eq!(value & !mask, 0);
            // MT7925: an L1 access to 0x18500000 itself reads as the L2
            // path (Linux's ambiguity too).
            kani::assume(!(r.restore && then.is_none() && addr >> 16 == 0x1850));
            let (l1, l2) = if sel == r.l1_sel.reg {
                (value, 0)
            } else {
                (0, value)
            };
            let l2_addr = match then {
                Some((_, a)) => a,
                None => 0,
            };
            let mut want = addr;
            let mut i = 0;
            while i < r.l1.len() {
                let x = r.l1[i];
                if addr >= x.lo && addr <= x.last {
                    want = x.rebase.wrapping_add(addr - x.lo);
                    break;
                }
                i += 1;
            }
            assert_eq!(window_target(r, at, l1, l2, l2_addr), Some(want));
        }
        Route::Unmapped => assert!(matches!(r.l2, crate::remap::L2::None)),
    }
}

/// MT7928: an answer is taken out of sequence only for the CBMCU patch's
/// semaphore and finish commands.
#[kani::proof]
fn mt7928_answers_match_their_sequence() {
    let raw: [u8; 52] = kani::any();
    let seq: u8 = kani::any();
    let cmd = Cmd(kani::any());
    let r = Rxd::decode_for(Framing::Connac3, &raw).unwrap();
    if let mcu::Answer::Value(_) = mcu::answer(Parse::Mt7928, cmd, seq, &r, &raw) {
        assert!(
            r.seq == seq || cmd == Cmd::CB_PATCH_SEM_CONTROL || cmd == Cmd::CB_PATCH_FINISH_REQ
        );
    }
}

/// MT7915: every route lands in the 1 MiB BAR and decodes back.
#[kani::proof]
#[kani::unwind(44)]
fn mt7915_routes_land_and_decode() {
    routes_land_and_decode(&MT7915_REMAP, kani::any());
}

/// MT7916: the same, with its 64 KiB L2 window.
#[kani::proof]
#[kani::unwind(46)]
fn mt7916_routes_land_and_decode() {
    routes_land_and_decode(&MT7916_REMAP, kani::any());
}

/// MT7925: the same in the 2 MiB BAR, with the L2 path through the L1
/// window.
#[kani::proof]
#[kani::unwind(53)]
fn mt7925_routes_land_and_decode() {
    routes_land_and_decode(&MT7925_REMAP, kani::any());
}

/// MT7928: its own 79-row fixed map under MT7925's windows: every route
/// lands in the 2 MiB BAR and decodes back.
#[kani::proof]
#[kani::unwind(80)]
fn mt7928_routes_land_and_decode() {
    routes_land_and_decode(&MT7928_REMAP, kani::any());
}

/// MT7928's fixed map never translates past the 2 MiB BAR.
#[kani::proof]
#[kani::unwind(80)]
fn mt7928_fixed_map_stays_in_the_bar() {
    let addr: u32 = kani::any();
    let r = &MT7928_REMAP;
    if let Some(o) = translate_in(&r.fixed, r.direct, r.bar, addr) {
        assert!(o < r.bar);
    }
}

/// MT7921: the route decodes back too (the window model the chip uses).
#[kani::proof]
#[kani::unwind(46)]
fn mt7921_routes_land_and_decode() {
    routes_land_and_decode(&MT7921_REMAP, kani::any());
}

/// MT7925's fixed map: the inclusive bound never translates past the
/// 2 MiB BAR (its 2 MiB "remap" row would).
#[kani::proof]
#[kani::unwind(53)]
fn mt7925_fixed_map_stays_in_the_bar() {
    let addr: u32 = kani::any();
    let r = &MT7925_REMAP;
    if let Some(o) = translate_in(&r.fixed, r.direct, r.bar, addr) {
        assert!(o < r.bar);
    }
}

/// Any connac3 event header round-trips, and connac3 classification
/// follows only the `UNSOLICITED` option.
#[kani::proof]
fn connac3_event_header_round_trip() {
    let raw: [u8; mcu::RXD3_LEN] = kani::any();
    let r = Rxd::decode_for(Framing::Connac3, &raw).unwrap();
    let mut b = [0u8; mcu::RXD3_LEN];
    r.encode_for(Framing::Connac3, &mut b);
    assert_eq!(Rxd::decode_for(Framing::Connac3, &b), Some(r));
    let c = mcu::classify(Parse::Mt7925, &r);
    if r.pkt_type != mcu::pkt_type::RX_EVENT || r.pkt_flag == 1 {
        assert_eq!(c, Class::Packet);
    } else if r.option & mcu::MCU_UNI_CMD_UNSOLICITED_EVENT == 0 {
        assert_eq!(c, Class::Response);
    } else {
        assert!(c == Class::Unsolicited || c == Class::Coredump);
    }
}

/// Any connac3 command descriptor decodes to what was encoded, never
/// carries `MT_TXD1_LONG_FORMAT`, and a unified command asks an ACK
/// unless it is `HIF_CTRL` or `CHIP_CONFIG`.
#[kani::proof]
fn connac3_command_descriptor_round_trip() {
    let raw: u32 = kani::any();
    let seq: u8 = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 8192);
    let mut cmd = Cmd(raw & 0x1f_ffff);
    kani::assume(!cmd.is_scatter());
    if cmd.is_uni() {
        cmd = Cmd(cmd.0 & !0xff00);
    }
    let mut b = [0u8; 64];
    let n = mcu::encode_txd_for(Framing::Connac3, cmd, seq, len, &mut b);
    let t = Txd::decode(&b[..n]).unwrap();
    assert!(!t.long_format);
    assert_eq!(
        (t.uni, t.seq, t.cid),
        (cmd.is_uni(), seq, u16::from(cmd.id()))
    );
    assert_eq!(usize::from(t.tx_bytes), n + len);
    if t.uni {
        let quiet = cmd.0 == Cmd::UNI_HIF_CTRL.0 || cmd.0 == Cmd::UNI_CHIP_CONFIG.0;
        assert_eq!(t.option & mcu::MCU_CMD_ACK == 0, quiet);
    }
}

/// MT7915: an answer matches only its own sequence, except the WA's
/// transmit statistics; answers are matched on either generation of
/// header without reading out of bounds.
#[kani::proof]
fn mt7915_and_mt7925_answers_match_their_sequence() {
    let raw: [u8; 52] = kani::any();
    let seq: u8 = kani::any();
    let id: u8 = kani::any();
    let r = Rxd::decode(&raw).unwrap();
    if let mcu::Answer::Value(_) = mcu::answer(Parse::Mt7915, Cmd::new(id), seq, &r, &raw) {
        assert!(
            r.seq == seq
                || (r.eid == mcu::MCU_CMD_EXT_CID && r.ext_eid == mcu::ext_eid::WA_TX_STAT)
        );
    }
    let r3 = Rxd::decode_for(Framing::Connac3, &raw).unwrap();
    if let mcu::Answer::Value(_) = mcu::answer(Parse::Mt7925, Cmd::uni(id), seq, &r3, &raw) {
        assert_eq!(r3.seq, seq);
    }
}
