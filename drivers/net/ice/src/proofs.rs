//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p ice`. Each harness states a property over every
//! input of the given width (widths bounded with `kani::assume` before any
//! arithmetic); the proptests beside the code sample the same properties.

use crate::cq::Geometry;
use crate::irq::{Irq, classify};
use crate::regs::Oicr;
use crate::rx::{MAX_BUFFER_LEN, dbuf};
use crate::wire::aq::{self, ApiCheck, AqFlags, AqRc, Desc, ResGrant, api_check, res, res_grant};
use crate::wire::caps::{logical_pf_id, num_per_func};
use crate::wire::ctx::{
    self, RLAN_FIELDS, RxqCtx, TLAN_FIELDS, TxqCtx, field_max, get, put, table_is_disjoint,
};
use crate::wire::ddp::{self, buf_valid, section};
use crate::wire::desc::{
    MAX_DATA_PER_TXD, Tso, TxCmd, TxCtx, TxData, TxOffsets, chunks, first_chunk,
};
use crate::wire::link::Speed;
use crate::wire::nvm;
use crate::wire::sched::{
    DefaultTopology, Elem, MAX_LAYERS, Node, elem_type, qgrp_layer, vsi_child_nodes, vsi_layer,
};
use crate::wire::vsi::{VsiProps, order_base_2};
use crate::wire::{phy, rss, vlan};

// ---------------------------------------------------------------------------
// Packed contexts
// ---------------------------------------------------------------------------

/// `get` inverts `put`, and `put` leaves every other bit of the buffer
/// alone: for every field position and width in an 8-byte buffer.
#[kani::proof]
#[kani::unwind(10)]
fn put_get_roundtrip_and_isolation() {
    let mut b: [u8; 8] = kani::any();
    let before = b;
    let lsb: u32 = kani::any();
    let width: u32 = kani::any();
    kani::assume(width >= 1 && width <= 32 && lsb < 64 && lsb + width <= 64);
    let v: u64 = kani::any();
    put(&mut b, lsb, width, v);
    assert!(get(&b, lsb, width) == v & field_max(width));
    let n: u32 = kani::any();
    kani::assume(n < 64 && (n < lsb || n >= lsb + width));
    let byte = (n / 8) as usize;
    let bit = n % 8;
    assert!((b[byte] >> bit) & 1 == (before[byte] >> bit) & 1);
}

/// Linux's two context tables are disjoint and fit their buffers.
#[kani::proof]
#[kani::unwind(30)]
fn context_tables_are_disjoint() {
    assert!(table_is_disjoint(&RLAN_FIELDS, ctx::RXQ_CTX_SIZE));
    assert!(table_is_disjoint(&TLAN_FIELDS, ctx::TXQ_CTX_SIZE));
}

/// The Rx queue context round-trips through its 32 bytes for every value
/// of the fields the driver sets.
#[kani::proof]
#[kani::unwind(30)]
fn rxq_ctx_roundtrips() {
    let base: u64 = kani::any();
    let qlen: u16 = kani::any();
    let dbuf: u8 = kani::any();
    let rxmax: u16 = kani::any();
    let thresh: u8 = kani::any();
    let bit: u8 = kani::any();
    kani::assume(
        base < (1 << 57)
            && qlen < (1 << 13)
            && dbuf < 128
            && rxmax < (1 << 14)
            && thresh < 8
            && bit < 2,
    );
    let c = RxqCtx {
        base,
        qlen,
        dbuf,
        dsize: bit,
        crcstrip: 1 - bit,
        l2tsel: bit,
        rxmax,
        lrxqthresh: thresh,
        prefena: 1,
        ..RxqCtx::default()
    };
    assert!(c.fits());
    assert!(RxqCtx::unpack(&c.pack()) == c);
}

/// The Tx queue context round-trips through its 22 bytes.
#[kani::proof]
#[kani::unwind(30)]
fn txq_ctx_roundtrips() {
    let base: u64 = kani::any();
    let qlen: u16 = kani::any();
    let vsi: u16 = kani::any();
    let qnum: u16 = kani::any();
    let port: u8 = kani::any();
    let pf: u8 = kani::any();
    kani::assume(
        base < (1 << 57) && qlen < (1 << 13) && vsi < 1024 && qnum < 2048 && port < 8 && pf < 8,
    );
    let c = TxqCtx {
        base,
        port_num: port,
        pf_num: pf,
        vmvf_type: ctx::VMVF_TYPE_PF,
        src_vsi: vsi,
        tsyn_ena: 1,
        qlen,
        tso_ena: 1,
        tso_qnum: qnum,
        legacy_int: 1,
        ..TxqCtx::default()
    };
    assert!(TxqCtx::unpack(&c.pack()) == c);
}

// ---------------------------------------------------------------------------
// The admin queue descriptor
// ---------------------------------------------------------------------------

/// Every descriptor round-trips through its 32 bytes.
#[kani::proof]
fn desc_roundtrips() {
    let d = Desc {
        flags: AqFlags(kani::any()),
        opcode: kani::any(),
        datalen: kani::any(),
        retval: kani::any(),
        cookie_high: kani::any(),
        cookie_low: kani::any(),
        params: kani::any(),
    };
    assert!(Desc::decode(&d.encode()) == d);
}

/// A buffer address and length set with `with_buffer` read back, with
/// `LB` exactly above 512 bytes.
#[kani::proof]
fn buffer_descriptors_carry_address_and_size() {
    let addr: u64 = kani::any();
    let len: u16 = kani::any();
    let d = Desc::direct(aq::opc::ADD_VSI).with_buffer(addr, len);
    assert!(d.addr() == addr && d.datalen == len);
    assert!(d.flags.is_set(AqFlags::BUF));
    assert!(d.flags.is_set(AqFlags::LB) == (len as usize > aq::LG_BUF));
    assert!(d.flags.is_set(AqFlags::SI));
}

/// Return codes: the firmware's high byte is ignored, and every code
/// round-trips.
#[kani::proof]
fn return_codes_roundtrip() {
    let r: u16 = kani::any();
    let rc = AqRc::from_retval(r);
    assert!(rc.code() == r as u8);
    assert!((rc == AqRc::Ok) == (r & 0xff == 0));
}

/// `ice_aq_ver_check()`: only a newer major refuses; within two minors of
/// the expectation is expected.
#[kani::proof]
fn api_check_refuses_only_newer_majors() {
    let (maj, min, emaj, emin): (u8, u8, u8, u8) =
        (kani::any(), kani::any(), kani::any(), kani::any());
    let v = api_check(maj, min, emaj, emin);
    assert!((v == ApiCheck::NewerMajor) == (maj > emaj));
    if maj == emaj && (min as i32 - emin as i32).abs() <= 2 {
        assert!(v == ApiCheck::Expected);
    }
}

/// The global configuration lock answers in its status field; other
/// resources in the return code.
#[kani::proof]
fn resource_grants_follow_ice_aq_req_res() {
    let d = Desc {
        retval: kani::any(),
        params: kani::any(),
        ..Desc::direct(aq::opc::REQ_RES)
    };
    let id: u16 = kani::any();
    let g = res_grant(id, &d);
    if id == res::GLBL_LOCK {
        assert!(matches!(g, ResGrant::Granted { .. }) == (d.p16(12) == res::GLBL_SUCCESS));
        assert!(matches!(g, ResGrant::AlreadyDone) == (d.p16(12) == res::GLBL_DONE));
        assert!(!matches!(g, ResGrant::Refused(_)));
    } else {
        assert!(matches!(g, ResGrant::Granted { .. }) == (d.rc() == AqRc::Ok));
        assert!(matches!(g, ResGrant::Busy { .. }) == (d.rc() == AqRc::Ebusy));
    }
}

/// A valid control queue geometry fits the registers and its byte counts
/// do not overflow.
#[kani::proof]
fn valid_geometries_fit() {
    let g = Geometry {
        sq_len: kani::any(),
        rq_len: kani::any(),
        sq_buf: kani::any(),
        rq_buf: kani::any(),
    };
    if g.is_valid() {
        assert!(g.sq_len <= 1023 && g.rq_len <= 1023);
        assert!(g.sq_bytes() <= 1023 * 32 + 4096);
        assert!(g.rq_bytes() <= 1023 * (32 + 4096));
    }
}

// ---------------------------------------------------------------------------
// The package
// ---------------------------------------------------------------------------

/// A section `section()` accepts lies inside its buffer, past the header.
#[kani::proof]
#[kani::unwind(4)]
fn sections_stay_in_their_buffer() {
    let b: [u8; 48] = kani::any();
    let i: u16 = kani::any();
    if let Some((_, off, size)) = section(&b, i) {
        assert!(off >= 12 && size >= 1);
        assert!(off + size <= b.len());
        assert!(buf_valid(&b));
    }
}

/// Parsing any short blob never panics; whatever parses names segments
/// inside it.
#[kani::proof]
#[kani::unwind(4)]
fn package_parse_is_total() {
    let mut b: [u8; 64] = kani::any();
    b[0..4].copy_from_slice(&[1, 0, 0, 0]);
    let n: u32 = kani::any();
    kani::assume(n <= 2);
    b[4..8].copy_from_slice(&n.to_le_bytes());
    if let Ok(p) = ddp::Package::parse(&b) {
        assert!(p.segment_count() >= 1);
        let s = p.segment(0).unwrap();
        assert!(s.bytes.len() >= ddp::SEG_HDR_SIZE && s.bytes.len() <= b.len());
    }
}

/// `ice_chk_pkg_version()` accepts exactly the supported major.minor.
#[kani::proof]
fn package_versions() {
    let v = ddp::PkgVer::new(kani::any(), kani::any(), kani::any(), kani::any());
    let ok = ddp::check_version(v).is_ok();
    assert!(ok == (v.major == ddp::SUPPORTED.major && v.minor == ddp::SUPPORTED.minor));
}

// ---------------------------------------------------------------------------
// The scheduler
// ---------------------------------------------------------------------------

/// The VSI layer lies between the entry point and the queue-group layer
/// for the trees Linux builds on (5 and 9 layers).
#[kani::proof]
fn layers_are_ordered() {
    let layers: u16 = kani::any();
    let entry: u8 = kani::any();
    kani::assume((layers == 9 || layers == 5) && entry >= 1 && entry <= 3);
    let q = qgrp_layer(layers).unwrap();
    let v = vsi_layer(layers, entry);
    assert!(q as u16 == layers - 2);
    assert!(v <= q && v >= entry);
}

/// Every layer between the VSI and queue-group layers gets at least one
/// node and enough to hold the layer below.
#[kani::proof]
#[kani::unwind(10)]
fn child_nodes_hold_their_queues() {
    let qs: u16 = kani::any();
    let m6: u16 = kani::any();
    let m7: u16 = kani::any();
    kani::assume(qs >= 1 && qs <= 2048 && m6 >= 1 && m6 <= 64 && m7 >= 1 && m7 <= 64);
    let mut max = [8u16; MAX_LAYERS];
    max[6] = m6;
    max[7] = m7;
    let n = vsi_child_nodes(qs, &max, 7, 5);
    assert!(n[7] >= 1 && n[6] >= 1 && n[5] == 0);
    assert!(n[7] as u32 * m7 as u32 >= qs as u32);
    assert!(n[6] as u32 * m6 as u32 >= n[7] as u32);
}

/// The default-node removal never deletes the root or a TC, deletes the
/// leaf first if there is one, and deletes at most one node per layer.
#[kani::proof]
#[kani::unwind(11)]
fn removals_spare_root_and_tc() {
    let len: usize = kani::any();
    kani::assume(len >= 1 && len <= MAX_LAYERS);
    let mut t = DefaultTopology {
        branches: 1,
        len,
        sw_entry_layer: kani::any(),
        ..DefaultTopology::default()
    };
    for j in 0..MAX_LAYERS {
        let ty: u8 = kani::any();
        kani::assume(ty <= elem_type::SE_PADDED);
        t.nodes[j] = Node {
            parent_teid: j as u32,
            node_teid: j as u32 + 1,
            data: Elem {
                elem_type: ty,
                ..Elem::default()
            },
        };
    }
    let (r, k) = t.removals();
    assert!(k <= len);
    for (_, teid) in r.iter().take(k) {
        let n = t.nodes[*teid as usize - 1];
        assert!(n.data.elem_type != elem_type::ROOT_PORT && n.data.elem_type != elem_type::TC);
    }
    if len > 1 && t.nodes[len - 1].data.elem_type == elem_type::LEAF {
        assert!(k >= 1 && r[0].1 == len as u32);
    }
}

// ---------------------------------------------------------------------------
// LAN descriptors, queues, capabilities
// ---------------------------------------------------------------------------

/// A data descriptor round-trips through its 16 bytes.
#[kani::proof]
fn tx_data_roundtrips() {
    let off = TxOffsets {
        maclen: kani::any(),
        iplen: kani::any(),
        l4len: kani::any(),
    };
    kani::assume(off.maclen < 128 && off.iplen < 128 && off.l4len < 16);
    let size: u16 = kani::any();
    let cmd: u16 = kani::any();
    kani::assume(size < (1 << 14) && cmd < (1 << 12));
    let d = TxData {
        addr: kani::any(),
        cmd: TxCmd(cmd),
        offsets: off,
        size,
        l2tag1: kani::any(),
    };
    assert!(TxData::decode(&d.encode()) == d);
    assert!(d.qw1() & 0xF == 0);
}

/// `ice_tx_map()`'s first chunk never exceeds the descriptor limit, and a
/// segment that fits takes one descriptor.
/// (Lengths bounded to 64 KiB so `chunks()`'s loop runs at most six
/// times; `wire::desc`'s proptest covers segments to 200 KB.)
#[kani::proof]
#[kani::unwind(8)]
fn tx_chunks_respect_the_limit() {
    let addr: u64 = kani::any();
    let len: u32 = kani::any();
    let first: bool = kani::any();
    kani::assume(len >= 1 && len <= 64 * 1024);
    let c = first_chunk(addr, len, first);
    assert!(c >= 1 && c <= MAX_DATA_PER_TXD && c <= len.max(1));
    if len <= MAX_DATA_PER_TXD {
        assert!(chunks(addr, len) == 1);
    }
}

/// The header offsets encode exactly the lengths their units express.
#[kani::proof]
fn tx_offsets_encode_lengths() {
    let (l2, l3, l4): (u16, u16, u16) = (kani::any(), kani::any(), kani::any());
    if let Some(o) = TxOffsets::from_bytes(l2, l3, l4) {
        assert!(o.maclen as u16 * 2 == l2 && o.iplen as u16 * 4 == l3 && o.l4len as u16 * 4 == l4);
        assert!(TxOffsets::from_bits(o.bits()) == o);
    }
}

/// `dbuf` is the buffer length in 128-byte units, 1..=127.
#[kani::proof]
fn rx_dbuf_is_exact() {
    let len: u32 = kani::any();
    match dbuf(len) {
        Some(d) => assert!(d >= 1 && d <= 127 && (d as u32) << 7 == len && len <= MAX_BUFFER_LEN),
        None => assert!(len == 0 || len % 128 != 0 || len > MAX_BUFFER_LEN),
    }
}

/// Speeds round-trip through their bit; only the lowest of several bits counts.
#[kani::proof]
fn speeds_roundtrip() {
    let bits: u16 = kani::any();
    if let Some(s) = Speed::from_bits(bits) {
        assert!(bits & s.bit() != 0);
        assert!(bits & (s.bit() - 1) == 0);
        assert!(Speed::from_bits(s.bit()) == Some(s));
    } else {
        assert!(bits & 0x0FFF == 0);
    }
}

/// `order_base_2` is the ceiling logarithm for every `u16`.
#[kani::proof]
fn order_base_2_is_ceil_log2() {
    let x: u16 = kani::any();
    let n = order_base_2(x);
    if x > 1 {
        assert!(1u32 << n >= x as u32 && 1u32 << (n - 1) < x as u32);
    } else {
        assert!(n == 0);
    }
}

/// The PF index among valid functions never exceeds the functions below
/// it; the VSI share is the pool divided among them.
#[kani::proof]
fn function_arithmetic() {
    let bm: u32 = kani::any();
    let pf: u8 = kani::any();
    kani::assume(pf < 8);
    assert!(logical_pf_id(bm, pf) <= pf);
    let share = num_per_func(bm, 768);
    let f = (bm & 0xff).count_ones();
    assert!(if f == 0 { share == 0 } else { share * f <= 768 });
}

/// Shadow RAM reads never cross a 4 KiB sector and carry their offset.
#[kani::proof]
fn nvm_reads_stay_in_a_sector() {
    let off: u32 = kani::any();
    let left: u32 = kani::any();
    kani::assume(off <= nvm::MAX_OFFSET && left >= 1);
    let c = nvm::chunk(off, left);
    assert!(c >= 1 && c <= left && off / 4096 == (off + c - 1) / 4096);
    let d = nvm::read(off, c as u16, true).unwrap();
    assert!(nvm::read_args(&d).0 == off);
}

/// `ice_misc_intr()`: a PF reset is requested only for a PCI exception or
/// ECC error that nothing else handled.
#[kani::proof]
fn misc_classification() {
    let irq = Irq {
        oicr: Oicr(kani::any()),
        enabled: Oicr(kani::any()),
        reset: None,
        gone: false,
    };
    let e = classify(&irq);
    assert!(e.control_queues);
    let crit = Oicr::PCI_EXCEPTION.mask() | Oicr::ECC_ERR.mask();
    assert!(e.pf_reset_needed == (irq.oicr.0 & irq.enabled.0 & crit != 0));
    assert!(e.mdd == irq.oicr.is_set(Oicr::MAL_DETECT));
}

// ---------------------------------------------------------------------------
// Double VLAN mode, RSS, PHY configuration
// ---------------------------------------------------------------------------

/// `ice_gen_key_word()`: overlapping don't-care and never-match masks are
/// refused; otherwise every bit gets its two-bit TCAM encoding.
#[kani::proof]
#[kani::unwind(9)]
fn key_words_encode_each_bit() {
    let val: u8 = kani::any();
    let dc: u8 = kani::any();
    let nm: u8 = kani::any();
    let r = vlan::gen_key_word(val, dc, nm);
    if dc & nm != 0 {
        assert!(r.is_none());
        return;
    }
    let (k, inv) = r.unwrap();
    let i: u32 = kani::any();
    kani::assume(i < 8);
    let (kb, ib) = ((k >> i) & 1, (inv >> i) & 1);
    if (dc >> i) & 1 == 1 {
        assert!(kb == 1 && ib == 1);
    } else if (nm >> i) & 1 == 1 {
        assert!(kb == 0 && ib == 0);
    } else {
        // a 1 matches with (0, 1), a 0 with (1, 0)
        assert!(kb != (val >> i) & 1 && ib == (val >> i) & 1);
    }
}

/// `ice_upd_dvm_boost_entry()`'s buffer: a valid buffer with exactly the
/// Rx and Tx boost sections, each holding the entry with only its key's
/// first byte pair rewritten.
#[kani::proof]
#[kani::unwind(10)]
fn boost_updates_are_two_valid_sections() {
    let entry: [u8; vlan::BOOST_ENTRY_SIZE] = kani::any();
    let enable: bool = kani::any();
    let b = vlan::boost_update(&entry, enable).unwrap();
    assert!(buf_valid(&b));
    let (t0, o0, s0) = section(&b, 0).unwrap();
    let (t1, o1, s1) = section(&b, 1).unwrap();
    assert!(t0 == vlan::SID_RXPARSER_BOOST_TCAM && t1 == vlan::SID_TXPARSER_BOOST_TCAM);
    assert!(s0 == vlan::BOOST_SECTION_SIZE && s1 == s0 && o0 % 4 == 0 && o1 % 4 == 0);
    let j: usize = kani::any();
    kani::assume(j < vlan::BOOST_ENTRY_SIZE);
    let k = vlan::BOOST_KEY_OFFSET;
    let got = b[o1 + 4 + j];
    assert!(got == b[o0 + 4 + j]);
    if j != k && j != k + vlan::BOOST_KEY_SIZE / 2 {
        assert!(got == entry[j]);
    }
}

/// `ice_update_recipe_lkup_idx()` changes one lookup (and its mask when
/// asked) and nothing else.
#[kani::proof]
fn recipe_updates_touch_one_lookup() {
    let elem: [u8; vlan::RECIPE_ELEM_SIZE] = kani::any();
    let u = vlan::RecipeUpdate {
        rid: kani::any(),
        fv_idx: kani::any(),
        ignore_valid: kani::any(),
        mask: kani::any(),
        mask_valid: kani::any(),
        lkup_idx: kani::any(),
    };
    let r = vlan::update_recipe(&elem, &u);
    if u.lkup_idx >= 5 {
        assert!(r.is_none());
        return;
    }
    let e = r.unwrap();
    let (l, m) = vlan::recipe_lookup(&e, usize::from(u.lkup_idx));
    assert!(
        l & 0x7F == u.fv_idx & 0x7F
            && (l & vlan::RECIPE_LKUP_IGNORE != 0) == (u.ignore_valid || u.fv_idx & 0x80 != 0)
    );
    assert!(!u.mask_valid || m == u.mask);
    let i: usize = kani::any();
    kani::assume(i < vlan::RECIPE_ELEM_SIZE);
    let li = vlan::RECIPE_CONTENT + 1 + usize::from(u.lkup_idx);
    let mi = vlan::RECIPE_CONTENT + 6 + 2 * usize::from(u.lkup_idx);
    if i != li && !(u.mask_valid && (i == mi || i == mi + 1)) {
        assert!(e[i] == elem[i]);
    }
}

/// Set VLAN Mode parameters round-trip; Linux's DVM and SVM sets pass
/// `ice_aq_set_vlan_mode()`'s checks.
#[kani::proof]
fn vlan_mode_params_roundtrip() {
    let p = vlan::VlanModeParams {
        prio_tagging: kani::any(),
        rdma_packet: kani::any(),
        mng_vlan_prot_id: kani::any(),
    };
    assert!(vlan::VlanModeParams::read(&p.encode()[..]) == p);
    assert!(vlan::VlanModeParams::DVM.is_valid() && vlan::VlanModeParams::SVM.is_valid());
}

/// The PF VSI context round-trips in single and double VLAN mode, and
/// only DVM sets the outer tag flags.
#[kani::proof]
fn vsi_context_roundtrips() {
    let p = VsiProps::pf(kani::any(), kani::any(), kani::any(), kani::any());
    assert!(VsiProps::read(&p.encode()[..]) == p);
    let s = VsiProps::pf(kani::any(), kani::any(), kani::any(), false);
    assert!(s.outer_vlan_flags == 0);
}

/// A context descriptor round-trips: TSO and the outer tag independently.
#[kani::proof]
fn tx_ctx_roundtrips() {
    let len: u32 = kani::any();
    let mss: u16 = kani::any();
    kani::assume(len < (1 << 18) && mss < (1 << 14));
    let tso: bool = kani::any();
    let tag: bool = kani::any();
    let c = TxCtx {
        tso: if tso { Some(Tso { len, mss }) } else { None },
        l2tag2: if tag { Some(kani::any()) } else { None },
    };
    let b = c.encode();
    assert!(b[8] & 0xF == 1);
    assert!(TxCtx::decode(&b) == c);
}

/// `ice_vsi_cfg_rss_lut_key()`'s queue count is at least one, at most the
/// VSI's queues, what an entry can name and a byte; every default entry
/// names one of them.
#[kani::proof]
fn rss_entries_name_rss_queues() {
    let req: u16 = kani::any();
    let rxq: u16 = kani::any();
    let w: u32 = kani::any();
    kani::assume(rxq >= 1 && w < 32);
    let n = rss::rss_size(req, rxq, w);
    assert!(n >= 1 && n <= rxq && n <= 256);
    assert!(w >= 16 || u32::from(n) <= 1 << w);
    assert!(req == 0 || n <= req);
    let i: usize = kani::any();
    kani::assume(i < 4096);
    assert!(u16::from(rss::default_lut_entry(i, n)) < n);
}

/// LUT flags round-trip for every type (and global table index).
#[kani::proof]
fn lut_flags_roundtrip() {
    let g: u8 = kani::any();
    kani::assume(g < 16);
    for ty in [rss::LutType::Vsi, rss::LutType::Pf, rss::LutType::Global(g)] {
        assert!(rss::LutType::from_flags(ty.flags()) == Some(ty));
        let d = rss::set_lut(kani::any::<u16>() & 0x3FF, ty);
        assert!(rss::vsi_of(&d).is_some());
    }
}

/// `ice_get_link_speed_based_on_phy_type()`: one known PHY type has one
/// speed, two words at once have none.
#[kani::proof]
fn phy_types_have_one_speed() {
    let i: u32 = kani::any();
    kani::assume(i < 64);
    let s = phy::speed_of_phy_type(1 << i, 0);
    assert!(s.count_ones() == 1 && s & phy::SPEED_ALL != 0);
    let j: u32 = kani::any();
    kani::assume(j <= phy::PHY_TYPE_HIGH_MAX_INDEX);
    let h = phy::speed_of_phy_type(0, 1 << j);
    assert!(h == 1 << 10 || h == 1 << 11);
    assert!(phy::speed_of_phy_type(1 << i, 1 << j) == phy::SPEED_UNKNOWN);
    let lo: u64 = kani::any();
    kani::assume(lo.count_ones() > 1);
    assert!(phy::speed_of_phy_type(lo, 0) == phy::SPEED_UNKNOWN);
}

fn any_caps() -> phy::PhyCaps {
    phy::PhyCaps {
        phy_type_low: kani::any(),
        phy_type_high: kani::any(),
        caps: kani::any(),
        low_power_ctrl_an: kani::any(),
        eee_cap: kani::any(),
        eeer_value: kani::any(),
        link_fec_options: kani::any(),
        module_compliance_enforcement: kani::any(),
        extended_compliance_code: kani::any(),
        module_type: kani::any(),
    }
}

/// `ice_copy_phy_caps_to_cfg()` gives a configuration
/// `ice_phy_caps_equals_cfg()` calls equal; `ice_cfg_phy_fc()` touches
/// only the pause bits and `ice_caps_to_fc_mode()` reads its mode back.
#[kani::proof]
fn phy_copy_and_flow_control() {
    let c = any_caps();
    let cfg = c.to_cfg();
    assert!(c.equals_cfg(&cfg));
    let m: u8 = kani::any();
    kani::assume(m < 4);
    let mode = [
        phy::FcMode::None,
        phy::FcMode::RxPause,
        phy::FcMode::TxPause,
        phy::FcMode::Full,
    ][usize::from(m)];
    let f = cfg.with_fc(mode);
    assert!(f.caps & !3 == cfg.caps & !3);
    let back = phy::PhyCaps { caps: f.caps, ..c };
    assert!(back.fc_mode() == mode);
}

/// `ice_phy_cfg()`: the configuration advertises only PHY types the
/// baseline has (none requested: all of them), FEC options within the
/// baseline's, the requested flow control, automatic link update and
/// exactly the requested link enable.
#[kani::proof]
#[kani::unwind(66)]
fn phy_cfg_stays_within_caps() {
    let base = any_caps();
    let req = phy::LinkRequest {
        speeds: kani::any(),
        fec: [
            phy::FecMode::None,
            phy::FecMode::Rs,
            phy::FecMode::BaseR,
            phy::FecMode::Auto,
        ][usize::from(kani::any::<u8>() & 3)],
        fc: [
            phy::FcMode::None,
            phy::FcMode::RxPause,
            phy::FcMode::TxPause,
            phy::FcMode::Full,
        ][usize::from(kani::any::<u8>() & 3)],
    };
    let link_en: bool = kani::any();
    let cfg = phy::build_cfg(&base, &base, &req, link_en);
    assert!(cfg.phy_type_low & !base.phy_type_low == 0);
    assert!(cfg.phy_type_high & !base.phy_type_high == 0);
    assert!(
        (cfg.phy_type_low | cfg.phy_type_high != 0)
            || (base.phy_type_low | base.phy_type_high == 0)
    );
    assert!(cfg.link_fec_opt & !base.link_fec_options == 0);
    assert!(cfg.link_enabled() == link_en);
    assert!(cfg.caps & phy::ena::AUTO_LINK_UPDT != 0);
    assert!(
        phy::PhyCaps {
            caps: cfg.caps,
            ..base
        }
        .fc_mode()
            == req.fc
    );
}
