//! Kani bounded proofs for the pure functions: the ring index arithmetic
//! (TX and RX, against Linux's literal expressions), the buffer-descriptor
//! codecs and `psb_len`, the RX tag sequence, the e-fuse header decode and
//! log replay, the TX FIFO layout, the H2C queue free count, the TX
//! descriptor codec and checksum, the RX descriptor checks, the H2C packet
//! codec, the feature-report decode, the power-sequence masks, the DBI
//! address word, the download part plan and the firmware header parse.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p rtw88`. Symbolic lengths are bounded with
//! `kani::assume` before they index anything, and loops carry an explicit
//! `#[kani::unwind(n)]`.

#![allow(dead_code)]

use crate::chip::Wcpu;
use crate::fifo;
use crate::pcie::dbi_write_addr;
use crate::power::{contiguous, cut_mask, field_of};
use crate::ring::{BdIndex, avail_desc, distance, hw_idx};
use crate::wire::bd::{RX_TAG_MAX, RxBd, TxBd, next_rx_tag, psb_len};
use crate::wire::efuse::{header, invalid_header, logical_map};
use crate::wire::fw::{DLFW_PART_SIZE, FwImage, chunk};
use crate::wire::h2c::{HwCap, decode_packet, packet};
use crate::wire::rxdesc::RxDesc;
use crate::wire::txdesc::{TxDesc, checksum, fill_checksum};

/// Rings up to this many descriptors are explored exhaustively; the
/// arithmetic does not depend on the length beyond `len < 2^12`.
const LEN_MAX: u16 = 64;

fn any_ring() -> BdIndex {
    let (len, wp, rp): (u16, u16, u16) = (kani::any(), kani::any(), kani::any());
    kani::assume((2..=LEN_MAX).contains(&len) && wp < len && rp < len);
    BdIndex::restore(len, wp, rp).unwrap()
}

/// `avail_desc()` is Linux's expression, always leaves one descriptor
/// empty, and `tx_advance` takes exactly what it allows.
#[kani::proof]
fn tx_avail_is_linux_and_holds_one_back() {
    let mut r = any_ring();
    let avail = r.tx_avail();
    let (len, wp, rp) = (u32::from(r.len()), u32::from(r.wp()), u32::from(r.rp()));
    let linux = if rp > wp {
        rp - wp - 1
    } else {
        len - wp + rp - 1
    };
    assert!(u32::from(avail) == linux);
    assert!(avail + r.tx_in_flight() == r.len() - 1);
    let n: u16 = kani::any();
    let before = r;
    let ok = r.tx_advance(n);
    assert!(ok == (n <= avail));
    if ok {
        assert!(r.wp() == ((u32::from(before.wp()) + u32::from(n)) % len) as u16);
        assert!(r.tx_avail() == avail - n);
    } else {
        assert!(r == before);
    }
}

/// `rtw_pci_tx_isr()`'s count for every device index the host published,
/// and refusal of every other.
#[kani::proof]
fn tx_recalc_counts_like_linux() {
    let mut r = any_ring();
    let reg: u32 = kani::any();
    let cur = hw_idx(reg);
    let before = r;
    match r.tx_recalc(reg) {
        Some(cnt) => {
            let (len, rp, c) = (before.len(), before.rp(), cur);
            let linux = if c >= rp { c - rp } else { len - (rp - c) };
            assert!(cnt == linux);
            assert!(cnt <= before.tx_in_flight());
            assert!(r.rp() == cur && r.wp() == before.wp());
        }
        None => {
            assert!(
                cur >= before.len()
                    || distance(before.len(), before.rp(), cur) > before.tx_in_flight()
            );
            assert!(r == before);
        }
    }
}

/// `rtw_pci_get_hw_rx_ring_nr()` and the host's catch-up: after consuming
/// what the device reported, the host index is the device's.
#[kani::proof]
fn rx_filled_then_advance_meets_the_device() {
    let mut r = any_ring();
    let reg: u32 = kani::any();
    let cur = hw_idx(reg);
    match r.rx_filled(reg) {
        Some(n) => {
            assert!(n < r.len());
            assert!(r.rx_slot(n) == cur);
            r.rx_advance(n);
            assert!(r.wp() == cur && r.rp() == cur);
        }
        None => assert!(cur >= r.len()),
    }
}

/// `avail_desc()` never exceeds the ring.
#[kani::proof]
fn avail_desc_is_bounded() {
    let (len, wp, rp): (u16, u16, u16) = (kani::any(), kani::any(), kani::any());
    kani::assume(len >= 2 && len <= 0xfff && wp < len && rp < len);
    assert!(avail_desc(wp, rp, len) < len);
}

/// TX and RX descriptors round trip for every field value.
#[kani::proof]
fn buffer_descriptors_round_trip() {
    let t = TxBd {
        desc_len: kani::any(),
        psb_len: kani::any(),
        desc_addr: kani::any(),
        frame_len: kani::any(),
        frame_addr: kani::any(),
    };
    assert!(TxBd::decode(&t.encode()) == t);
    let r = RxBd {
        buf_size: kani::any(),
        total_pkt_size: kani::any(),
        addr: kani::any(),
    };
    assert!(RxBd::decode(&r.encode()) == r);
}

/// `psb_len` is Linux's expression and covers the packet in 128-byte units.
#[kani::proof]
fn psb_len_covers_the_packet() {
    let total: u32 = kani::any();
    kani::assume(total >= 1 && total <= 48 + 0xffff);
    let p = u32::from(psb_len(total));
    assert!(p == (total - 1) / 128 + 1);
    assert!(p * 128 >= total && (p - 1) * 128 < total);
}

/// The RX tag stays in range and steps by one, wrapping at `RX_TAG_MAX`.
#[kani::proof]
fn rx_tags_wrap() {
    let t: u16 = kani::any();
    kani::assume(t < RX_TAG_MAX);
    let n = next_rx_tag(t);
    assert!(n < RX_TAG_MAX);
    assert!(n == t + 1 || (t == RX_TAG_MAX - 1 && n == 0));
}

/// Every e-fuse header: a valid one names a block whose words fit a
/// 1 KiB logical map, and one or two header bytes.
#[kani::proof]
fn efuse_headers_decode() {
    let (h1, h2): (u8, u8) = (kani::any(), kani::any());
    let (blk, en, len) = header(h1, h2);
    assert!(en < 16);
    assert!(len == 1 || len == 2);
    assert!(u32::from(blk) * 8 + 8 <= 128 * 8);
    if !invalid_header(h1, h2) {
        assert!(h1 != 0xff);
        if len == 1 {
            assert!(blk < 16);
        }
    }
}

/// Replaying any 10-byte physical map into a 32-byte logical map never
/// writes out of bounds and never consumes past the usable map.
#[kani::proof]
#[kani::unwind(12)]
fn efuse_replay_stays_in_bounds() {
    let phy: [u8; 10] = kani::any();
    let usable: usize = kani::any();
    kani::assume(usable <= 10);
    let mut log = [0xffu8; 32];
    if let Ok(at) = logical_map(&phy, usable, &mut log) {
        assert!(at as usize <= usable + 1);
    }
}

/// `rtw_set_trx_fifo_info()`: when a layout exists, the driver's pages
/// start at the boundary, every reserved region lies between the boundary
/// and the top, stacked in Linux's order.
#[kani::proof]
fn fifo_layout_is_stacked_below_the_top() {
    let pages: u32 = kani::any();
    let drv: u16 = kani::any();
    let csi: u8 = kani::any();
    let is_3081: bool = kani::any();
    kani::assume(pages <= 0x1_0000 && drv <= 0x100);
    if let Some(l) = fifo::layout(pages * 128, 128, drv, csi, is_3081) {
        assert!(u32::from(l.txff_pg_num) == pages);
        assert!(l.rsvd_drv_addr == l.rsvd_boundary);
        assert!(l.rsvd_boundary + l.rsvd_pg_num == l.txff_pg_num);
        assert!(l.acq_pg_num == l.rsvd_boundary);
        if is_3081 {
            assert!(l.rsvd_h2c_info_addr == l.rsvd_drv_addr + drv);
            assert!(l.rsvd_h2cq_addr > l.rsvd_h2c_info_addr);
            assert!(l.rsvd_fw_txbuf_addr >= l.rsvd_h2cq_addr + fifo::RSVD_PG_H2CQ_NUM);
            assert!(l.rsvd_csibuf_addr + u16::from(csi) == l.txff_pg_num);
            let (a, s) = l.h2cq();
            assert!(a + s <= u32::from(l.txff_pg_num) * 128);
        }
    } else {
        let rsvd = u32::from(drv)
            + if is_3081 {
                24 + 8 + 8 + 4 + u32::from(csi)
            } else {
                0
            };
        assert!(rsvd > pages || pages > 0xffff);
    }
}

/// `init_h2c()`'s free count of a queue whose pointers are inside it.
#[kani::proof]
fn h2cq_free_is_bounded() {
    let (size, wp, rp): (u32, u32, u32) = (kani::any(), kani::any(), kani::any());
    kani::assume(size <= 0x3ffff && wp < size && rp < size);
    let f = fifo::h2cq_free(size, wp, rp);
    assert!(f <= size);
    assert!((f == size) == (wp == rp));
}

/// The TX descriptor round trips for every in-range field value.
#[kani::proof]
#[kani::unwind(11)]
fn tx_desc_round_trips() {
    let d = TxDesc {
        tx_pkt_size: kani::any(),
        offset: kani::any(),
        bmc: kani::any(),
        ls: kani::any(),
        dis_qselseq: kani::any(),
        mac_id: kani::any(),
        qsel: kani::any::<u8>() & 0x1f,
        rate_id: kani::any::<u8>() & 0x1f,
        sec_type: kani::any::<u8>() & 0x3,
        pkt_offset: kani::any::<u8>() & 0x1f,
        more_data: kani::any(),
        agg_en: kani::any(),
        spe_rpt: kani::any(),
        ampdu_density: kani::any::<u8>() & 0x7,
        bt_null: kani::any(),
        hw_ssn_sel: kani::any::<u8>() & 0x3,
        use_rate: kani::any(),
        dis_data_fb: kani::any(),
        use_rts: kani::any(),
        nav_use_hdr: kani::any(),
        max_agg_num: kani::any::<u8>() & 0x1f,
        datarate: kani::any::<u8>() & 0x7f,
        datarate_fb_limit: kani::any::<u8>() & 0x1f,
        rts_rate: kani::any::<u8>() & 0x1f,
        data_short: kani::any(),
        data_bw: kani::any::<u8>() & 0x3,
        data_ldpc: kani::any(),
        data_stbc: kani::any::<u8>() & 0x3,
        rts_short: kani::any(),
        sw_define: kani::any::<u16>() & 0xfff,
        checksum: kani::any(),
        dma_txagg_num: kani::any(),
        en_hwseq: kani::any(),
        sw_seq: kani::any::<u16>() & 0xfff,
        tim_en: kani::any(),
        tim_offset: kani::any::<u8>() & 0x7f,
    };
    let w = d.words();
    let mut b = [0u8; 40];
    let mut i = 0;
    while i < 10 {
        b[4 * i..4 * i + 4].copy_from_slice(&w[i].to_le_bytes());
        i += 1;
    }
    assert!(TxDesc::decode(&b) == Some(d));
}

/// `fill_txdesc_checksum_common()`: after filling, the XOR over the same
/// words is zero.
#[kani::proof]
#[kani::unwind(17)]
fn tx_desc_checksum_cancels() {
    let mut d: [u8; 32] = kani::any();
    fill_checksum(&mut d, 16);
    assert!(checksum(&d, 16) == 0);
}

/// `rtw_rx_query_rx_desc()` + `rtw_pci_rx_napi()`: a packet Linux accepts
/// lies inside the buffer, past the descriptor.
#[kani::proof]
#[kani::unwind(7)]
fn rx_desc_packets_lie_in_the_buffer() {
    let b: [u8; 24] = kani::any();
    let size: u16 = kani::any();
    let d = RxDesc::decode(&b).unwrap();
    if let Ok(p) = d.check(size) {
        assert!(u32::from(p.offset) + u32::from(p.len) <= u32::from(size));
        assert!(p.offset >= 24 && p.len <= 11454);
        assert!(p.c2h || p.len > 4);
    }
}

/// The RX descriptor's encoder (the model's) is the decoder's inverse.
#[kani::proof]
#[kani::unwind(7)]
fn rx_desc_round_trips() {
    let d = RxDesc {
        pkt_len: kani::any::<u16>() & 0x3fff,
        crc_err: kani::any(),
        icv_err: kani::any(),
        drv_info_sz: kani::any::<u8>() & 0xf,
        enc_type: kani::any::<u8>() & 0x7,
        shift: kani::any::<u8>() & 0x3,
        phy_status: kani::any(),
        swdec: kani::any(),
        mac_id: kani::any::<u8>() & 0x7f,
        c2h: kani::any(),
        ppdu_cnt: kani::any::<u8>() & 0x3,
        rate: kani::any::<u8>() & 0x7f,
        bw: kani::any::<u8>() & 0x3,
        tsf_low: kani::any(),
    };
    assert!(RxDesc::decode(&d.encode()) == Some(d));
}

/// H2C packets round trip their header and carry their payload.
#[kani::proof]
#[kani::unwind(26)]
fn h2c_packets_round_trip() {
    let (sub, seq): (u16, u16) = (kani::any(), kani::any());
    let n: usize = kani::any();
    kani::assume(n <= 24);
    let payload: [u8; 24] = kani::any();
    let p = packet(sub, seq, &payload[..n]).unwrap();
    let h = decode_packet(&p).unwrap();
    assert!(h.sub_cmd == sub && h.seq == seq && usize::from(h.total_len) == 8 + n);
    assert!(p[8..8 + n] == payload[..n]);
}

/// The feature report's stream count is always usable: 1..=the RF paths.
#[kani::proof]
fn hw_cap_nss_is_usable() {
    let r: [u8; 13] = kani::any();
    let paths: u8 = kani::any();
    kani::assume(paths >= 1 && paths <= 4);
    let c = HwCap::decode(&r, paths);
    assert!(c.nss >= 1 && c.nss <= paths);
    assert!(c.bw & 1 == 1 && c.bw <= 7);
}

/// A contiguous poll mask is exactly its field; the cut mask is Linux's
/// `BIT(cut + 1)`.
#[kani::proof]
fn power_masks() {
    let m: u8 = kani::any();
    if contiguous(m) {
        let f = field_of(m);
        let back = (((1u16 << f.width) - 1) << f.shift) as u8;
        assert!(back == m);
    }
    let cut: u8 = kani::any();
    kani::assume(cut < 7);
    assert!(cut_mask(cut) == 1 << (cut + 1));
}

/// `rtw_dbi_write8()`'s address word for every address.
#[kani::proof]
fn dbi_address_word() {
    let a: u16 = kani::any();
    let w = dbi_write_addr(a);
    assert!(w & 0x0ffc == a & 0x0ffc);
    assert!(w >> 12 == 1 << (a & 3));
    assert!(w & 3 == 0);
}

/// `download_firmware_to_mem()`'s parts tile a memory of any length.
#[kani::proof]
fn download_parts_tile_the_memory() {
    let len: u32 = kani::any();
    let n: u32 = kani::any();
    match chunk(len, n) {
        Some((at, l)) => {
            assert!(at == n * DLFW_PART_SIZE);
            assert!(l >= 1 && l <= DLFW_PART_SIZE);
            assert!(u64::from(at) + u64::from(l) <= u64::from(len));
            assert!((l == DLFW_PART_SIZE) || (at + l == len));
        }
        None => assert!(u64::from(n) * u64::from(DLFW_PART_SIZE) >= u64::from(len)),
    }
}

/// A firmware header of any content: a parsed image's memories lie
/// inside the file and follow each other.
#[kani::proof]
#[kani::unwind(5)]
fn firmware_parts_lie_in_the_file() {
    let mut file = [0u8; 96];
    let hdr: [u8; 64] = kani::any();
    file[..64].copy_from_slice(&hdr);
    let len: usize = kani::any();
    kani::assume(len <= 96);
    if let Ok(img) = FwImage::parse(&file[..len], Wcpu::W3081) {
        let mut at = 64u64;
        for p in img.parts() {
            assert!(u64::from(p.offset) == at);
            at += u64::from(p.len);
            assert!(at <= len as u64);
            assert!(p.dst & (1 << 31) == 0);
        }
        assert!(at == len as u64);
    }
}
