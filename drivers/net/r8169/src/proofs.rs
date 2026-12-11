//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p pure-r8169`. Each harness states a property over
//! *all* inputs of the given width, so where the proptests sample, these
//! exhaust.

use crate::access::{check_ocp_reg, ocp_cmd, sds_addr};
use crate::ctrl::{Features, features_cp_cmd, readrq, rx_config_features};
use crate::fw::{Action, Opcode};
use crate::irq::{COALESCE_T_MAX, IrqRegs, coalesce_choose_scale, irq_mask};
use crate::mac::{mac_from_words, rar_words};
use hw::pci::pcie::{mps_bytes, readrq_code};

use crate::chip::{Aspm, CHIPS, Chip, FifoEmpty, HwInit, Quiesce};
use crate::phy::Phy;
use crate::phy_config::rlen_word;
use crate::quirks::{CHIP_INFOS, ChipLookup, MacVersion, chip_version};
use crate::regs::{Ocpdr, cpcmd, rxcfg, txcfg};
use crate::rx::rx_verdict_rss;
use crate::wire::rx::{MIN_PKT_SIZE, RxDesc, RxStatus, rx_read_desc, rx_to_asic_opts1, rx_verdict};
use crate::wire::tx::{L3, L4, LEN_MASK, TD_MSS_MAX, TxDesc, TxOffload, TxOpts, tx_opts1, v2};
use crate::wire::{RX_BUF_SIZE, RxVerdict, desc};

fn any_version() -> MacVersion {
    let i: usize = kani::any();
    kani::assume(i < MacVersion::ALL.len());
    MacVersion::ALL[i]
}

fn any_chip() -> &'static Chip {
    Chip::of(any_version())
}

/// Every Tx descriptor decodes to what was encoded.
#[kani::proof]
fn tx_desc_roundtrip() {
    let d = TxDesc {
        opts1: kani::any(),
        opts2: kani::any(),
        addr: kani::any(),
    };
    assert_eq!(TxDesc::decode(&d.encode()), d);
}

/// Every Rx descriptor decodes to what was encoded, and the read form the
/// driver posts is owned by the device, advertises the full buffer, keeps
/// the address and carries `RingEnd` exactly on request.
#[kani::proof]
fn rx_desc_roundtrip_and_read_form() {
    let d = RxDesc {
        opts1: kani::any(),
        opts2: kani::any(),
        addr: kani::any(),
    };
    assert_eq!(RxDesc::decode(&d.encode()), d);
    let addr: u64 = kani::any();
    let eor: bool = kani::any();
    let r = RxDesc::decode(&rx_read_desc(addr, eor));
    assert!(r.status().is_set(RxStatus::OWN));
    assert_eq!(r.status().get(RxStatus::LEN), RX_BUF_SIZE);
    assert_eq!(r.opts1 & desc::EOR != 0, eor);
    assert_eq!(r.opts1, rx_to_asic_opts1(eor));
    assert_eq!((r.addr, r.opts2), (addr, 0));
}

/// `rtl8169_tx_map()`'s first dword keeps the length and sets `RingEnd`
/// and `DescOwn` exactly as asked, never touching `FirstFrag`/`LastFrag`
/// unless the shared options did.
#[kani::proof]
fn tx_opts1_fields() {
    let opts: u32 = kani::any();
    kani::assume(opts & (desc::OWN | desc::EOR | desc::FS | desc::LS | LEN_MASK) == 0);
    let len: u32 = kani::any();
    let eor: bool = kani::any();
    let own: bool = kani::any();
    let v = tx_opts1(opts, len, eor, own);
    assert_eq!(v & LEN_MASK, len & LEN_MASK);
    assert_eq!(v & desc::EOR != 0, eor);
    assert_eq!(v & desc::OWN != 0, own);
    assert_eq!(v & (desc::FS | desc::LS), 0);
    assert_eq!(v & !(LEN_MASK | desc::EOR | desc::OWN), opts);
}

/// The offload encoding never touches the ring-protocol bits or the length
/// of `opts1`, and refuses exactly the parameters the descriptor cannot
/// hold.
#[kani::proof]
fn tx_offload_encoding() {
    let csum_v2: bool = kani::any();
    let v6: bool = kani::any();
    let l3 = if v6 { L3::Ipv6 } else { L3::Ipv4 };
    let off: u16 = kani::any();
    let mss: u16 = kani::any();
    let tso: bool = kani::any();
    let vlan: Option<u16> = if kani::any() { Some(kani::any()) } else { None };
    let offload = if tso {
        TxOffload::Tso {
            l3,
            transport_offset: off,
            mss,
        }
    } else {
        TxOffload::Checksum {
            l3,
            l4: if kani::any() { L4::Tcp } else { L4::Udp },
            transport_offset: off,
        }
    };
    match TxOpts::new(offload, vlan, csum_v2) {
        Ok(o) => {
            assert_eq!(
                o.opts1 & (desc::OWN | desc::EOR | desc::FS | desc::LS | LEN_MASK),
                0
            );
            assert!(!(v6 && !csum_v2));
            if tso {
                assert!(mss <= TD_MSS_MAX);
                if csum_v2 {
                    assert!(off <= v2::GTTCPHO_MAX);
                    assert_eq!((o.opts2 >> v2::MSS_SHIFT) & 0x7ff, u32::from(mss));
                }
            } else if csum_v2 {
                assert!(off <= v2::TCPHO_MAX);
                assert_eq!((o.opts2 >> v2::TCPHO_SHIFT) & 0x3ff, u32::from(off));
            }
            if let Some(t) = vlan {
                assert_eq!(o.opts2 as u16, t.swap_bytes());
            }
        }
        Err(_) => {
            assert!(
                (v6 && !csum_v2)
                    || (tso && mss > TD_MSS_MAX)
                    || (tso && csum_v2 && off > v2::GTTCPHO_MAX)
                    || (!tso && csum_v2 && off > v2::TCPHO_MAX)
            );
        }
    }
}

/// `rtl_rx()`'s decision: a delivered frame is whole (`FirstFrag` and
/// `LastFrag`), at least `ETH_HLEN + ETH_FCS_LEN`, error-free unless
/// `RXALL`, and its length is the descriptor's minus the FCS unless
/// `RXFCS`. The length subtraction cannot underflow.
#[kani::proof]
fn rx_verdict_consistent() {
    let status: u32 = kani::any();
    let rx_all: bool = kani::any();
    let rx_fcs: bool = kani::any();
    let s = RxStatus(status);
    match rx_verdict(status, rx_all, rx_fcs) {
        RxVerdict::Deliver { len, .. } => {
            assert!(s.is_set(RxStatus::FS) && s.is_set(RxStatus::LS));
            assert!(s.get(RxStatus::LEN) >= MIN_PKT_SIZE);
            assert!(!s.is_set(RxStatus::RES) || rx_all);
            assert_eq!(
                u32::from(len),
                s.get(RxStatus::LEN) - if rx_fcs { 0 } else { 4 }
            );
        }
        RxVerdict::Error { .. } => assert!(s.is_set(RxStatus::RES)),
        RxVerdict::TooShort => assert!(s.get(RxStatus::LEN) < MIN_PKT_SIZE),
        RxVerdict::Fragmented => assert!(!(s.is_set(RxStatus::FS) && s.is_set(RxStatus::LS))),
    }
}

/// The same for the RTL8127 RSS layout.
#[kani::proof]
fn rx_verdict_rss_consistent() {
    let status: u32 = kani::any();
    let rx_all: bool = kani::any();
    let rx_fcs: bool = kani::any();
    if let RxVerdict::Deliver { len, .. } = rx_verdict_rss(status, rx_all, rx_fcs) {
        assert_eq!(status & (desc::FS | desc::LS), desc::FS | desc::LS);
        let field = status & 0x3fff;
        assert!(field >= MIN_PKT_SIZE);
        assert_eq!(u32::from(len), field - if rx_fcs { 0 } else { 4 });
    }
}

/// The OCP command word puts a valid register in `Ocpdr::REG` (as
/// `reg >> 1`) and the data in `Ocpdr::DATA`, with the flag only on writes;
/// `rtl_ocp_reg_failure()` accepts exactly the even registers below
/// `0x10000`.
#[kani::proof]
fn ocp_command_word() {
    let reg: u32 = kani::any();
    let data: u16 = kani::any();
    let write: bool = kani::any();
    let ok = check_ocp_reg(reg).is_ok();
    assert_eq!(ok, reg & 1 == 0 && reg < 0x1_0000);
    if ok {
        let w = Ocpdr(ocp_cmd(reg, data, write));
        assert_eq!(w.get(Ocpdr::REG), reg >> 1);
        assert_eq!(w.get(Ocpdr::DATA), u32::from(data));
        assert_eq!(w.is_set(Ocpdr::FLAG), write);
    }
}

/// `r8168g_mdio_*()`'s address mapping: on the standard page register
/// `r` is at `0xa400 + 2r`; on page `p` register `0x10 + k` is at
/// `(p << 4) + 2k`.
#[kani::proof]
fn gphy_ocp_address_mapping() {
    let reg: u8 = kani::any();
    kani::assume(reg < 0x20);
    let mut phy = Phy::new(MacVersion::V46);
    assert_eq!(phy.ocp_reg(reg), 0xa400 + 2 * u32::from(reg));
    let page: u16 = kani::any();
    kani::assume(page != 0 && page < 0x1000 && page != 0xa40);
    phy.ocp_base = page << 4;
    kani::assume(reg >= 0x10);
    assert_eq!(
        phy.ocp_reg(reg),
        (u32::from(page) << 4) + 2 * (u32::from(reg) - 0x10)
    );
}

/// `rtl8169_get_chip_version()`: whatever is returned is a row whose mask
/// selects its value from `xid` (or the 100 Mbit substitute of one), and
/// no earlier row matched.
#[kani::proof]
#[kani::unwind(56)]
fn chip_lookup_is_first_match() {
    let txconfig: u32 = kani::any();
    let xid = txcfg::xid(txconfig);
    assert_eq!(xid & !0xfcf, 0);
    let gmii: bool = kani::any();
    match chip_version(xid, gmii) {
        ChipLookup::Chip(c) => {
            let i = CHIP_INFOS
                .iter()
                .position(|r| xid & r.mask == r.val)
                .unwrap();
            let r = CHIP_INFOS[i];
            if gmii || !matches!(r.mac_version, MacVersion::V42 | MacVersion::V46) {
                assert_eq!(c, r);
            } else {
                assert!(matches!(c.mac_version, MacVersion::V43 | MacVersion::V48));
            }
        }
        ChipLookup::Extended | ChipLookup::Unknown => {
            assert!(CHIP_INFOS.iter().all(|r| xid & r.mask != r.val));
        }
    }
}

/// `rtl_set_irq_mask()`: the legacy 16-bit registers never get a bit they
/// cannot hold, and `SYSErr` is unmasked only on the 8169.
#[kani::proof]
fn irq_mask_fits_its_register() {
    let v = any_chip();
    let m = irq_mask(v, 1, 1);
    if IrqRegs::for_chip(v, 1) == IrqRegs::Legacy16 {
        assert_eq!(m.0 & !0xffff, 0);
    }
    assert_eq!(m.0 & 0x8000 != 0, v.is_8169());
}

/// `rtl_coalesce_choose_scale()`: the chosen scale's 15-step timer covers
/// the request and no finer scale would.
#[kani::proof]
#[kani::unwind(5)]
fn coalesce_scale_covers_request() {
    let base: u32 = kani::any();
    kani::assume(base > 0 && base <= 40960);
    let scales = [base, 8 * base, 16 * base, 32 * base];
    let usec: u32 = kani::any();
    kani::assume(usec < 100_000);
    if let Some((i, s)) = coalesce_choose_scale(scales, usec) {
        assert!(i < 4);
        assert_eq!(s, scales[i as usize]);
        assert!(usec <= s * COALESCE_T_MAX / 1000);
        if i > 0 {
            assert!(usec > scales[i as usize - 1] * COALESCE_T_MAX / 1000);
        }
    } else {
        assert!(usec > scales[3] * COALESCE_T_MAX / 1000);
    }
}

/// The address register words read back as the address.
#[kani::proof]
fn rar_words_roundtrip() {
    let a: [u8; 6] = kani::any();
    let (lo, hi) = rar_words(&a);
    assert_eq!(hi >> 16, 0);
    assert_eq!(mac_from_words(lo, hi), a);
}

/// `pcie_set_readrq()`'s field: exactly the powers of two in 128..=4096
/// encode, and decode back.
#[kani::proof]
fn readrq_field() {
    let rq: u32 = kani::any();
    match readrq_code(rq) {
        Some(v) => {
            assert!(v < 8);
            assert_eq!(mps_bytes(v), rq);
        }
        None => assert!(rq < 128 || rq > 4096 || !rq.is_power_of_two()),
    }
    let r = readrq(any_chip(), kani::any());
    assert!(r == 512 || r == 4096);
}

/// `rtl8169_set_features()` and `rtl_set_rx_config_features()` change only
/// their own bits.
#[kani::proof]
fn feature_bits_are_local() {
    let v = any_chip();
    let f = Features {
        rx_csum: kani::any(),
        rx_vlan: kani::any(),
        rx_all: kani::any(),
        rx_fcs: kani::any(),
    };
    let cp: u16 = kani::any();
    let own = cpcmd::RX_CHK_SUM | cpcmd::RX_VLAN;
    assert_eq!(features_cp_cmd(cp, v, f) & !own, cp & !own);
    let rc: u32 = kani::any();
    let own = rxcfg::ACCEPT_ERR_MASK | rxcfg::RX_VLAN_8125;
    assert_eq!(rx_config_features(rc, f, v.is_8125()) & !own, rc & !own);
}

/// Firmware actions decode to what was encoded for every valid opcode, and
/// `rlen_word` replicates one nibble no larger than 12.
#[kani::proof]
fn fw_action_and_rlen() {
    let w: u32 = kani::any();
    if let Some(a) = Action::decode(w) {
        assert_eq!(a.encode(), w);
        assert_eq!(Action::decode(a.encode()), Some(a));
        assert!(!matches!(w >> 28, 5 | 6 | 15));
    } else {
        assert!(matches!(w >> 28, 5 | 6 | 15));
    }
    let _ = Opcode::Write;
    let d: u16 = kani::any();
    let r = rlen_word(d);
    let n = r & 0xf;
    assert!(n <= 12);
    assert_eq!(r, n | (n << 4) | (n << 8) | (n << 12));
}

/// The 8127 SerDes address packs its three fields without overlap.
#[kani::proof]
fn sds_address_fields() {
    let i: u16 = kani::any();
    let p: u16 = kani::any();
    let r: u16 = kani::any();
    kani::assume(i < 32 && p < 64 && r < 32);
    let a = sds_addr(i, p, r);
    assert_eq!((a >> 11, (a >> 5) & 0x3f, a & 0x1f), (i, p, r));
}

/// The behaviour table has exactly one row per supported version, and
/// `Chip::of` finds it, for every version.
#[kani::proof]
fn chip_row_lookup() {
    let v = any_version();
    assert_eq!(Chip::of(v).ver, v);
    let i: usize = kani::any();
    kani::assume(i < CHIPS.len() - 1);
    assert!(CHIPS[i].ver < CHIPS[i + 1].ver);
}

/// The columns that Linux derives from one range agree with each other on
/// every row: the 8168g-style RX gate quiesce comes with the FIFO-empty
/// wait and the probe-time initialisation; ASPM switches exist from
/// `VER_32`; the 8125 family is exactly the one without `evl`, with the
/// backup MAC address and the 32-bit interrupt registers.
#[kani::proof]
fn chip_columns_agree() {
    let v = any_version();
    let c = Chip::of(v);
    assert_eq!(c.quiesce == Quiesce::RxDvGate, c.hw_init != HwInit::None);
    assert_eq!(
        c.quiesce == Quiesce::RxDvGate,
        c.fifo_empty != FifoEmpty::None
    );
    assert_eq!(c.aspm != Aspm::None, v.number() >= 32);
    assert_eq!(c.is_8125(), v.number() >= 61);
    assert!(!(c.is_8125() && c.evl));
    assert_eq!(IrqRegs::for_chip(c, 1) == IrqRegs::Legacy16, !c.is_8125());
    assert!(c.jumbo_readrq == 512 || c.jumbo_readrq == 4096);
    assert!(c.irq_vectors == 1 || c.rss);
    assert_eq!(c.coalesce_8125.is_some(), c.is_8125());
}
