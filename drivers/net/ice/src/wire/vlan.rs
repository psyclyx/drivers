//! Double VLAN mode (Linux `ice_vlan_mode.c` `ice_set_vlan_mode()`,
//! `ice_set_dvm()`, `ice_set_svm()`, `ice_pkg_get_supported_vlan_mode()`,
//! `ice_aq_set_vlan_mode()`, `ice_aq_get_vlan_mode()`,
//! `ice_dvm_update_dflt_recipes()`; `ice_common.c`
//! `ice_aq_set_port_params()`; `ice_switch.c` `ice_aq_get_recipe()`,
//! `ice_aq_add_recipe()`, `ice_update_recipe_lkup_idx()`; `ice_ddp.c`
//! `ice_init_pkg_hints()`, `ice_enum_labels()`, `ice_find_boost_entry()`,
//! `ice_aq_upload_section()`, `ice_aq_update_pkg()`, the package buffer
//! builder; `ice_flex_pipe.c` `ice_upd_dvm_boost_entry()`, `ice_set_key()`,
//! `ice_gen_key_word()`; `ice_adminq_cmd.h`, `ice_flex_type.h`,
//! `ice_ddp.h`).
//!
//! After the DDP package is downloaded, and while the global
//! configuration lock is still held, the driver asks whether both the
//! package (a bit of the Rx parser's metadata init table) and firmware
//! (Get VLAN Mode answers at all) support double VLAN mode; if so it sets
//! the mode, re-points three default switch recipes at the outer tag,
//! marks the port double-VLAN and flips the package's DVM/SVM boost TCAM
//! entries. If any of that fails it configures single VLAN mode instead.

use hw::ByteSource;

use crate::wire::aq::opc;
use crate::wire::ddp::{BUF_SIZE, BufTable, sections};
use libie::Desc;

/// Bytes of `struct ice_aqc_set_vlan_mode` (and of the Get response).
pub const VLAN_MODE_SIZE: usize = 100;
/// `ICE_AQ_VLAN_MODE_DVM_ENA`.
pub const VLAN_MODE_DVM_ENA: u8 = 1 << 0;
/// `ICE_AQC_SET_P_PARAMS_DOUBLE_VLAN_ENA`.
pub const P_PARAMS_DOUBLE_VLAN_ENA: u16 = 1 << 2;
/// `ICE_AQC_SET_P_PARAMS_LOCAL_FWD_MODE_VALID`.
pub const P_PARAMS_LOCAL_FWD_MODE_VALID: u8 = 1 << 2;

/// `ICE_AQ_VLAN_PRIO_TAG_*`.
pub mod prio_tag {
    /// `ICE_AQ_VLAN_PRIO_TAG_OUTER_CTAG`.
    pub const OUTER_CTAG: u8 = 0x2;
    /// `ICE_AQ_VLAN_PRIO_TAG_INNER_CTAG`.
    pub const INNER_CTAG: u8 = 0x4;
    /// `ICE_AQ_VLAN_PRIO_TAG_MAX`.
    pub const MAX: u8 = 0x4;
}
/// `ICE_AQ_SVM_VLAN_RDMA_PKT_FLAG_SETTING`.
pub const SVM_RDMA_PKT: u8 = 0x10;
/// `ICE_AQ_DVM_VLAN_RDMA_PKT_FLAG_SETTING`.
pub const DVM_RDMA_PKT: u8 = 0x1A;
/// `ICE_AQ_VLAN_MNG_PROTOCOL_ID_OUTER`.
pub const MNG_PROTOCOL_OUTER: u8 = 0x10;
/// `ICE_AQ_VLAN_MNG_PROTOCOL_ID_INNER`.
pub const MNG_PROTOCOL_INNER: u8 = 0x11;

/// The fields of `struct ice_aqc_set_vlan_mode` the driver sets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VlanModeParams {
    /// `l2tag_prio_tagging`.
    pub prio_tagging: u8,
    /// `rdma_packet`.
    pub rdma_packet: u8,
    /// `mng_vlan_prot_id`.
    pub mng_vlan_prot_id: u8,
}

impl VlanModeParams {
    /// `ice_set_dvm()`'s parameters.
    pub const DVM: Self = Self {
        prio_tagging: prio_tag::OUTER_CTAG,
        rdma_packet: DVM_RDMA_PKT,
        mng_vlan_prot_id: MNG_PROTOCOL_OUTER,
    };
    /// `ice_set_svm()`'s parameters.
    pub const SVM: Self = Self {
        prio_tagging: prio_tag::INNER_CTAG,
        rdma_packet: SVM_RDMA_PKT,
        mng_vlan_prot_id: MNG_PROTOCOL_INNER,
    };

    /// `ice_aq_set_vlan_mode()`'s checks.
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        self.prio_tagging <= prio_tag::MAX
            && (self.rdma_packet == SVM_RDMA_PKT || self.rdma_packet == DVM_RDMA_PKT)
            && (self.mng_vlan_prot_id == MNG_PROTOCOL_OUTER
                || self.mng_vlan_prot_id == MNG_PROTOCOL_INNER)
    }

    /// The 100 wire bytes.
    #[must_use]
    pub fn encode(&self) -> [u8; VLAN_MODE_SIZE] {
        let mut b = [0u8; VLAN_MODE_SIZE];
        b[1] = self.prio_tagging;
        b[66] = self.rdma_packet;
        b[69] = self.mng_vlan_prot_id;
        b
    }

    /// Decode (models).
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(s: &S) -> Self {
        Self {
            prio_tagging: s.u8_at(1),
            rdma_packet: s.u8_at(66),
            mng_vlan_prot_id: s.u8_at(69),
        }
    }
}

/// The Set VLAN Mode (`0x020C`) command.
#[must_use]
pub const fn set_vlan_mode() -> Desc {
    Desc::direct(opc::SET_VLAN_MODE).reads_buffer()
}

/// The Get VLAN Mode (`0x020D`) command.
#[must_use]
pub const fn get_vlan_mode() -> Desc {
    Desc::direct(opc::GET_VLAN_MODE)
}

/// `ice_aq_is_dvm_ena()` from a Get VLAN Mode response.
#[must_use]
pub fn dvm_enabled<S: ByteSource + ?Sized>(s: &S) -> bool {
    s.u8_at(0) & VLAN_MODE_DVM_ENA != 0
}

/// The Set Port Parameters (`0x0203`) command (`ice_aq_set_port_params()`
/// with the port's local forwarding mode, 0 by default).
#[must_use]
pub const fn set_port_params(double_vlan: bool, local_fwd_mode: u8) -> Desc {
    Desc::direct(opc::SET_PORT_PARAMS)
        .with_p16(
            0,
            if double_vlan {
                P_PARAMS_DOUBLE_VLAN_ENA
            } else {
                0
            },
        )
        .with_p8(6, local_fwd_mode | P_PARAMS_LOCAL_FWD_MODE_VALID)
}

// ---------------------------------------------------------------------------
// The package's support: the Rx parser metadata init table
// ---------------------------------------------------------------------------

/// `ICE_SID_RXPARSER_METADATA_INIT`.
pub const SID_RXPARSER_METADATA_INIT: u32 = 58;
/// `ICE_SID_RXPARSER_BOOST_TCAM`.
pub const SID_RXPARSER_BOOST_TCAM: u32 = 56;
/// `ICE_SID_TXPARSER_BOOST_TCAM`.
pub const SID_TXPARSER_BOOST_TCAM: u32 = 66;
/// `ICE_SID_LBL_RXPARSER_TMEM`.
pub const SID_LBL_RXPARSER_TMEM: u32 = 0x8000_0018;
/// `sizeof(struct ice_meta_init_section)`: count, offset, 192 bits.
pub const META_INIT_SECTION_SIZE: usize = 4 + 24;
/// `ICE_META_VLAN_MODE_ENTRY`.
pub const META_VLAN_MODE_ENTRY: u16 = 0;
/// `ICE_META_VLAN_MODE_BIT` (`ICE_META_FLAGS_ST + ICE_META_FLAG_VLAN_MODE`).
pub const META_VLAN_MODE_BIT: usize = 123 + 60;
/// `offsetof(struct ice_buf_hdr, section_entry)`.
pub const BUF_HDR_SIZE: usize = 4;
/// `sizeof(struct ice_section_entry)`.
pub const SECTION_ENTRY_SIZE: usize = 8;

/// A package buffer under construction (`struct ice_buf_build` with
/// `ice_pkg_buf_alloc()`, `ice_pkg_buf_reserve_section()` and
/// `ice_pkg_buf_alloc_section()`): the header and section table, each
/// section's offset aligned to 4.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BufLayout {
    /// Sections reserved and allocated.
    pub count: u16,
    /// `data_end`.
    pub data_end: u16,
}

impl BufLayout {
    /// `ice_pkg_buf_alloc()` + `ice_pkg_buf_reserve_section(count)`.
    #[must_use]
    pub const fn reserve(count: u16) -> Self {
        Self {
            count: 0,
            data_end: (BUF_HDR_SIZE + SECTION_ENTRY_SIZE * count as usize) as u16,
        }
    }
    /// `ice_pkg_buf_alloc_section(size)`: the section's offset, and the
    /// layout after it.
    #[must_use]
    pub const fn alloc(self, size: u16) -> (u16, Self) {
        let off = (self.data_end + 3) & !3;
        (
            off,
            Self {
                count: self.count + 1,
                data_end: off + size,
            },
        )
    }
}

/// Write a section entry and the header for `layout` into `buf`.
fn put_section(buf: &mut [u8], i: usize, ty: u32, off: u16, size: u16) {
    let e = BUF_HDR_SIZE + SECTION_ENTRY_SIZE * i;
    buf[e..e + 4].copy_from_slice(&ty.to_le_bytes());
    buf[e + 4..e + 6].copy_from_slice(&off.to_le_bytes());
    buf[e + 6..e + 8].copy_from_slice(&size.to_le_bytes());
}

fn put_header(buf: &mut [u8], l: BufLayout) {
    buf[0..2].copy_from_slice(&l.count.to_le_bytes());
    buf[2..4].copy_from_slice(&l.data_end.to_le_bytes());
}

/// Bytes of the Upload Section request that are not zero: the buffer
/// header, one section entry and the metadata init section asking for
/// one entry at [`META_VLAN_MODE_ENTRY`]
/// (`ice_pkg_buf_alloc_single_section()` in
/// `ice_pkg_get_supported_vlan_mode()`); the request is a whole
/// [`BUF_SIZE`] buffer.
pub const META_INIT_REQUEST_LEN: usize = 12 + META_INIT_SECTION_SIZE;

/// The non-zero prefix of the Upload Section request.
#[must_use]
pub fn meta_init_request() -> [u8; META_INIT_REQUEST_LEN] {
    let mut b = [0u8; META_INIT_REQUEST_LEN];
    let (off, l) = BufLayout::reserve(1).alloc(META_INIT_SECTION_SIZE as u16);
    put_section(
        &mut b,
        0,
        SID_RXPARSER_METADATA_INIT,
        off,
        META_INIT_SECTION_SIZE as u16,
    );
    put_header(&mut b, l);
    let o = usize::from(off);
    b[o..o + 2].copy_from_slice(&1u16.to_le_bytes());
    b[o + 2..o + 4].copy_from_slice(&META_VLAN_MODE_ENTRY.to_le_bytes());
    b
}

/// `ice_pkg_get_supported_vlan_mode()`'s test on the uploaded buffer:
/// bit [`META_VLAN_MODE_BIT`] of the entry's bitmap, read where the
/// request put the section.
#[must_use]
pub fn pkg_supports_dvm<S: ByteSource + ?Sized>(s: &S) -> bool {
    let bm = 12 + 4;
    s.u8_at(bm + META_VLAN_MODE_BIT / 8) & (1 << (META_VLAN_MODE_BIT % 8)) != 0
}

/// The Upload Section (`0x0C41`) command.
#[must_use]
pub const fn upload_section() -> Desc {
    Desc::direct(opc::UPLOAD_SECTION).reads_buffer()
}

/// The Update Package (`0x0C42`) command (`ice_aq_update_pkg()`).
#[must_use]
pub const fn update_pkg(last: bool) -> Desc {
    let d = Desc::direct(opc::UPDATE_PKG).reads_buffer();
    if last { d.with_p8(0, 1) } else { d }
}

// ---------------------------------------------------------------------------
// The package's hints: DVM/SVM boost TCAM entries
// ---------------------------------------------------------------------------

/// `ICE_PKG_LABEL_SIZE`.
pub const LABEL_NAME_SIZE: usize = 64;
/// `sizeof(struct ice_label)`.
pub const LABEL_SIZE: usize = 2 + LABEL_NAME_SIZE;
/// `sizeof(struct ice_boost_tcam_entry)`: address, reserved, the 40-byte
/// key, hit index group, 43 bytes of bit fields.
pub const BOOST_ENTRY_SIZE: usize = 4 + 40 + 1 + 43;
/// Offset of the key in a boost TCAM entry.
pub const BOOST_KEY_OFFSET: usize = 4;
/// Bytes of the key (`struct ice_boost_key`).
pub const BOOST_KEY_SIZE: usize = 40;
/// `ICE_DVM_MAX_ENTRIES`.
pub const DVM_MAX_ENTRIES: usize = 48;
/// `ICE_DVM_PRE`: entries to enable in DVM.
pub const DVM_PRE: &[u8] = b"BOOST_MAC_VLAN_DVM";
/// `ICE_SVM_PRE`: entries to disable in DVM.
pub const SVM_PRE: &[u8] = b"BOOST_MAC_VLAN_SVM";

/// One DVM hint (`struct ice_dvm_entry` without the cached pointer).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DvmHint {
    /// The boost TCAM address the label names.
    pub boost_addr: u16,
    /// Enable (a DVM label) or disable (an SVM label).
    pub enable: bool,
}

/// Every label of the Rx parser TCAM label sections (`ice_enum_labels()`):
/// `(value, name)` with the name's NUL padding.
pub fn labels(bufs: BufTable<'_>) -> impl Iterator<Item = (u16, &[u8])> + Clone + '_ {
    sections(bufs, SID_LBL_RXPARSER_TMEM).flat_map(|s| {
        let count = if s.len() >= 2 {
            usize::from(u16::from_le_bytes([s[0], s[1]]))
        } else {
            0
        };
        (0..count).map_while(move |i| {
            let o = 2 + i * LABEL_SIZE;
            let l = s.get(o..o + LABEL_SIZE)?;
            Some((u16::from_le_bytes([l[0], l[1]]), &l[2..]))
        })
    })
}

/// `ice_init_pkg_hints()`'s DVM part: the labels starting with
/// [`DVM_PRE`] or [`SVM_PRE`], at most [`DVM_MAX_ENTRIES`].
pub fn dvm_hints(bufs: BufTable<'_>) -> impl Iterator<Item = DvmHint> + Clone + '_ {
    labels(bufs)
        .filter_map(|(v, name)| {
            if name.starts_with(DVM_PRE) {
                Some(DvmHint {
                    boost_addr: v,
                    enable: true,
                })
            } else if name.starts_with(SVM_PRE) {
                Some(DvmHint {
                    boost_addr: v,
                    enable: false,
                })
            } else {
                None
            }
        })
        .take(DVM_MAX_ENTRIES)
}

/// Every entry of the Rx parser boost TCAM sections
/// (`ice_boost_tcam_handler()`).
pub fn boost_entries(bufs: BufTable<'_>) -> impl Iterator<Item = &[u8]> + Clone + '_ {
    sections(bufs, SID_RXPARSER_BOOST_TCAM).flat_map(|s| {
        let count = if s.len() >= 2 {
            usize::from(u16::from_le_bytes([s[0], s[1]]))
        } else {
            0
        };
        (0..count).map_while(move |i| {
            let o = 4 + i * BOOST_ENTRY_SIZE;
            s.get(o..o + BOOST_ENTRY_SIZE)
        })
    })
}

/// `ice_find_boost_entry()`.
#[must_use]
pub fn find_boost_entry(bufs: BufTable<'_>, addr: u16) -> Option<&[u8]> {
    boost_entries(bufs).find(|e| u16::from_le_bytes([e[0], e[1]]) == addr)
}

/// `ICE_DC_KEY`/`ICE_DC_KEYINV`, `ICE_NM_KEY`/`_KEYINV`, `ICE_1_KEY`/`_KEYINV`,
/// `ICE_0_KEY`/`_KEYINV`: the two-bit TCAM encodings.
const DC: (u8, u8) = (1, 1);
const NM: (u8, u8) = (0, 0);
const ONE: (u8, u8) = (0, 1);
const ZERO: (u8, u8) = (1, 0);

/// `ice_gen_key_word()` with every bit valid: the key and key-invert
/// bytes for an 8-bit value, don't-care and never-match masks. `None`
/// when the masks overlap.
#[must_use]
pub const fn gen_key_word(val: u8, dont_care: u8, nvr_mtch: u8) -> Option<(u8, u8)> {
    if (dont_care ^ nvr_mtch) != (dont_care | nvr_mtch) {
        return None;
    }
    let mut key = 0u8;
    let mut inv = 0u8;
    let mut i = 0;
    while i < 8 {
        let bit = 1 << i;
        let (k, n) = if dont_care & bit != 0 {
            DC
        } else if nvr_mtch & bit != 0 {
            NM
        } else if val & bit != 0 {
            ONE
        } else {
            ZERO
        };
        key |= k << i;
        inv |= n << i;
        i += 1;
    }
    Some((key, inv))
}

/// Bytes of one boost TCAM update section (`count`, reserved, one entry).
pub const BOOST_SECTION_SIZE: usize = 4 + BOOST_ENTRY_SIZE;
/// Bytes of the update buffer `ice_upd_dvm_boost_entry()` sends (its
/// `data_end`): two section entries, the Rx and Tx sections.
pub const BOOST_UPDATE_LEN: usize = {
    let (_, l) = BufLayout::reserve(2).alloc(BOOST_SECTION_SIZE as u16);
    let (_, l) = l.alloc(BOOST_SECTION_SIZE as u16);
    l.data_end as usize
};

/// `ice_upd_dvm_boost_entry()`: one buffer with the entry, its key's first
/// byte rewritten all don't-care (enable) or with one never-match bit
/// (disable), in an Rx and a Tx parser boost TCAM section. `None` if
/// `entry` is not a whole entry.
#[must_use]
pub fn boost_update(entry: &[u8], enable: bool) -> Option<[u8; BOOST_UPDATE_LEN]> {
    if entry.len() < BOOST_ENTRY_SIZE {
        return None;
    }
    let mut e = [0u8; BOOST_ENTRY_SIZE];
    e.copy_from_slice(&entry[..BOOST_ENTRY_SIZE]);
    let (dc, nm) = if enable { (0xFF, 0x00) } else { (0xF7, 0x08) };
    let (key, key_inv) = gen_key_word(0, dc, nm)?;
    // ice_set_key(key, sizeof(key), &val, NULL, &dc, &nm, 0, 1)
    e[BOOST_KEY_OFFSET] = key;
    e[BOOST_KEY_OFFSET + BOOST_KEY_SIZE / 2] = key_inv;
    let mut b = [0u8; BOOST_UPDATE_LEN];
    let l = BufLayout::reserve(2);
    let (rx, l) = l.alloc(BOOST_SECTION_SIZE as u16);
    let (tx, l) = l.alloc(BOOST_SECTION_SIZE as u16);
    for (i, (ty, off)) in [(SID_RXPARSER_BOOST_TCAM, rx), (SID_TXPARSER_BOOST_TCAM, tx)]
        .into_iter()
        .enumerate()
    {
        put_section(&mut b, i, ty, off, BOOST_SECTION_SIZE as u16);
        let o = usize::from(off);
        b[o..o + 2].copy_from_slice(&1u16.to_le_bytes());
        b[o + 4..o + 4 + BOOST_ENTRY_SIZE].copy_from_slice(&e);
    }
    put_header(&mut b, l);
    Some(b)
}

const _: () = assert!(BOOST_UPDATE_LEN <= BUF_SIZE);

// ---------------------------------------------------------------------------
// Switch recipes
// ---------------------------------------------------------------------------

/// `ICE_MAX_NUM_RECIPES`.
pub const MAX_NUM_RECIPES: usize = 64;
/// `sizeof(struct ice_aqc_recipe_data_elem)`.
pub const RECIPE_ELEM_SIZE: usize = 64;
/// The Get Recipe buffer: every recipe (`ice_aq_get_recipe()` insists).
pub const GET_RECIPE_LEN: usize = MAX_NUM_RECIPES * RECIPE_ELEM_SIZE;
/// Offset of `content` in a recipe element.
pub const RECIPE_CONTENT: usize = 16;
/// `ICE_AQ_RECIPE_LKUP_IGNORE`.
pub const RECIPE_LKUP_IGNORE: u8 = 1 << 7;
/// `ICE_SW_LKUP_VLAN`.
pub const SW_LKUP_VLAN: u8 = 4;
/// `ICE_SW_LKUP_PROMISC_VLAN`.
pub const SW_LKUP_PROMISC_VLAN: u8 = 9;
/// `ICE_PKT_VLAN_MASK`: STAG, ITAG, EVLAN 0x8100 and 0x9100.
pub const PKT_VLAN_MASK: u16 = (1 << 12) | (1 << 13) | (1 << 14) | (1 << 15);

/// `struct ice_update_recipe_lkup_idx_params`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RecipeUpdate {
    /// The recipe.
    pub rid: u8,
    /// Field vector index to look up.
    pub fv_idx: u8,
    /// Set `ICE_AQ_RECIPE_LKUP_IGNORE`.
    pub ignore_valid: bool,
    /// The mask (when `mask_valid`).
    pub mask: u16,
    /// Replace the mask.
    pub mask_valid: bool,
    /// Which lookup.
    pub lkup_idx: u8,
}

/// `ice_dvm_dflt_recipes[]`.
pub const DVM_DFLT_RECIPES: [RecipeUpdate; 3] = [
    // the outer/single VLAN
    RecipeUpdate {
        rid: SW_LKUP_VLAN,
        fv_idx: 11,
        ignore_valid: true,
        mask: 0,
        mask_valid: false,
        lkup_idx: 1,
    },
    // the VLAN packet flags (0x8100 and 0x88a8)
    RecipeUpdate {
        rid: SW_LKUP_VLAN,
        fv_idx: 1,
        ignore_valid: false,
        mask: PKT_VLAN_MASK,
        mask_valid: true,
        lkup_idx: 2,
    },
    // promiscuous VLAN on the outer/single VLAN
    RecipeUpdate {
        rid: SW_LKUP_PROMISC_VLAN,
        fv_idx: 11,
        ignore_valid: true,
        mask: 0,
        mask_valid: false,
        lkup_idx: 2,
    },
];

/// The Get Recipe (`0x0292`) command for root recipe `rid`.
#[must_use]
pub const fn get_recipe(rid: u8) -> Desc {
    Desc::direct(opc::GET_RECIPE).with_p16(2, rid as u16)
}

/// The Add Recipe (`0x0290`) command for `n` elements.
#[must_use]
pub const fn add_recipe(n: u16) -> Desc {
    Desc::direct(opc::ADD_RECIPE).with_p16(0, n).reads_buffer()
}

/// `ice_update_recipe_lkup_idx()`'s modification of the first element
/// firmware returned: the lookup index (with `LKUP_IGNORE`) and the mask.
/// `None` for a lookup index past the five a recipe has.
#[must_use]
pub fn update_recipe(elem: &[u8], upd: &RecipeUpdate) -> Option<[u8; RECIPE_ELEM_SIZE]> {
    if elem.len() < RECIPE_ELEM_SIZE || upd.lkup_idx >= 5 {
        return None;
    }
    let mut out = [0u8; RECIPE_ELEM_SIZE];
    out.copy_from_slice(&elem[..RECIPE_ELEM_SIZE]);
    let idx = usize::from(upd.lkup_idx);
    // content: rid, lkup_indx[5], mask[5]
    let mut lookup = upd.fv_idx;
    if upd.ignore_valid {
        lookup |= RECIPE_LKUP_IGNORE;
    }
    out[RECIPE_CONTENT + 1 + idx] = lookup;
    if upd.mask_valid {
        let mask = RECIPE_CONTENT + 6 + 2 * idx;
        out[mask..mask + 2].copy_from_slice(&upd.mask.to_le_bytes());
    }
    Some(out)
}

/// A recipe element's lookup `i` and mask `i` (models, tests).
#[must_use]
pub fn recipe_lookup(elem: &[u8], i: usize) -> (u8, u16) {
    let m = RECIPE_CONTENT + 6 + 2 * i;
    (
        elem[RECIPE_CONTENT + 1 + i],
        u16::from_le_bytes([elem[m], elem[m + 1]]),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::ddp::{buf_valid, section};
    use proptest::prelude::*;
    use std::vec;

    #[test]
    fn params_match_linux() {
        assert!(VlanModeParams::DVM.is_valid() && VlanModeParams::SVM.is_valid());
        let b = VlanModeParams::DVM.encode();
        assert_eq!((b[1], b[66], b[69]), (2, 0x1A, 0x10));
        assert_eq!(VlanModeParams::read(&b[..]), VlanModeParams::DVM);
        assert!(
            !VlanModeParams {
                prio_tagging: 5,
                ..VlanModeParams::DVM
            }
            .is_valid()
        );
        let d = set_port_params(true, 0);
        assert_eq!((d.opcode, d.p16(0), d.p8(6)), (0x0203, 4, 4));
    }

    #[test]
    fn meta_init_request_is_one_section() {
        let mut b = vec![0u8; BUF_SIZE];
        b[..META_INIT_REQUEST_LEN].copy_from_slice(&meta_init_request());
        assert!(buf_valid(&b));
        assert_eq!(
            section(&b, 0),
            Some((SID_RXPARSER_METADATA_INIT, 12, META_INIT_SECTION_SIZE))
        );
        assert!(!pkg_supports_dvm(&b[..]));
        b[16 + 22] |= 0x80;
        assert!(pkg_supports_dvm(&b[..]));
    }

    #[test]
    fn key_words_follow_linux() {
        // the example of ice_gen_key_word()'s comment, 6 bits wide
        let (k, inv) = gen_key_word(0b01_0101, 0b00_1100, 0b00_0011).unwrap();
        // bit i: key bit, inv bit: '0'=(1,0) '1'=(0,1) '?'=(1,1) '~'=(0,0)
        assert_eq!(k & 0x3F, 0b00_1100 | 0b10_0000);
        assert_eq!(inv & 0x3F, 0b00_1100 | 0b01_0000);
        assert_eq!(gen_key_word(0, 1, 1), None);
        assert_eq!(gen_key_word(0, 0xFF, 0), Some((0xFF, 0xFF)));
        assert_eq!(gen_key_word(0, 0xF7, 0x08), Some((0xF7, 0xF7)));
    }

    #[test]
    fn boost_update_is_two_sections() {
        let mut entry = [0u8; BOOST_ENTRY_SIZE];
        entry[0..2].copy_from_slice(&0x1234u16.to_le_bytes());
        entry[BOOST_KEY_OFFSET] = 0x55;
        let b = boost_update(&entry, false).unwrap();
        assert_eq!(BOOST_UPDATE_LEN, 204);
        let mut full = vec![0u8; BUF_SIZE];
        full[..b.len()].copy_from_slice(&b);
        assert!(buf_valid(&full));
        let (t0, o0, s0) = section(&full, 0).unwrap();
        let (t1, o1, _) = section(&full, 1).unwrap();
        assert_eq!(
            (t0, t1, s0),
            (SID_RXPARSER_BOOST_TCAM, SID_TXPARSER_BOOST_TCAM, 92)
        );
        assert_eq!(&full[o0..o0 + s0], &full[o1..o1 + s0]);
        assert_eq!(u16::from_le_bytes([full[o0 + 4], full[o0 + 5]]), 0x1234);
        assert_eq!(full[o0 + 4 + BOOST_KEY_OFFSET], 0xF7);
        assert_eq!(boost_update(&entry[..10], true), None);
    }

    #[test]
    fn recipe_updates_follow_linux() {
        let elem = [0u8; RECIPE_ELEM_SIZE];
        let e = update_recipe(&elem, &DVM_DFLT_RECIPES[0]).unwrap();
        assert_eq!(recipe_lookup(&e, 1), (0x0B | 0x80, 0));
        let e = update_recipe(&e, &DVM_DFLT_RECIPES[1]).unwrap();
        assert_eq!(recipe_lookup(&e, 2), (1, 0xF000));
        assert_eq!(
            update_recipe(
                &elem,
                &RecipeUpdate {
                    lkup_idx: 5,
                    ..DVM_DFLT_RECIPES[0]
                }
            ),
            None
        );
    }

    proptest! {
        #[test]
        fn key_words_are_per_bit(val: u8, dc: u8, nm: u8) {
            let nm = nm & !dc;
            let (k, inv) = gen_key_word(val, dc, nm).unwrap();
            for i in 0..8 {
                let pair = ((k >> i) & 1, (inv >> i) & 1);
                let want = if dc >> i & 1 == 1 { DC } else if nm >> i & 1 == 1 { NM }
                    else if val >> i & 1 == 1 { ONE } else { ZERO };
                prop_assert_eq!(pair, want);
            }
        }

        #[test]
        fn recipe_update_changes_one_lookup(elem in proptest::collection::vec(any::<u8>(), RECIPE_ELEM_SIZE), u in 0usize..3) {
            let up = DVM_DFLT_RECIPES[u];
            let e = update_recipe(&elem, &up).unwrap();
            for (i, (a, b)) in elem.iter().zip(e.iter()).enumerate() {
                let li = RECIPE_CONTENT + 1 + usize::from(up.lkup_idx);
                let mi = RECIPE_CONTENT + 6 + 2 * usize::from(up.lkup_idx);
                if i != li && !(up.mask_valid && (i == mi || i == mi + 1)) {
                    prop_assert_eq!(a, b);
                }
            }
        }
    }
}
