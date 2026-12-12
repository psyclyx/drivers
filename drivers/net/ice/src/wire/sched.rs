//! The Tx scheduler, as data (Linux `ice_sched.c`: `ice_sched_query_res_alloc()`,
//! `ice_sched_init_port()`, `ice_sched_rm_dflt_nodes()`,
//! `ice_sched_get_qgrp_layer()`, `ice_sched_get_vsi_layer()`,
//! `ice_sched_calc_vsi_support_nodes()`, `ice_sched_calc_vsi_child_nodes()`,
//! `ice_sched_add_elems()`; `ice_adminq_cmd.h` `struct ice_aqc_txsched_elem*`,
//! `struct ice_aqc_query_txsched_res_resp`).
//!
//! Firmware owns the tree; the driver only needs the shape. A port's
//! default topology is one branch per TC from the root down to a leaf;
//! the driver removes the default nodes below the TC, then hangs each VSI
//! off its TC through one node per layer down to the queue-group layer,
//! and each LAN queue is a leaf added there by Add Tx LAN Queues. The
//! functions here compute which layers and how many nodes; the controller
//! sends the commands.

use hw::ByteSource;

/// `ICE_AQC_TOPO_MAX_LEVEL_NUM`.
pub const MAX_LAYERS: usize = 9;
/// `ICE_TXSCHED_MAX_BRANCHES` (`ICE_MAX_TRAFFIC_CLASS`).
pub const MAX_BRANCHES: usize = 8;
/// `ICE_QGRP_LAYER_OFFSET`.
pub const QGRP_LAYER_OFFSET: u8 = 2;
/// `ICE_VSI_LAYER_OFFSET`.
pub const VSI_LAYER_OFFSET: u8 = 4;
/// `ICE_SCHED_9_LAYERS`.
pub const LAYERS_9: u16 = 9;
/// `ICE_SCHED_5_LAYERS`.
pub const LAYERS_5: u16 = 5;
/// `ICE_SCHED_DFLT_RL_PROF_ID`.
pub const DFLT_RL_PROF_ID: u16 = 0;
/// `ICE_SCHED_DFLT_BW_WT`.
pub const DFLT_BW_WT: u16 = 4;
/// Bytes of one element (`struct ice_aqc_txsched_elem_data`).
pub const ELEM_DATA_SIZE: usize = 24;
/// Bytes of the inner `struct ice_aqc_txsched_elem`.
pub const ELEM_SIZE: usize = 16;
/// Bytes of a group header (`struct ice_aqc_txsched_topo_grp_info_hdr`).
pub const GRP_HDR_SIZE: usize = 8;
/// Bytes of one branch of the default topology (`struct ice_aqc_get_topo_elem`).
pub const BRANCH_SIZE: usize = GRP_HDR_SIZE + MAX_LAYERS * ELEM_DATA_SIZE;
/// Bytes of the Query Scheduler Resources response.
pub const QUERY_RES_SIZE: usize = 32 + MAX_LAYERS * 32;

/// Element types (`ICE_AQC_ELEM_TYPE_*`).
pub mod elem_type {
    /// Undefined.
    pub const UNDEFINED: u8 = 0;
    /// The port's root.
    pub const ROOT_PORT: u8 = 1;
    /// A traffic class.
    pub const TC: u8 = 2;
    /// A generic scheduling element.
    pub const SE_GENERIC: u8 = 3;
    /// The software entry point.
    pub const ENTRY_POINT: u8 = 4;
    /// A leaf (a queue).
    pub const LEAF: u8 = 5;
    /// A padded element.
    pub const SE_PADDED: u8 = 6;
}

/// `ICE_AQC_ELEM_VALID_GENERIC | _CIR | _EIR`.
pub const VALID_GENERIC_CIR_EIR: u8 = 0b111;

/// `struct ice_aqc_txsched_elem`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Elem {
    /// `ICE_AQC_ELEM_TYPE_*`.
    pub elem_type: u8,
    /// `ICE_AQC_ELEM_VALID_*`.
    pub valid_sections: u8,
    /// Mode, priority, strict/WFQ, adjustment.
    pub generic: u8,
    /// Flags (suspend).
    pub flags: u8,
    /// Committed rate profile.
    pub cir_profile: u16,
    /// Committed rate weight.
    pub cir_alloc: u16,
    /// Excess rate profile.
    pub eir_profile: u16,
    /// Excess rate weight.
    pub eir_alloc: u16,
    /// Shared rate limit profile.
    pub srl_id: u16,
}

impl Elem {
    /// What `ice_sched_add_elems()` and `ice_ena_vsi_txq()` send: the
    /// generic, CIR and EIR sections valid, default profile, weight 4.
    #[must_use]
    pub const fn default_bw(elem_type: u8) -> Self {
        Self {
            elem_type,
            valid_sections: VALID_GENERIC_CIR_EIR,
            generic: 0,
            flags: 0,
            cir_profile: DFLT_RL_PROF_ID,
            cir_alloc: DFLT_BW_WT,
            eir_profile: DFLT_RL_PROF_ID,
            eir_alloc: DFLT_BW_WT,
            srl_id: 0,
        }
    }

    /// The 16 wire bytes.
    #[must_use]
    pub fn encode(&self) -> [u8; ELEM_SIZE] {
        let mut b = [0u8; ELEM_SIZE];
        b[0] = self.elem_type;
        b[1] = self.valid_sections;
        b[2] = self.generic;
        b[3] = self.flags;
        b[4..6].copy_from_slice(&self.cir_profile.to_le_bytes());
        b[6..8].copy_from_slice(&self.cir_alloc.to_le_bytes());
        b[8..10].copy_from_slice(&self.eir_profile.to_le_bytes());
        b[10..12].copy_from_slice(&self.eir_alloc.to_le_bytes());
        b[12..14].copy_from_slice(&self.srl_id.to_le_bytes());
        b
    }

    /// From 16 bytes at `off`.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S, off: usize) -> Self {
        Self {
            elem_type: src.u8_at(off),
            valid_sections: src.u8_at(off + 1),
            generic: src.u8_at(off + 2),
            flags: src.u8_at(off + 3),
            cir_profile: src.u16_at(off + 4),
            cir_alloc: src.u16_at(off + 6),
            eir_profile: src.u16_at(off + 8),
            eir_alloc: src.u16_at(off + 10),
            srl_id: src.u16_at(off + 12),
        }
    }
}

/// `struct ice_aqc_txsched_elem_data`: a node with its parent.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Node {
    /// Parent's TEID.
    pub parent_teid: u32,
    /// This node's TEID.
    pub node_teid: u32,
    /// The element.
    pub data: Elem,
}

impl Node {
    /// The 24 wire bytes.
    #[must_use]
    pub fn encode(&self) -> [u8; ELEM_DATA_SIZE] {
        let mut b = [0u8; ELEM_DATA_SIZE];
        b[0..4].copy_from_slice(&self.parent_teid.to_le_bytes());
        b[4..8].copy_from_slice(&self.node_teid.to_le_bytes());
        b[8..24].copy_from_slice(&self.data.encode());
        b
    }
    /// From 24 bytes at `off`.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S, off: usize) -> Self {
        Self {
            parent_teid: src.u32_at(off),
            node_teid: src.u32_at(off + 4),
            data: Elem::read(src, off + 8),
        }
    }
}

/// An Add Scheduler Elements (`0x0401`) buffer for one generic node under
/// `parent` (`ice_sched_add_elems()` with `num_nodes = 1`).
#[must_use]
pub fn add_elem(parent: u32) -> [u8; GRP_HDR_SIZE + ELEM_DATA_SIZE] {
    let mut b = [0u8; GRP_HDR_SIZE + ELEM_DATA_SIZE];
    b[0..4].copy_from_slice(&parent.to_le_bytes());
    b[4..6].copy_from_slice(&1u16.to_le_bytes());
    let n = Node {
        parent_teid: parent,
        node_teid: 0,
        data: Elem::default_bw(elem_type::SE_GENERIC),
    };
    b[GRP_HDR_SIZE..].copy_from_slice(&n.encode());
    b
}

/// A Delete Scheduler Elements (`0x040F`) buffer for one node
/// (`ice_sched_remove_elems()`).
#[must_use]
pub fn delete_elem(parent: u32, teid: u32) -> [u8; GRP_HDR_SIZE + 4] {
    let mut b = [0u8; GRP_HDR_SIZE + 4];
    b[0..4].copy_from_slice(&parent.to_le_bytes());
    b[4..6].copy_from_slice(&1u16.to_le_bytes());
    b[8..12].copy_from_slice(&teid.to_le_bytes());
    b
}

/// The Query Scheduler Resources (`0x0412`) answer that matters
/// (`ice_sched_query_res_alloc()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Resources {
    /// `logical_levels`: the layers the driver addresses.
    pub layers: u16,
    /// `phys_levels`.
    pub phys_layers: u16,
    /// `flattening_bitmap`.
    pub flattened: u8,
    /// `max_pf_cgds`.
    pub max_cgds: u8,
    /// `max_children[i]`: how many children a layer-`i` node may have
    /// (the next layer's `max_sibl_grp_sz`).
    pub max_children: [u16; MAX_LAYERS],
}

impl Resources {
    /// Decode the response (generic properties, then nine layers of 32 bytes).
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S) -> Self {
        let mut r = Self {
            phys_layers: src.u16_at(0),
            layers: src.u16_at(2),
            flattened: src.u8_at(4),
            max_cgds: src.u8_at(6),
            max_children: [0; MAX_LAYERS],
        };
        let n = usize::from(r.layers).min(MAX_LAYERS);
        for (i, m) in r
            .max_children
            .iter_mut()
            .enumerate()
            .take(n.saturating_sub(1))
        {
            // linux: max_children[i] = layer_props[i + 1].max_sibl_grp_sz
            *m = src.u16_at(32 + (i + 1) * 32 + 10);
        }
        r
    }

    /// `ice_sched_get_qgrp_layer()`: `layers - 2`.
    #[must_use]
    pub const fn qgrp_layer(&self) -> Option<u8> {
        qgrp_layer(self.layers)
    }
}

/// `ice_sched_get_qgrp_layer()`; `None` for a tree too shallow to have one.
#[must_use]
pub const fn qgrp_layer(layers: u16) -> Option<u8> {
    if layers < QGRP_LAYER_OFFSET as u16 || layers > MAX_LAYERS as u16 {
        None
    } else {
        Some((layers - QGRP_LAYER_OFFSET as u16) as u8)
    }
}

/// `ice_sched_get_vsi_layer()`: 9 layers → 5 (`layers - 4`), 5 layers →
/// the queue-group layer, otherwise the software entry point.
#[must_use]
pub const fn vsi_layer(layers: u16, sw_entry: u8) -> u8 {
    if layers == LAYERS_9 {
        (layers - VSI_LAYER_OFFSET as u16) as u8
    } else if layers == LAYERS_5 {
        (layers - QGRP_LAYER_OFFSET as u16) as u8
    } else {
        sw_entry
    }
}

/// `ice_sched_calc_vsi_child_nodes()`: nodes needed per layer from the
/// queue-group layer up to (not including) the VSI layer for `qs` queues,
/// each layer `ceil(below / max_children)` and at least one.
#[must_use]
pub fn vsi_child_nodes(
    qs: u16,
    max_children: &[u16; MAX_LAYERS],
    qgl: u8,
    vsil: u8,
) -> [u16; MAX_LAYERS] {
    let mut n = [0u16; MAX_LAYERS];
    let mut num = qs;
    let mut i = qgl.min(MAX_LAYERS as u8 - 1);
    while i > vsil {
        let m = max_children[usize::from(i)];
        num = if m == 0 { num } else { num.div_ceil(m) };
        n[usize::from(i)] = num.max(1);
        i -= 1;
    }
    n
}

/// A port's default topology as Get Default Topology (`0x0400`) reports
/// its first branch (`ice_sched_init_port()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DefaultTopology {
    /// Branches reported (1..=8).
    pub branches: u8,
    /// Nodes of the first branch, root first.
    pub nodes: [Node; MAX_LAYERS],
    /// How many.
    pub len: usize,
    /// The layer of the `ENTRY_POINT` element (`hw->sw_entry_point_layer`);
    /// 0 if none.
    pub sw_entry_layer: u8,
}

/// Why a default topology was refused (`ice_sched_init_port()`: `-EINVAL`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TopoError {
    /// `num_branches` outside 1..=8.
    Branches(u8),
    /// `num_elems` outside 1..=9.
    Elems(u16),
}

impl DefaultTopology {
    /// Decode a response holding `branches` branches.
    pub fn read<S: ByteSource + ?Sized>(src: &S, branches: u8) -> Result<Self, TopoError> {
        if branches < 1 || usize::from(branches) > MAX_BRANCHES {
            return Err(TopoError::Branches(branches));
        }
        let n = src.u16_at(4);
        if n < 1 || usize::from(n) > MAX_LAYERS {
            return Err(TopoError::Elems(n));
        }
        let mut t = Self {
            branches,
            len: usize::from(n),
            ..Self::default()
        };
        for j in 0..t.len {
            t.nodes[j] = Node::read(src, GRP_HDR_SIZE + j * ELEM_DATA_SIZE);
            if j > 0 && t.nodes[j].data.elem_type == elem_type::ENTRY_POINT {
                t.sw_entry_layer = j as u8;
            }
        }
        Ok(t)
    }

    /// The root.
    #[must_use]
    pub const fn root(&self) -> Node {
        self.nodes[0]
    }

    /// The TC node of the first branch (TC 0): the first `TC` element.
    #[must_use]
    pub fn tc0(&self) -> Option<(u8, Node)> {
        self.nodes[..self.len]
            .iter()
            .enumerate()
            .find(|(_, n)| n.data.elem_type == elem_type::TC)
            .map(|(i, n)| (i as u8, *n))
    }

    /// `ice_sched_rm_dflt_nodes()`: which default nodes to delete, as
    /// `(parent, teid)` in the order Linux sends Delete Scheduler Elements:
    /// the default leaf first (`ice_rm_dflt_leaf_node()`), then, bottom up,
    /// every node of the first subtree at or below the software entry
    /// point that is not a root, TC or leaf (`ice_free_sched_node()` frees
    /// children first).
    #[must_use]
    pub fn removals(&self) -> ([(u32, u32); MAX_LAYERS], usize) {
        let mut out = [(0u32, 0u32); MAX_LAYERS];
        let mut k = 0;
        let mut len = self.len;
        let last = self.nodes[len - 1];
        if len > 1 && last.data.elem_type == elem_type::LEAF {
            out[k] = (last.parent_teid, last.node_teid);
            k += 1;
            len -= 1;
        }
        let first = (0..len).find(|&j| {
            j >= usize::from(self.sw_entry_layer)
                && !matches!(
                    self.nodes[j].data.elem_type,
                    elem_type::TC | elem_type::ROOT_PORT
                )
        });
        if let Some(first) = first {
            for j in (first..len).rev() {
                let n = self.nodes[j];
                // linux: ice_free_sched_node() never deletes a leaf, TC or root
                if !matches!(
                    n.data.elem_type,
                    elem_type::LEAF | elem_type::TC | elem_type::ROOT_PORT
                ) {
                    out[k] = (n.parent_teid, n.node_teid);
                    k += 1;
                }
            }
        }
        (out, k)
    }
}

/// The Get Default Topology (`0x0400`) command for logical port `lport`.
#[must_use]
pub const fn get_dflt_topo(lport: u8) -> crate::wire::aq::Desc {
    crate::wire::aq::Desc::direct(crate::wire::aq::opc::GET_DFLT_TOPO).with_p8(0, lport)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    fn e810_default() -> Vec<u8> {
        // root(0) - TC(1) - gen(2..=4) - entry(5)? E810 reports 9 layers
        // with the entry point at layer 2 in the common configuration.
        let types = [
            elem_type::ROOT_PORT,
            elem_type::TC,
            elem_type::ENTRY_POINT,
            elem_type::SE_GENERIC,
            elem_type::SE_GENERIC,
            elem_type::SE_GENERIC,
            elem_type::SE_GENERIC,
            elem_type::SE_GENERIC,
            elem_type::LEAF,
        ];
        let mut b = Vec::new();
        b.extend_from_slice(&0u32.to_le_bytes());
        b.extend_from_slice(&9u16.to_le_bytes());
        b.extend_from_slice(&0u16.to_le_bytes());
        for (j, t) in types.iter().enumerate() {
            let n = Node {
                parent_teid: if j == 0 {
                    0xFFFF_FFFF
                } else {
                    100 + j as u32 - 1
                },
                node_teid: 100 + j as u32,
                data: Elem {
                    elem_type: *t,
                    ..Elem::default()
                },
            };
            b.extend_from_slice(&n.encode());
        }
        b
    }

    #[test]
    fn layers_follow_linux() {
        assert_eq!(qgrp_layer(9), Some(7));
        assert_eq!(vsi_layer(9, 2), 5);
        assert_eq!(vsi_layer(5, 2), 3);
        assert_eq!(vsi_layer(7, 2), 2);
        let mut max = [0u16; MAX_LAYERS];
        max[7] = 8;
        max[6] = 8;
        let n = vsi_child_nodes(20, &max, 7, 5);
        assert_eq!((n[7], n[6], n[5]), (3, 1, 0));
    }

    #[test]
    fn default_topology_and_its_removal() {
        let t = DefaultTopology::read(&e810_default()[..], 1).unwrap();
        assert_eq!((t.len, t.sw_entry_layer), (9, 2));
        assert_eq!(t.tc0().unwrap().1.node_teid, 101);
        let (r, k) = t.removals();
        // leaf first, then layers 7..=2 bottom up
        assert_eq!(k, 7);
        assert_eq!(r[0], (107, 108));
        assert_eq!(r[1], (106, 107));
        assert_eq!(r[6], (101, 102));
        assert_eq!(
            DefaultTopology::read(&e810_default()[..], 0),
            Err(TopoError::Branches(0))
        );
    }

    #[test]
    fn add_elem_buffer_layout() {
        let b = add_elem(0x1234);
        assert_eq!(&b[0..6], &[0x34, 0x12, 0, 0, 1, 0]);
        let n = Node::read(&b[..], GRP_HDR_SIZE);
        assert_eq!(n.data, Elem::default_bw(elem_type::SE_GENERIC));
        assert_eq!(n.parent_teid, 0x1234);
    }

    proptest! {
        #[test]
        fn nodes_roundtrip(p: u32, t: u32, ty: u8, v: u8, g: u8, f: u8, a: [u16; 5]) {
            let n = Node { parent_teid: p, node_teid: t, data: Elem { elem_type: ty, valid_sections: v, generic: g, flags: f,
                cir_profile: a[0], cir_alloc: a[1], eir_profile: a[2], eir_alloc: a[3], srl_id: a[4] } };
            prop_assert_eq!(Node::read(&n.encode()[..], 0), n);
        }

        /// Every layer between the VSI and queue-group layers gets at
        /// least one node and enough to hold the layer below.
        #[test]
        fn child_nodes_hold_their_queues(qs in 1u16..2048, max in proptest::array::uniform9(1u16..64)) {
            let n = vsi_child_nodes(qs, &max, 7, 5);
            let mut below = u32::from(qs);
            for i in (6..=7).rev() {
                prop_assert!(n[i] >= 1);
                prop_assert!(u32::from(n[i]) * u32::from(max[i]) >= below);
                below = u32::from(n[i]);
            }
            prop_assert_eq!(n[5], 0);
        }

        #[test]
        fn arbitrary_topologies_never_panic(bytes in proptest::collection::vec(any::<u8>(), BRANCH_SIZE..BRANCH_SIZE + 8), br: u8) {
            if let Ok(t) = DefaultTopology::read(&bytes[..], br) {
                let (_, k) = t.removals();
                prop_assert!(k <= t.len);
            }
        }
    }
}
