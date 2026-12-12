//! Receive steering as firmware commands: NIC receive flow tables, their
//! groups and entries, the root, receive queue tables (RQTs) and the
//! indirect (RSS) TIR (Linux `fs_cmd.c` `mlx5_cmd_create_flow_table()`,
//! `mlx5_cmd_create_flow_group()`, `mlx5_cmd_set_fte()`,
//! `mlx5_cmd_update_root_ft()`; `en/rqt.c`, `en/tir.c`), plus the two
//! tables Linux's Ethernet driver fills them from: the traffic-type
//! classifier rules (`lib/fs_ttc.c` `ttc_rules[]`) and the RSS hash
//! configuration per traffic type (`en/rss.c` `rss_default_config[]`).
//!
//! Only the outer L2–L4 header fields this driver matches on are
//! modelled ([`Match`]); every other match field is left zero, which in
//! a group's criteria means "not matched".

use eth::addr::MacAddr;
use eth::frame::{ETH_P_IP, ETH_P_IPV6};
use eth::ip::{IPPROTO_TCP, IPPROTO_UDP};

use super::commands::Command;
use super::ifc::{
    self, OBJ_ID, create_flow_table, dest_format, flow_context, flow_group, flow_table, fte,
    match_lyr_2_4 as m, opcode, rqtc, tirc,
};
use super::prm::Prm;

/// The outer-header fields a flow group matches on (as criteria: a mask)
/// or a flow entry requires (as a value): `fte_match_set_lyr_2_4`'s
/// `dmac`, `ethertype` and `ip_protocol`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Match {
    /// Destination MAC address.
    pub dmac: [u8; 6],
    /// `ethertype`.
    pub ethertype: u16,
    /// `ip_protocol`.
    pub ip_protocol: u8,
}

impl Match {
    /// Every field zero: a group with these criteria matches everything.
    pub const NONE: Self = Self {
        dmac: [0; 6],
        ethertype: 0,
        ip_protocol: 0,
    };

    /// All bits of the destination MAC (Linux `eth_broadcast_addr(mc_dmac)`).
    pub const FULL_DMAC: Self = Self {
        dmac: [0xff; 6],
        ..Self::NONE
    };

    /// The group bit of the destination MAC (`mc_dmac[0] = 0x01`).
    pub const MULTICAST_BIT: Self = Self {
        dmac: [0x01, 0, 0, 0, 0, 0],
        ..Self::NONE
    };

    /// The value matching destination `mac`.
    #[must_use]
    pub const fn dmac(mac: MacAddr) -> Self {
        Self {
            dmac: mac.0,
            ..Self::NONE
        }
    }

    /// Is every field zero (no outer-header criteria)?
    #[must_use]
    pub fn is_empty(&self) -> bool {
        *self == Self::NONE
    }

    /// Write into an `fte_match_param` at byte `at` (its `outer_headers`).
    pub fn write<P: Prm + ?Sized>(&self, p: &mut P, at: usize) {
        let d = self.dmac;
        m::DMAC_47_16
            .at(at)
            .set(p, u32::from_be_bytes([d[0], d[1], d[2], d[3]]));
        m::DMAC_15_0
            .at(at)
            .set(p, u32::from(u16::from_be_bytes([d[4], d[5]])));
        m::ETHERTYPE.at(at).set(p, u32::from(self.ethertype));
        m::IP_PROTOCOL.at(at).set(p, u32::from(self.ip_protocol));
    }

    /// Read from an `fte_match_param` at byte `at`.
    pub fn read<P: Prm + ?Sized>(p: &P, at: usize) -> Self {
        let hi = m::DMAC_47_16.at(at).get(p).to_be_bytes();
        let lo = (m::DMAC_15_0.at(at).get(p) as u16).to_be_bytes();
        Self {
            dmac: [hi[0], hi[1], hi[2], hi[3], lo[0], lo[1]],
            ethertype: m::ETHERTYPE.at(at).get(p) as u16,
            ip_protocol: m::IP_PROTOCOL.at(at).get(p) as u8,
        }
    }
}

/// Where a flow entry forwards to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dest {
    /// A TIR (`MLX5_IFC_FLOW_DESTINATION_TYPE_TIR`).
    Tir(u32),
    /// Another flow table of a higher level
    /// (`MLX5_IFC_FLOW_DESTINATION_TYPE_FLOW_TABLE`).
    FlowTable(u32),
}

impl Dest {
    /// `(destination_type, destination_id)`.
    #[must_use]
    pub const fn encode(self) -> (u32, u32) {
        match self {
            Self::Tir(n) => (dest_format::TYPE_TIR, n),
            Self::FlowTable(n) => (dest_format::TYPE_FLOW_TABLE, n),
        }
    }

    /// From `(destination_type, destination_id)`.
    #[must_use]
    pub const fn decode(ty: u32, id: u32) -> Option<Self> {
        match ty {
            dest_format::TYPE_TIR => Some(Self::Tir(id)),
            dest_format::TYPE_FLOW_TABLE => Some(Self::FlowTable(id)),
            _ => None,
        }
    }
}

/// CREATE_FLOW_TABLE of a NIC receive table (`mlx5_cmd_create_flow_table()`
/// with the default miss action).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreateFlowTable {
    /// `level`: entries forward only to tables of a higher level.
    pub level: u8,
    /// `log_size`: `1 << log_size` entries.
    pub log_size: u8,
}

impl Command for CreateFlowTable {
    const OPCODE: u16 = opcode::CREATE_FLOW_TABLE;
    /// `table_id`.
    type Output = u32;
    fn in_len(&self) -> usize {
        create_flow_table::LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        let at = create_flow_table::CONTEXT;
        flow_table::TABLE_TYPE.set(p, flow_table::NIC_RX);
        create_flow_table::TABLE_MISS_ACTION
            .at(at)
            .set(p, create_flow_table::MISS_ACTION_DEF);
        create_flow_table::LEVEL
            .at(at)
            .set(p, u32::from(self.level));
        create_flow_table::LOG_SIZE
            .at(at)
            .set(p, u32::from(self.log_size));
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> u32 {
        create_flow_table::OUT_TABLE_ID.get(p)
    }
}

/// DESTROY_FLOW_TABLE.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DestroyFlowTable(pub u32);

impl Command for DestroyFlowTable {
    const OPCODE: u16 = opcode::DESTROY_FLOW_TABLE;
    type Output = ();
    fn in_len(&self) -> usize {
        ifc::FLOW_CMD_LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        flow_table::TABLE_TYPE.set(p, flow_table::NIC_RX);
        flow_table::TABLE_ID.set(p, self.0);
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// SET_FLOW_TABLE_ROOT of the NIC receive namespace
/// (`mlx5_cmd_update_root_ft()`): `Some(table)` makes it the root,
/// `None` disconnects the root.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetFlowTableRoot(pub Option<u32>);

impl Command for SetFlowTableRoot {
    const OPCODE: u16 = opcode::SET_FLOW_TABLE_ROOT;
    type Output = ();
    fn op_mod(&self) -> u16 {
        match self.0 {
            Some(_) => 0,
            None => ifc::set_flow_table_root::OP_MOD_DISCONNECT,
        }
    }
    fn in_len(&self) -> usize {
        ifc::FLOW_CMD_LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        flow_table::TABLE_TYPE.set(p, flow_table::NIC_RX);
        if let Some(t) = self.0 {
            flow_table::TABLE_ID.set(p, t);
        }
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// CREATE_FLOW_GROUP: entries `start..=end` of `table` match on `criteria`
/// (`mlx5_cmd_create_flow_group()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreateFlowGroup {
    /// The table.
    pub table: u32,
    /// `start_flow_index`.
    pub start: u32,
    /// `end_flow_index` (inclusive).
    pub end: u32,
    /// `match_criteria.outer_headers`; [`Match::NONE`] matches everything.
    pub criteria: Match,
}

impl Command for CreateFlowGroup {
    const OPCODE: u16 = opcode::CREATE_FLOW_GROUP;
    /// `group_id`.
    type Output = u32;
    fn in_len(&self) -> usize {
        flow_group::LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        flow_table::TABLE_TYPE.set(p, flow_table::NIC_RX);
        flow_table::TABLE_ID.set(p, self.table);
        flow_group::START_FLOW_INDEX.set(p, self.start);
        flow_group::END_FLOW_INDEX.set(p, self.end);
        if !self.criteria.is_empty() {
            flow_group::MATCH_CRITERIA_ENABLE.set(p, flow_group::MATCH_OUTER_HEADERS);
            self.criteria.write(p, flow_group::MATCH_CRITERIA);
        }
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> u32 {
        flow_group::OUT_GROUP_ID.get(p)
    }
}

/// DESTROY_FLOW_GROUP.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DestroyFlowGroup {
    /// The table.
    pub table: u32,
    /// The group.
    pub group: u32,
}

impl Command for DestroyFlowGroup {
    const OPCODE: u16 = opcode::DESTROY_FLOW_GROUP;
    type Output = ();
    fn in_len(&self) -> usize {
        ifc::FLOW_CMD_LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        flow_table::TABLE_TYPE.set(p, flow_table::NIC_RX);
        flow_table::TABLE_ID.set(p, self.table);
        flow_group::GROUP_ID.set(p, self.group);
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// SET_FLOW_TABLE_ENTRY: entry `index` of `group` forwards what matches
/// `value` to `dest` (`mlx5_cmd_set_fte()` with one destination and
/// `MLX5_FLOW_CONTEXT_ACTION_FWD_DEST`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetFte {
    /// The table.
    pub table: u32,
    /// The group the index lies in.
    pub group: u32,
    /// `flow_index`.
    pub index: u32,
    /// `match_value.outer_headers`.
    pub value: Match,
    /// The destination.
    pub dest: Dest,
}

impl Command for SetFte {
    const OPCODE: u16 = opcode::SET_FLOW_TABLE_ENTRY;
    type Output = ();
    fn in_len(&self) -> usize {
        fte::LEN + dest_format::LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        let fc = fte::FLOW_CONTEXT;
        flow_table::TABLE_TYPE.set(p, flow_table::NIC_RX);
        flow_table::TABLE_ID.set(p, self.table);
        fte::FLOW_INDEX.set(p, self.index);
        flow_context::GROUP_ID.at(fc).set(p, self.group);
        flow_context::ACTION
            .at(fc)
            .set(p, flow_context::ACTION_FWD_DEST);
        flow_context::DESTINATION_LIST_SIZE.at(fc).set(p, 1);
        self.value.write(p, fc + flow_context::MATCH_VALUE);
        let (ty, id) = self.dest.encode();
        let d = fc + flow_context::DESTINATION;
        dest_format::DESTINATION_TYPE.at(d).set(p, ty);
        dest_format::DESTINATION_ID.at(d).set(p, id);
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// DELETE_FLOW_TABLE_ENTRY.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeleteFte {
    /// The table.
    pub table: u32,
    /// `flow_index`.
    pub index: u32,
}

impl Command for DeleteFte {
    const OPCODE: u16 = opcode::DELETE_FLOW_TABLE_ENTRY;
    type Output = ();
    fn in_len(&self) -> usize {
        ifc::FLOW_CMD_LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        flow_table::TABLE_TYPE.set(p, flow_table::NIC_RX);
        flow_table::TABLE_ID.set(p, self.table);
        fte::FLOW_INDEX.set(p, self.index);
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// The RQ an RQT entry names: Linux's default indirection
/// (`ethtool_rxfh_indir_default()`, round robin over the RQs).
#[must_use]
pub fn rqt_entry(rqns: &[u32], index: u32) -> u32 {
    let n = rqns.len() as u32;
    rqns.get(eth::rss::indir_default(index, n) as usize)
        .copied()
        .unwrap_or(0)
}

/// CREATE_RQT of `1 << log_size` entries spread round robin over `rqns`
/// (`mlx5e_rqt_init()` with the default indirection table).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreateRqt<'a> {
    /// The receive queues.
    pub rqns: &'a [u32],
    /// `log2` of the table size.
    pub log_size: u8,
}

impl CreateRqt<'_> {
    /// Entries.
    #[must_use]
    pub const fn size(&self) -> u32 {
        1 << self.log_size
    }
}

impl Command for CreateRqt<'_> {
    const OPCODE: u16 = opcode::CREATE_RQT;
    /// `rqtn`.
    type Output = u32;
    fn in_len(&self) -> usize {
        ifc::CTX + rqtc::RQ_NUM + 4 * self.size() as usize
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        let at = ifc::CTX;
        rqtc::RQT_MAX_SIZE.at(at).set(p, self.size());
        rqtc::RQT_ACTUAL_SIZE.at(at).set(p, self.size());
        for i in 0..self.size() {
            rqtc::RQ_NUM_FLD
                .at(at + rqtc::RQ_NUM + 4 * i as usize)
                .set(p, rqt_entry(self.rqns, i));
        }
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> u32 {
        OBJ_ID.get(p)
    }
}

/// DESTROY_RQT.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DestroyRqt(pub u32);

impl Command for DestroyRqt {
    const OPCODE: u16 = opcode::DESTROY_RQT;
    type Output = ();
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        OBJ_ID.set(p, self.0);
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// What an indirect TIR hashes (`rx_hash_field_selector_outer`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HashFields {
    /// `l3_prot_type`: [`tirc::L3_IPV4`] or [`tirc::L3_IPV6`].
    pub l3: u32,
    /// `l4_prot_type`: [`tirc::L4_TCP`] or [`tirc::L4_UDP`] (ignored
    /// unless the ports are selected).
    pub l4: u32,
    /// `selected_fields`: `MLX5_HASH_FIELD_SEL_*`.
    pub fields: u32,
}

/// `MLX5_HASH_IP`.
pub const HASH_IP: u32 = tirc::SEL_SRC_IP | tirc::SEL_DST_IP;
/// `MLX5_HASH_IP_L4PORTS`.
pub const HASH_IP_L4PORTS: u32 = HASH_IP | tirc::SEL_L4_SPORT | tirc::SEL_L4_DPORT;

/// CREATE_TIR spreading over an RQT by the Toeplitz hash of `hash`
/// (`mlx5e_tir_builder_build_rqt()`, `mlx5e_tir_builder_build_rss()`
/// with `ETH_RSS_HASH_TOP`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreateTirRss {
    /// `indirect_table`.
    pub rqt: u32,
    /// `transport_domain`.
    pub transport_domain: u32,
    /// `rx_hash_toeplitz_key`.
    pub key: [u8; tirc::TOEPLITZ_KEY_LEN],
    /// `rx_hash_field_selector_outer`.
    pub hash: HashFields,
}

impl Command for CreateTirRss {
    const OPCODE: u16 = opcode::CREATE_TIR;
    /// `tirn`.
    type Output = u32;
    fn in_len(&self) -> usize {
        ifc::CREATE_WQ_LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        let at = ifc::CTX;
        tirc::DISP_TYPE.at(at).set(p, tirc::DISP_TYPE_INDIRECT);
        tirc::INDIRECT_TABLE.at(at).set(p, self.rqt);
        tirc::TRANSPORT_DOMAIN.at(at).set(p, self.transport_domain);
        tirc::RX_HASH_FN.at(at).set(p, tirc::RX_HASH_FN_TOEPLITZ);
        for (i, w) in self.key.as_chunks::<4>().0.iter().enumerate() {
            p.set_dword(
                (at + tirc::RX_HASH_TOEPLITZ_KEY) / 4 + i,
                u32::from_be_bytes(*w),
            );
        }
        tirc::OUTER_L3_PROT_TYPE.at(at).set(p, self.hash.l3);
        tirc::OUTER_L4_PROT_TYPE.at(at).set(p, self.hash.l4);
        tirc::OUTER_SELECTED_FIELDS.at(at).set(p, self.hash.fields);
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> u32 {
        OBJ_ID.get(p)
    }
}

/// Linux's traffic types (`enum mlx5_traffic_types`, without IPsec and
/// tunnels): what the traffic-type classifier table tells apart.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TrafficType {
    /// `MLX5_TT_IPV4_TCP`.
    Ipv4Tcp,
    /// `MLX5_TT_IPV6_TCP`.
    Ipv6Tcp,
    /// `MLX5_TT_IPV4_UDP`.
    Ipv4Udp,
    /// `MLX5_TT_IPV6_UDP`.
    Ipv6Udp,
    /// `MLX5_TT_IPV4`.
    Ipv4,
    /// `MLX5_TT_IPV6`.
    Ipv6,
    /// `MLX5_TT_ANY`.
    Any,
}

impl TrafficType {
    /// Every type, in Linux's order (the order of the classifier's entries).
    pub const ALL: [Self; 7] = [
        Self::Ipv4Tcp,
        Self::Ipv6Tcp,
        Self::Ipv4Udp,
        Self::Ipv6Udp,
        Self::Ipv4,
        Self::Ipv6,
        Self::Any,
    ];
    /// The types an RSS TIR serves (all but [`Any`](Self::Any), which
    /// Linux sends to channel 0's direct TIR).
    pub const HASHED: [Self; 6] = [
        Self::Ipv4Tcp,
        Self::Ipv6Tcp,
        Self::Ipv4Udp,
        Self::Ipv6Udp,
        Self::Ipv4,
        Self::Ipv6,
    ];

    /// Index into [`ALL`](Self::ALL).
    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }

    /// `ttc_rules[tt]`: `(ethertype, ip_protocol)`, zero for "any".
    #[must_use]
    pub const fn rule(self) -> (u16, u8) {
        match self {
            Self::Ipv4Tcp => (ETH_P_IP, IPPROTO_TCP),
            Self::Ipv6Tcp => (ETH_P_IPV6, IPPROTO_TCP),
            Self::Ipv4Udp => (ETH_P_IP, IPPROTO_UDP),
            Self::Ipv6Udp => (ETH_P_IPV6, IPPROTO_UDP),
            Self::Ipv4 => (ETH_P_IP, 0),
            Self::Ipv6 => (ETH_P_IPV6, 0),
            Self::Any => (0, 0),
        }
    }

    /// `rss_default_config[tt]`, or `None` for [`Any`](Self::Any).
    #[must_use]
    pub const fn hash(self) -> Option<HashFields> {
        let (l3, l4, fields) = match self {
            Self::Ipv4Tcp => (tirc::L3_IPV4, tirc::L4_TCP, HASH_IP_L4PORTS),
            Self::Ipv6Tcp => (tirc::L3_IPV6, tirc::L4_TCP, HASH_IP_L4PORTS),
            Self::Ipv4Udp => (tirc::L3_IPV4, tirc::L4_UDP, HASH_IP_L4PORTS),
            Self::Ipv6Udp => (tirc::L3_IPV6, tirc::L4_UDP, HASH_IP_L4PORTS),
            Self::Ipv4 => (tirc::L3_IPV4, 0, HASH_IP),
            Self::Ipv6 => (tirc::L3_IPV6, 0, HASH_IP),
            Self::Any => return None,
        };
        Some(HashFields { l3, l4, fields })
    }

    /// The classifier entry's value: the rule as a [`Match`].
    #[must_use]
    pub const fn value(self) -> Match {
        let (ethertype, ip_protocol) = self.rule();
        Match {
            dmac: [0; 6],
            ethertype,
            ip_protocol,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::commands::write_header;
    use crate::wire::prm::Fld;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    fn encoded<C: Command>(c: &C) -> Vec<u8> {
        let mut b = vec![0u8; c.in_len()];
        write_header(b.as_mut_slice(), C::OPCODE, c.op_mod());
        c.encode(b.as_mut_slice());
        b
    }

    #[test]
    fn a_flow_group_puts_its_criteria_at_0x40() {
        let g = CreateFlowGroup {
            table: 7,
            start: 0,
            end: 31,
            criteria: Match::FULL_DMAC,
        };
        let b = encoded(&g);
        assert_eq!(b.len(), 0x400);
        assert_eq!(&b[..2], &[0x09, 0x33]);
        assert_eq!(flow_table::TABLE_ID.get(b.as_slice()), 7);
        assert_eq!(flow_group::END_FLOW_INDEX.get(b.as_slice()), 31);
        assert_eq!(b[0x3f], 1, "match_criteria_enable = outer headers");
        // outer_headers.dmac_47_16 is bit 0x40 of the match parameters
        assert_eq!(&b[0x48..0x4e], &[0xff; 6]);
        let none = CreateFlowGroup {
            criteria: Match::NONE,
            ..g
        };
        assert_eq!(encoded(&none)[0x3f], 0);
    }

    #[test]
    fn a_flow_entry_carries_its_value_and_destination() {
        let mac = MacAddr([0x00, 0x02, 0xc9, 0x12, 0x34, 0x56]);
        let e = SetFte {
            table: 3,
            group: 9,
            index: 2,
            value: Match::dmac(mac),
            dest: Dest::Tir(0x77),
        };
        let b = encoded(&e);
        assert_eq!(b.len(), 0x348);
        // flow_context at 0x40: group_id, action, destination_list_size
        assert_eq!(&b[0x44..0x48], &9u32.to_be_bytes());
        assert_eq!(&b[0x4e..0x50], &4u16.to_be_bytes());
        assert_eq!(&b[0x51..0x54], &[0, 0, 1]);
        // match_value at 0x80: dmac at +8
        assert_eq!(&b[0x88..0x8e], &mac.0);
        assert_eq!(Match::read(b.as_slice(), 0x80), Match::dmac(mac));
        // destination[0] at 0x340
        assert_eq!(&b[0x340..0x344], &[2, 0, 0, 0x77]);
    }

    #[test]
    fn root_and_table_commands() {
        let b = encoded(&CreateFlowTable {
            level: 1,
            log_size: 5,
        });
        assert_eq!(b.len(), 0x40);
        assert_eq!((b[0x19], b[0x1b]), (1, 5));
        let r = encoded(&SetFlowTableRoot(Some(0x12)));
        assert_eq!(&r[0x14..0x18], &[0, 0, 0, 0x12]);
        let d = SetFlowTableRoot(None);
        assert_eq!(d.op_mod(), 1);
    }

    #[test]
    fn an_rss_tir_carries_key_and_selector() {
        let t = CreateTirRss {
            rqt: 5,
            transport_domain: 6,
            key: eth::rss::MS_KEY,
            hash: TrafficType::Ipv4Tcp.hash().unwrap(),
        };
        let b = encoded(&t);
        let c = ifc::CTX;
        assert_eq!(
            tirc::DISP_TYPE.at(c).get(b.as_slice()),
            tirc::DISP_TYPE_INDIRECT
        );
        assert_eq!(tirc::INDIRECT_TABLE.at(c).get(b.as_slice()), 5);
        assert_eq!(&b[c + 0x28..c + 0x50], &eth::rss::MS_KEY);
        assert_eq!(
            tirc::OUTER_SELECTED_FIELDS.at(c).get(b.as_slice()),
            HASH_IP_L4PORTS
        );
        assert_eq!(tirc::OUTER_L4_PROT_TYPE.at(c).get(b.as_slice()), 0);
    }

    #[test]
    fn an_rqt_spreads_round_robin() {
        let rqns = [10, 11, 12];
        let c = CreateRqt {
            rqns: &rqns,
            log_size: 3,
        };
        let b = encoded(&c);
        assert_eq!(b.len(), 0x110 + 32);
        let at = |i: usize| Fld::new(0x08, 0x18).at(0x110 + 4 * i).get(b.as_slice());
        assert_eq!(
            (0..8).map(at).collect::<Vec<_>>(),
            [10, 11, 12, 10, 11, 12, 10, 11]
        );
        assert_eq!(rqtc::RQT_ACTUAL_SIZE.at(0x20).get(b.as_slice()), 8);
    }

    #[test]
    fn traffic_types_follow_linux_tables() {
        assert_eq!(TrafficType::Ipv6Udp.rule(), (0x86dd, 17));
        assert_eq!(TrafficType::Any.hash(), None);
        assert_eq!(TrafficType::Ipv4.hash().unwrap().fields, HASH_IP);
        for (i, t) in TrafficType::ALL.iter().enumerate() {
            assert_eq!(t.index(), i);
        }
    }

    proptest! {
        #[test]
        fn match_round_trips(dmac: [u8; 6], ethertype: u16, ip_protocol: u8, at in 0usize..4) {
            let m = Match { dmac, ethertype, ip_protocol };
            let mut b = vec![0u8; 0x400];
            m.write(b.as_mut_slice(), at * 0x40);
            prop_assert_eq!(Match::read(b.as_slice(), at * 0x40), m);
        }

        #[test]
        fn dest_round_trips(tir: bool, id in 0u32..0x100_0000) {
            let d = if tir { Dest::Tir(id) } else { Dest::FlowTable(id) };
            let (ty, n) = d.encode();
            prop_assert_eq!(Dest::decode(ty, n), Some(d));
        }

        #[test]
        fn rqt_entries_name_a_queue(n in 1usize..16, i: u32) {
            let rqns: Vec<u32> = (0..n as u32).map(|k| 100 + k).collect();
            prop_assert!(rqns.contains(&rqt_entry(&rqns, i)));
        }
    }
}
