//! Receive steering: what makes the device deliver a frame from the wire
//! to a receive queue. A TIR alone receives nothing; the NIC receive
//! namespace's root flow table must forward to it. This module builds
//! Linux's basic Ethernet steering (`en_fs.c`, `lib/fs_ttc.c`, `en/rqt.c`,
//! `en/rss.c`) out of the commands in [`wire::steering`](crate::wire::steering):
//!
//! ```text
//! root ─▶ L2 table (level 0)            ─▶ TTC table (level 1)                ─▶ TIRs
//!         full DMAC: own MAC, broadcast,     ethertype + ip_protocol: TCP/UDP     RSS TIR per type
//!                    multicast list          ethertype: IPv4 / IPv6               (or one direct TIR)
//!         DMAC group bit: allmulti           any: everything else                 channel 0's direct TIR
//! ```
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::create_rqt`] | `mlx5e_rqt_init()` with `ethtool_rxfh_indir_default()` |
//! | [`Controller::create_rss_tirs`] | `mlx5e_rss_create_tirs()`: one indirect TIR per traffic type, `rss_default_config[]` |
//! | [`Controller::create_rx_steering`] | `mlx5e_create_ttc_table()`, `mlx5e_create_l2_table()` and its groups, `mlx5e_add_l2_flow_rule()` for the netdev address and broadcast; the root is set as `fs_core` sets it for the lowest-level table |
//! | [`Controller::add_l2_address`] / [`remove_l2_address`](Controller::remove_l2_address) | `mlx5e_handle_netdev_addr()` (`MLX5E_FULLMATCH` rules) |
//! | [`Controller::set_allmulti`] | `MLX5E_ALLMULTI` in `mlx5e_fs_set_rx_mode_work()` |
//! | [`Controller::destroy_rx_steering`] | `mlx5e_destroy_flow_steering()` |
//!
//! Not built: Linux's VLAN table in front of the L2 table (so tagged and
//! untagged frames are steered alike), the promiscuous table, the inner
//! (tunnel) classifier, aRFS, ethtool rules and IPsec types. Every
//! object is a plain number in [`RxSteering`], [`RssTirs`] or the caller's
//! hands.

use eth::addr::MacAddr;
use hw::{DmaBuffer, Hal, Mmio};

use crate::ctrl::{Controller, EthResources};
use crate::error::{Invalid, Result, Wait};
use crate::pages::PagePool;
use crate::wire::commands::Command;
use crate::wire::ifc::tirc;
use crate::wire::steering::{
    CreateFlowGroup, CreateFlowTable, CreateRqt, CreateTirRss, DeleteFte, Dest, DestroyFlowGroup,
    DestroyFlowTable, DestroyRqt, Match, SetFlowTableRoot, SetFte, TrafficType,
};

/// The L2 table's level (Linux `MLX5E_L2_FT_LEVEL` within its priority).
pub const L2_LEVEL: u8 = 0;
/// The classifier's level: above the L2 table it is forwarded to from.
pub const TTC_LEVEL: u8 = 1;
/// Full-match entries of the L2 table: the netdev address, broadcast and
/// up to 30 more (Linux sizes this group `BIT(15)`).
pub const L2_ADDRESSES: u32 = 32;
/// Entries of the L2 table (`1 << L2_LOG_SIZE`): the full-match group,
/// then the allmulti entry.
pub const L2_LOG_SIZE: u8 = 6;
const ALLMULTI_INDEX: u32 = L2_ADDRESSES;
/// Entries of the classifier (`1 << TTC_LOG_SIZE`): an L4 group of 8
/// (Linux `BIT(3)`), an L3 group of 2 and the catch-all.
pub const TTC_LOG_SIZE: u8 = 4;
const TTC_L4: (u32, u32) = (0, 7);
const TTC_L3: (u32, u32) = (8, 9);
const TTC_ANY: (u32, u32) = (10, 10);

/// The TIR each traffic type goes to, indexed by
/// [`TrafficType::index`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TtcDests(pub [u32; 7]);

impl TtcDests {
    /// Everything to one TIR (a single queue).
    #[must_use]
    pub const fn direct(tir: u32) -> Self {
        Self([tir; 7])
    }
    /// The hashed types to their RSS TIRs, the rest to `any` (Linux:
    /// channel 0's direct TIR).
    #[must_use]
    pub const fn rss(tirs: &RssTirs, any: u32) -> Self {
        let t = tirs.0;
        Self([t[0], t[1], t[2], t[3], t[4], t[5], any])
    }
    /// The TIR for `tt`.
    #[must_use]
    pub const fn get(&self, tt: TrafficType) -> u32 {
        self.0[tt.index()]
    }
}

/// One indirect TIR per hashed traffic type, indexed as
/// [`TrafficType::HASHED`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RssTirs(pub [u32; 6]);

/// A flow table and its groups, as numbers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FlowTable<const G: usize> {
    /// `table_id`.
    pub id: u32,
    /// `group_id`s, in index order.
    pub groups: [u32; G],
}

/// The steering [`create_rx_steering`](Controller::create_rx_steering)
/// built: plain numbers and which L2 entries are in use.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxSteering {
    /// The L2 table: full-match group, allmulti group.
    pub l2: FlowTable<2>,
    /// The traffic-type classifier: L4, L3, any.
    pub ttc: FlowTable<3>,
    /// Bit `i`: full-match entry `i` is set.
    used: u32,
    /// Bit `i`: classifier entry `i` is set.
    ttc_used: u32,
    allmulti: bool,
    /// Tables made (bit 0 the classifier, bit 1 the L2 table) and groups
    /// made: a partial build is undone from these.
    tables: u8,
    l2_groups: u8,
    ttc_groups: u8,
}

impl RxSteering {
    /// L2 full-match entries in use.
    #[must_use]
    pub const fn addresses(&self) -> u32 {
        self.used.count_ones()
    }
    /// Is every multicast frame accepted?
    #[must_use]
    pub const fn allmulti(&self) -> bool {
        self.allmulti
    }
}

impl<M: Mmio, D: DmaBuffer, P: PagePool> Controller<M, D, P> {
    /// An RQT of `1 << log_size` entries spread round robin over `rqns`
    /// (`mlx5e_rqt_init()`).
    pub async fn create_rqt<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        rqns: &[u32],
        log_size: u8,
    ) -> Result<u32> {
        self.require_init()?;
        // 2^8 entries fit the mailbox blocks of one slot many times over;
        // Linux's default is far below (`MLX5E_INDIR_RQT_SIZE`).
        if rqns.is_empty() || log_size > 8 || (1usize << log_size) < rqns.len() {
            return Err(Invalid::Rqt {
                queues: rqns.len(),
                log: log_size,
            }
            .into());
        }
        self.exec(hal, &CreateRqt { rqns, log_size }).await
    }

    /// DESTROY_RQT.
    pub async fn destroy_rqt<H: Hal + ?Sized>(&mut self, hal: &H, rqt: u32) -> Result<()> {
        self.exec(hal, &DestroyRqt(rqt)).await
    }

    /// One indirect TIR per hashed traffic type over `rqt`, hashing with
    /// the Toeplitz function under `key` the fields Linux's
    /// `rss_default_config[]` selects (`mlx5e_rss_create_tirs()`). Undone
    /// on failure.
    pub async fn create_rss_tirs<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        res: &EthResources,
        rqt: u32,
        key: &[u8; tirc::TOEPLITZ_KEY_LEN],
    ) -> Result<RssTirs> {
        self.require_init()?;
        let mut tirs = [0u32; 6];
        for (i, tt) in TrafficType::HASHED.iter().enumerate() {
            let Some(hash) = tt.hash() else { continue };
            let cmd = CreateTirRss {
                rqt,
                transport_domain: res.td,
                key: *key,
                hash,
            };
            match self.exec(hal, &cmd).await {
                Ok(t) => tirs[i] = t,
                Err(e) => {
                    for t in &tirs[..i] {
                        let r = self.destroy_tir(hal, *t).await;
                        hw::ignore(hal, teardown(crate::wire::ifc::opcode::DESTROY_TIR), r);
                    }
                    return Err(e);
                }
            }
        }
        Ok(RssTirs(tirs))
    }

    /// Destroy what [`create_rss_tirs`](Self::create_rss_tirs) made; the
    /// first failure is returned after every TIR was tried.
    pub async fn destroy_rss_tirs<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        tirs: RssTirs,
    ) -> Result<()> {
        let mut first = Ok(());
        for t in tirs.0 {
            let r = self.destroy_tir(hal, t).await;
            first = first.and(r);
        }
        first
    }

    /// Linux's Ethernet receive steering for a function with address
    /// `mac`: the traffic-type classifier forwarding to `dests`, the L2
    /// table with entries for `mac` and broadcast forwarding to the
    /// classifier, and the L2 table as the root of the NIC receive
    /// namespace. From then on the device delivers exactly what these
    /// rules accept. Undone on failure.
    pub async fn create_rx_steering<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        mac: MacAddr,
        dests: &TtcDests,
    ) -> Result<RxSteering> {
        self.require_init()?;
        let mut s = RxSteering {
            l2: FlowTable {
                id: 0,
                groups: [0; 2],
            },
            ttc: FlowTable {
                id: 0,
                groups: [0; 3],
            },
            used: 0,
            ttc_used: 0,
            allmulti: false,
            tables: 0,
            l2_groups: 0,
            ttc_groups: 0,
        };
        if let Err(e) = self.build_steering(hal, mac, dests, &mut s).await {
            let r = self.teardown_steering(hal, &s).await;
            hw::ignore(hal, teardown(DestroyFlowTable::OPCODE), r);
            return Err(e);
        }
        Ok(s)
    }

    async fn build_steering<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        mac: MacAddr,
        dests: &TtcDests,
        s: &mut RxSteering,
    ) -> Result<()> {
        // mlx5_create_ttc_table(): groups L4 (ethertype + ip_protocol),
        // L3 (ethertype), any; one rule per traffic type
        s.ttc.id = self
            .exec(
                hal,
                &CreateFlowTable {
                    level: TTC_LEVEL,
                    log_size: TTC_LOG_SIZE,
                },
            )
            .await?;
        s.tables |= 1;
        let l4 = Match {
            ethertype: 0xffff,
            ip_protocol: 0xff,
            ..Match::NONE
        };
        let l3 = Match {
            ethertype: 0xffff,
            ..Match::NONE
        };
        for (k, (crit, (start, end))) in [(l4, TTC_L4), (l3, TTC_L3), (Match::NONE, TTC_ANY)]
            .into_iter()
            .enumerate()
        {
            s.ttc.groups[k] = self
                .exec(
                    hal,
                    &CreateFlowGroup {
                        table: s.ttc.id,
                        start,
                        end,
                        criteria: crit,
                    },
                )
                .await?;
            s.ttc_groups += 1;
        }
        let (mut i4, mut i3) = (TTC_L4.0, TTC_L3.0);
        for tt in TrafficType::ALL {
            let (ethertype, proto) = tt.rule();
            let (group, index) = if proto != 0 {
                i4 += 1;
                (s.ttc.groups[0], i4 - 1)
            } else if ethertype != 0 {
                i3 += 1;
                (s.ttc.groups[1], i3 - 1)
            } else {
                (s.ttc.groups[2], TTC_ANY.0)
            };
            self.exec(
                hal,
                &SetFte {
                    table: s.ttc.id,
                    group,
                    index,
                    value: tt.value(),
                    dest: Dest::Tir(dests.get(tt)),
                },
            )
            .await?;
            s.ttc_used |= 1 << index;
        }

        // mlx5e_create_l2_table(): full DMAC, then the multicast bit
        s.l2.id = self
            .exec(
                hal,
                &CreateFlowTable {
                    level: L2_LEVEL,
                    log_size: L2_LOG_SIZE,
                },
            )
            .await?;
        s.tables |= 2;
        s.l2.groups[0] = self
            .exec(
                hal,
                &CreateFlowGroup {
                    table: s.l2.id,
                    start: 0,
                    end: L2_ADDRESSES - 1,
                    criteria: Match::FULL_DMAC,
                },
            )
            .await?;
        s.l2_groups += 1;
        s.l2.groups[1] = self
            .exec(
                hal,
                &CreateFlowGroup {
                    table: s.l2.id,
                    start: ALLMULTI_INDEX,
                    end: ALLMULTI_INDEX,
                    criteria: Match::MULTICAST_BIT,
                },
            )
            .await?;
        s.l2_groups += 1;
        // the netdev address, then broadcast (mlx5e_fs_set_rx_mode_work())
        self.add_l2_address(hal, s, mac).await?;
        self.add_l2_address(hal, s, MacAddr::BROADCAST).await?;
        // fs_core: the lowest-level table of the namespace is its root
        self.exec(hal, &SetFlowTableRoot(Some(s.l2.id))).await?;
        Ok(())
    }

    /// Accept frames addressed to `mac` (a multicast address, or another
    /// unicast one): a full-match entry in the L2 table. Returns its index
    /// for [`remove_l2_address`](Self::remove_l2_address).
    pub async fn add_l2_address<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        s: &mut RxSteering,
        mac: MacAddr,
    ) -> Result<u32> {
        let free = !s.used;
        if free == 0 {
            return Err(Invalid::TableFull {
                entries: L2_ADDRESSES,
            }
            .into());
        }
        let index = free.trailing_zeros();
        self.exec(
            hal,
            &SetFte {
                table: s.l2.id,
                group: s.l2.groups[0],
                index,
                value: Match::dmac(mac),
                dest: Dest::FlowTable(s.ttc.id),
            },
        )
        .await?;
        s.used |= 1 << index;
        Ok(index)
    }

    /// Stop accepting the address at `index`.
    pub async fn remove_l2_address<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        s: &mut RxSteering,
        index: u32,
    ) -> Result<()> {
        if index >= L2_ADDRESSES || s.used & (1 << index) == 0 {
            return Err(Invalid::NotCreated.into());
        }
        self.exec(
            hal,
            &DeleteFte {
                table: s.l2.id,
                index,
            },
        )
        .await?;
        s.used &= !(1 << index);
        Ok(())
    }

    /// Accept every multicast frame, or stop (`MLX5E_ALLMULTI`).
    pub async fn set_allmulti<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        s: &mut RxSteering,
        on: bool,
    ) -> Result<()> {
        if on == s.allmulti {
            return Ok(());
        }
        if on {
            self.exec(
                hal,
                &SetFte {
                    table: s.l2.id,
                    group: s.l2.groups[1],
                    index: ALLMULTI_INDEX,
                    value: Match::MULTICAST_BIT,
                    dest: Dest::FlowTable(s.ttc.id),
                },
            )
            .await?;
        } else {
            self.exec(
                hal,
                &DeleteFte {
                    table: s.l2.id,
                    index: ALLMULTI_INDEX,
                },
            )
            .await?;
        }
        s.allmulti = on;
        Ok(())
    }

    /// Disconnect the root and destroy every entry, group and table
    /// (`mlx5e_destroy_flow_steering()`); the first failure is returned
    /// after every step was tried.
    pub async fn destroy_rx_steering<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        s: RxSteering,
    ) -> Result<()> {
        let first = self.exec(hal, &SetFlowTableRoot(None)).await;
        let rest = self.teardown_steering(hal, &s).await;
        first.and(rest)
    }

    async fn teardown_steering<H: Hal + ?Sized>(&mut self, hal: &H, s: &RxSteering) -> Result<()> {
        let mut first = Ok(());
        if s.tables & 2 != 0 {
            for i in 0..L2_ADDRESSES {
                if s.used & (1 << i) != 0 {
                    let r = self
                        .exec(
                            hal,
                            &DeleteFte {
                                table: s.l2.id,
                                index: i,
                            },
                        )
                        .await;
                    first = first.and(r);
                }
            }
            if s.allmulti {
                let r = self
                    .exec(
                        hal,
                        &DeleteFte {
                            table: s.l2.id,
                            index: ALLMULTI_INDEX,
                        },
                    )
                    .await;
                first = first.and(r);
            }
            for g in &s.l2.groups[..usize::from(s.l2_groups)] {
                let r = self
                    .exec(
                        hal,
                        &DestroyFlowGroup {
                            table: s.l2.id,
                            group: *g,
                        },
                    )
                    .await;
                first = first.and(r);
            }
            let r = self.exec(hal, &DestroyFlowTable(s.l2.id)).await;
            first = first.and(r);
        }
        if s.tables & 1 != 0 {
            for i in 0..32 {
                if s.ttc_used & (1 << i) != 0 {
                    let r = self
                        .exec(
                            hal,
                            &DeleteFte {
                                table: s.ttc.id,
                                index: i,
                            },
                        )
                        .await;
                    first = first.and(r);
                }
            }
            for g in &s.ttc.groups[..usize::from(s.ttc_groups)] {
                let r = self
                    .exec(
                        hal,
                        &DestroyFlowGroup {
                            table: s.ttc.id,
                            group: *g,
                        },
                    )
                    .await;
                first = first.and(r);
            }
            let r = self.exec(hal, &DestroyFlowTable(s.ttc.id)).await;
            first = first.and(r);
        }
        first
    }
}

const fn teardown(opcode: u16) -> Wait {
    Wait::Teardown { opcode }
}
