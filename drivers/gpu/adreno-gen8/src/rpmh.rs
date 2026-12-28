//! What the GMU votes for by itself: voltage steps and bandwidth
//! (`adreno_rpmh.c`, `adreno_gen8_rpmh.c`).
//!
//! The numbers behind it come from the command database of the always-on
//! processor and from the device tree. The caller reads both and hands them
//! over as [`Power`]; this turns them into messages once.
use crate::chip::Chip;
use crate::hfi::{self, Message, id};
use crate::{Invalid, Result};

/// `MAX_GX_LEVELS` less the level that is off.
pub const CORE_LEVELS: usize = 16;
/// `MAX_CX_LEVELS`, the same way.
pub const HUB_LEVELS: usize = 4;
/// `MAX_BW_LEVELS`.
pub const BUS_LEVELS: usize = 16;
/// `MAX_CNOC_LEVELS`.
pub const CONFIG_LEVELS: usize = 2;
const DDR_SLOTS: usize = 8;
const CNOC_SLOTS: usize = 6;

/// The voltage steps of the rails: the auxiliary data of `gfx.lvl` and so on
/// in the command database, lowest first, as it is there with its padding.
#[derive(Debug, Clone, Copy)]
pub struct Rails<'a> {
    /// `gfx.lvl`.
    pub gx: &'a [u16],
    /// `cx.lvl`.
    pub cx: &'a [u16],
    /// `mx.lvl`.
    pub mx: &'a [u16],
    /// `gmxc.lvl`. Empty if there is none; one that is all zeros counts as
    /// none.
    pub gmxc: &'a [u16],
}

/// A bus the bandwidth goes over: address and auxiliary data (`struct
/// bcm_data`) of the resource.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Bcm {
    /// Address of the resource.
    pub addr: u32,
    /// Bytes per second of one step.
    pub unit: u32,
    /// Bytes it moves at once.
    pub width: u16,
    /// Clock domain.
    pub vcd: u8,
}

/// The four buses the GMU votes on.
#[derive(Debug, Clone, Copy)]
pub struct Buses<'a> {
    /// `SH0`, `MC0` and `ACV`.
    pub ddr: [Bcm; 3],
    /// `CN0`.
    pub cnoc: Bcm,
    /// `qcom,bus-table-ddr`: kB/s per channel, rising.
    pub levels: &'a [u32],
    /// `qcom,bus-table-cnoc`.
    pub cnoc_levels: &'a [u32],
}

/// One operating point of the core.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CoreLevel {
    /// `qcom,gpu-freq` in kHz.
    pub khz: u32,
    /// `qcom,level`.
    pub corner: u16,
    /// `qcom,cx-level`, for levels that need one.
    pub hub_corner: Option<u16>,
    /// `qcom,acd-level`, for levels that stretch clocks.
    pub acd: Option<u32>,
}

/// One operating point of the GMU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HubLevel {
    /// Clock in kHz.
    pub khz: u32,
    /// Corner.
    pub corner: u16,
}

/// Everything the GMU is told about power.
#[derive(Debug, Clone, Copy)]
pub struct Power<'a> {
    /// Voltage steps.
    pub rails: Rails<'a>,
    /// Buses.
    pub buses: Buses<'a>,
    /// Points of the core, slowest first. Level `i` of
    /// [`Controller::set_level`](crate::Controller::set_level) is `i` here.
    pub core: &'a [CoreLevel],
    /// Points of the GMU, slowest first (`qcom,gmu-freq-table`).
    pub hub: &'a [HubLevel],
}

/// The messages made of it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tables {
    pub(crate) perf: Message,
    pub(crate) bus: Message,
    /// If any level has a value.
    pub(crate) acd: Option<Message>,
    /// Core levels.
    pub(crate) levels: u8,
    /// Bus levels.
    pub(crate) bus_levels: u8,
    /// kB/s of all channels at the highest one.
    max_bandwidth: u32,
}

/// The steps in front of the padding (`adreno_rpmh_arc_cmds()`), or `None`
/// if there is nothing but padding.
fn steps(raw: &[u16]) -> Option<&[u16]> {
    if raw.iter().skip(1).all(|v| *v == 0) {
        return None;
    }
    let end = raw.windows(2).position(|w| w[0] != 0 && w[1] == 0);
    Some(&raw[..end.map_or(raw.len(), |i| i + 1)])
}

/// The first step that reaches a corner.
fn reach(rail: &[u16], corner: u16) -> Option<usize> {
    rail.iter().position(|v| *v >= corner)
}

/// The same for a rail that depends on another one: the last if none does.
fn follow(rail: &[u16], corner: u16) -> usize {
    reach(rail, corner).unwrap_or(rail.len() - 1)
}

/// `adreno_rpmh_setup_volt_dependency_tbl()`.
fn arc_vote(primary: &[u16], secondary: &[u16], corner: u16) -> Result<u32> {
    let step = reach(primary, corner).ok_or(Invalid::Corner { level: corner })?;
    let real = primary[step];
    let second = follow(secondary, real);
    Ok(u32::from(real) << 16 | (second as u32) << 8 | step as u32)
}

/// `tcs_cmd_data()`: a bus's vote for `kbps`, average and peak.
///
/// `channels` is `None` for the bus that only takes flags.
fn bcm_vote(bcm: &Bcm, channels: Option<u32>, commit: bool, kbps: u32, flags: u32) -> u32 {
    const MOST: u64 = 0x3fff;
    let commit = u32::from(commit) << 30;
    let Some(channels) = channels else {
        return if kbps == 0 {
            commit
        } else {
            commit | 1 << 29 | flags
        };
    };
    let share = u64::from(kbps) * u64::from(bcm.width) / u64::from(channels);
    let steps = (share * 1000 / u64::from(bcm.unit)).min(MOST) as u32;
    match (kbps, steps) {
        (0, _) => commit,
        // Something is asked for, so not nothing.
        (_, steps) => {
            let v = steps.max(1);
            commit | 1 << 29 | v << 14 | v
        }
    }
}

fn count(have: usize, max: usize) -> Result<()> {
    if have == 0 || have > max {
        return Err(Invalid::Levels { have, max }.into());
    }
    Ok(())
}

impl Tables {
    /// Work the messages out.
    pub fn new(chip: &Chip, power: &Power<'_>) -> Result<Self> {
        count(power.core.len(), CORE_LEVELS)?;
        count(power.hub.len(), HUB_LEVELS)?;
        count(power.buses.levels.len(), BUS_LEVELS)?;
        let highest = power.buses.levels[power.buses.levels.len() - 1];
        let max_bandwidth = highest
            .checked_mul(chip.ddr_channels)
            .filter(|b| *b >= 1000)
            .ok_or(Invalid::Levels {
                have: 0,
                max: BUS_LEVELS,
            })?;
        Ok(Self {
            perf: perf(power)?,
            bus: bus(chip, &power.buses)?,
            acd: acd(power.core),
            levels: power.core.len() as u8,
            bus_levels: power.buses.levels.len() as u8,
            max_bandwidth,
        })
    }

    /// An average bandwidth in MB/s as the GMU takes it: 16 bits for all
    /// there is, and a bit that says it counts
    /// (`adreno_gmu_bus_ab_quantize()`).
    #[must_use]
    pub const fn average(&self, mbps: u32) -> u32 {
        let max = self.max_bandwidth;
        let vote = if mbps >= max / 1000 {
            // The largest that is not `INVALID_AB_VALUE`.
            0xfffe
        } else {
            // Below 2^16, because `mbps * 1000` is below `max`.
            ((mbps as u64 * 1000) << 16) / max as u64
        };
        let vote = if mbps != 0 && vote == 0 {
            1
        } else {
            vote as u32
        };
        vote << 16 | 1 << 8
    }
}

/// `gen8_hfi_send_gpu_perf_table()`.
fn perf(power: &Power<'_>) -> Result<Message> {
    let r = &power.rails;
    let rail = |raw| steps(raw).ok_or(Invalid::Corner { level: 0 });
    let (gx, cx, mx) = (rail(r.gx)?, rail(r.cx)?, rail(r.mx)?);
    let gmxc = steps(r.gmxc).unwrap_or(mx);
    let mut m = Message::new(id::TABLE).with(&[
        0,
        hfi::TABLE_PERF,
        power.core.len() as u32 + 1,
        3,
        // The level that is off.
        0,
        u32::MAX,
        0,
    ]);
    for l in power.core {
        let hub = match l.hub_corner {
            // `cx_vote = 0xff`: no dependency.
            None => 0xff,
            Some(corner) => reach(cx, corner).ok_or(Invalid::Corner { level: corner })?,
        };
        // GEN8_DEP_VOTE_SET
        let depends = 0x3_ffff << 14 | (follow(mx, l.corner) as u32) << 8 | hub as u32;
        m = m.with(&[arc_vote(gx, gmxc, l.corner)?, depends, l.khz]);
    }
    m = m.with(&[power.hub.len() as u32 + 1, 2, arc_vote(cx, mx, 0)?, 0]);
    for l in power.hub {
        m = m.with(&[arc_vote(cx, mx, l.corner)?, l.khz]);
    }
    Ok(m)
}

/// `build_bw_table()` and `adreno_rpmh_build_bw_table_cmd()`.
fn bus(chip: &Chip, buses: &Buses<'_>) -> Result<Message> {
    /// `ACV_GPU_PERFMODE_VOTE`.
    const PERFMODE: u32 = 1 << 2;
    let config = buses.cnoc_levels.len();
    if config > CONFIG_LEVELS {
        return Err(Invalid::Levels {
            have: config,
            max: CONFIG_LEVELS,
        }
        .into());
    }
    if [buses.ddr[0].unit, buses.ddr[1].unit, buses.cnoc.unit].contains(&0) {
        return Err(Invalid::Levels {
            have: 0,
            max: BUS_LEVELS,
        }
        .into());
    }
    let ddr = &buses.ddr;
    // A clock domain's last bus commits what the others have asked for.
    let commits = |i: usize| i + 1 == ddr.len() || ddr[i].vcd != ddr[i + 1].vcd;
    let waits = (0..ddr.len()).fold(0, |w, i| w | u32::from(commits(i)) << i);
    let fast = buses.levels.iter().position(|l| *l >= chip.perfmode_kbps);
    let fast = fast.unwrap_or(buses.levels.len() - 1);
    let has_config = config != 0;
    let mut m = Message::new(id::BUS_TABLE).with(&[
        buses.levels.len() as u32,
        u32::from(has_config),
        ddr.len() as u32,
        u32::from(has_config),
        waits,
    ]);
    let mut row = [0; CNOC_SLOTS];
    row[0] = if has_config { buses.cnoc.addr } else { 0 };
    m = m.with(&row);
    for i in 0..CONFIG_LEVELS {
        let kbps = buses.cnoc_levels.get(i);
        row[0] = kbps.map_or(0, |k| bcm_vote(&buses.cnoc, Some(4), true, *k, 0));
        m = m.with(&row);
    }
    let mut row = [0; DDR_SLOTS];
    for (slot, bcm) in row.iter_mut().zip(ddr) {
        *slot = bcm.addr;
    }
    m = m.with(&row);
    for i in 0..BUS_LEVELS {
        let mut row = [0; DDR_SLOTS];
        if let Some(kbps) = buses.levels.get(i) {
            let flags = if i >= fast { PERFMODE } else { 0 };
            for (b, channels) in [Some(16), Some(4), None].into_iter().enumerate() {
                row[b] = bcm_vote(&ddr[b], channels, commits(b), *kbps, flags);
            }
        }
        m = m.with(&row);
    }
    Ok(m)
}

/// `gen8_gmu_acd_probe()`.
fn acd(core: &[CoreLevel]) -> Option<Message> {
    let (mut levels, mut data, mut n) = (0, [0; 64], 0);
    for (i, l) in core.iter().enumerate() {
        if let Some(v) = l.acd.filter(|v| *v != 0) {
            levels |= 1 << (i + 1);
            data[n] = v;
            n += 1;
        }
    }
    (n != 0).then(|| {
        Message::new(id::ACD_TABLE)
            .with(&[1, levels, 1, n as u32])
            .with(&data)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chip::CHIPS;
    use proptest::prelude::*;

    const BCM: Bcm = Bcm {
        addr: 0x5_0000,
        unit: 1000,
        width: 4,
        vcd: 0,
    };

    #[test]
    fn steps_end_at_the_padding() {
        assert_eq!(steps(&[0, 48, 64, 0, 0]), Some(&[0, 48, 64][..]));
        assert_eq!(steps(&[16, 48]), Some(&[16, 48][..]));
        assert_eq!(steps(&[0, 0, 0]), None);
        assert_eq!(steps(&[]), None);
    }

    #[test]
    fn an_arc_vote() {
        // Between two steps the higher one, and the other rail follows it.
        let v = arc_vote(&[0, 48, 128], &[0, 64, 256], 64).unwrap();
        assert_eq!(v, 128 << 16 | 2 << 8 | 2);
        // The dependent rail does its best.
        assert_eq!(
            arc_vote(&[0, 400], &[0, 64], 100).unwrap(),
            400 << 16 | 1 << 8 | 1
        );
        assert!(arc_vote(&[0, 48], &[0], 49).is_err());
    }

    #[test]
    fn a_bus_vote() {
        assert_eq!(bcm_vote(&BCM, Some(4), true, 0, 0), 1 << 30);
        assert_eq!(
            bcm_vote(&BCM, Some(4), false, 100, 0),
            1 << 29 | 0x64 << 14 | 0x64
        );
        let slow = Bcm {
            unit: u32::MAX,
            ..BCM
        };
        assert_eq!(bcm_vote(&slow, Some(4), false, 1, 0), 1 << 29 | 1 << 14 | 1);
        assert_eq!(bcm_vote(&BCM, Some(4), true, u32::MAX, 0), 0x6fff_ffff);
        assert_eq!(bcm_vote(&BCM, None, true, 5, 4), 0x6000_0004);
    }

    fn power<'a>(core: &'a [CoreLevel], levels: &'a [u32]) -> Power<'a> {
        Power {
            rails: Rails {
                gx: &[0, 64, 256],
                cx: &[0, 56, 64, 256],
                mx: &[0, 64, 384],
                gmxc: &[],
            },
            buses: Buses {
                ddr: [BCM, BCM, Bcm { vcd: 1, ..BCM }],
                cnoc: BCM,
                levels,
                cnoc_levels: &[0, 100],
            },
            core,
            hub: &[HubLevel {
                khz: 475_000,
                corner: 56,
            }],
        }
    }

    #[test]
    fn whole_tables() {
        let core = [
            CoreLevel {
                khz: 160_000,
                corner: 64,
                hub_corner: None,
                acd: None,
            },
            CoreLevel {
                khz: 900_000,
                corner: 256,
                hub_corner: Some(64),
                acd: Some(0xa82f_5ffd),
            },
        ];
        let c = &CHIPS[0];
        let levels = [0, 5_000_000, 12_000_000];
        let t = Tables::new(c, &power(&core, &levels)).unwrap();
        assert_eq!(
            t.perf.body(),
            [
                0,
                1,
                3,
                3,
                0,
                u32::MAX,
                0,
                64 << 16 | 1 << 8 | 1,
                0xffff_c1ff,
                160_000,
                256 << 16 | 2 << 8 | 2,
                0xffff_c202,
                900_000,
                2,
                2,
                0,
                0,
                56 << 16 | 1 << 8 | 1,
                475_000,
            ]
        );
        let bus = t.bus.body();
        assert_eq!((bus.len(), &bus[..5]), (159, &[3, 1, 3, 1, 0b110][..]));
        // Performance mode only at the last level.
        assert_eq!(
            (bus[31 + 8 + 2], bus[31 + 16 + 2]),
            (0x6000_0000, 0x6000_0004)
        );
        assert_eq!(t.acd.unwrap().body()[..5], [1, 0b100, 1, 1, 0xa82f_5ffd]);
        assert_eq!(t.average(0), 1 << 8);
        assert_eq!(t.average(1), 1 << 16 | 1 << 8);
        assert_eq!(t.average(u32::MAX), 0xfffe_0100);
        assert!(Tables::new(c, &power(&[], &levels)).is_err());
        assert!(Tables::new(c, &power(&core, &[0])).is_err());
    }

    proptest! {
        #[test]
        fn averages_never_mean_keep(max in 250u32..(u32::MAX / 4), mbps: u32) {
            let core = [CoreLevel { khz: 1, corner: 64, hub_corner: None, acd: None }];
            let t = Tables::new(&CHIPS[0], &power(&core, &[max])).unwrap();
            let v = t.average(mbps);
            prop_assert!(v >> 16 != 0xffff && v & 0xffff == 0x100);
            prop_assert_eq!(v >> 16 == 0, mbps == 0);
        }
    }
}
