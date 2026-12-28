//! Assignments of the SM8850 with the OnePlus 15 device tree. All of it is
//! firmware contract, not probed. The modem image expects these endpoints and
//! SRAM offsets.
//! linux: ipa_5_5_mem_part and ipa3_ep_mapping in the downstream ipa_utils.c,
//! and qcom,ipa@3e00000 in the device tree.
use crate::{
    Area, Direction, Endpoint, Partition as P, Pipe, Tx,
    data::control,
    endpoint::Aggregation,
    modem::signals::Lines,
    pm::{self, Point},
    v5::{DOWNLINK, UPLINK, URGENT},
};
use interconnect::Bandwidth;
use ipa::{Ip, Table};
use qcom_gsi::{Channel, ChannelKind, Prefetch};
/// Local memory areas. This layout has no final guard.
pub const PARTITIONS: [P; 23] = [
    P::new(Area::Events, 0x0, 0x300, 0),
    P::new(Area::Control, 0x300, 0x80, 0),
    P::new(Area::Info, 0x380, 0x80, 0),
    P::new(Area::Hashed(Table::Filter(Ip::V4)), 0x408, 0x78, 2),
    P::new(Area::Plain(Table::Filter(Ip::V4)), 0x488, 0x78, 2),
    P::new(Area::Hashed(Table::Filter(Ip::V6)), 0x508, 0x78, 2),
    P::new(Area::Plain(Table::Filter(Ip::V6)), 0x588, 0x78, 2),
    P::new(Area::Hashed(Table::Route(Ip::V4)), 0x608, 0x98, 2),
    P::new(Area::Plain(Table::Route(Ip::V4)), 0x6a8, 0x98, 2),
    P::new(Area::Hashed(Table::Route(Ip::V6)), 0x748, 0x98, 2),
    P::new(Area::Plain(Table::Route(Ip::V6)), 0x7e8, 0x98, 2),
    P::new(Area::ModemHeader, 0x888, 0x240, 2),
    P::new(Area::ApHeader, 0xac8, 0x1e0, 0),
    P::new(Area::ModemContexts, 0xcc0, 0xb20, 2),
    P::new(Area::ApContexts, 0x17e0, 0x200, 0),
    P::new(Area::ModemQuota, 0x19e8, 0x60, 2),
    P::new(Area::ApQuota, 0x1a48, 0x48, 0),
    P::new(Area::Tether, 0x1a90, 0x3c0, 0),
    P::new(Area::Counters, 0x1e50, 0x1000, 0),
    P::new(Area::Drops, 0x2e50, 0x20, 0),
    P::new(Area::Modem, 0x2e78, 0xd48, 2),
    P::new(Area::Nat, 0x3bc0, 0x900, 0),
    P::new(Area::Pdn, 0x44c8, 0x50, 2),
];
/// Routes at the start of each table that belong to the modem.
pub const MODEM_ROUTES: u8 = 11;
/// Bytes of the shared memory block reserved for the modem's IPA driver.
pub const SHARED: u32 = 0x19000;
/// Execution environment of the modem.
pub const MODEM: u8 = 1;
/// Peripheral authentication identifier of the `ipa_fws` image, which holds
/// the GSI firmware and the microcontroller program.
pub const FIRMWARE: u32 = 15;
/// SMP2P bits of the `ipa` entry shared with the modem. This device tree has
/// no line for a modem that finished booting.
/// linux: ipa3_smp2p_probe and ipa3_smp2p_modem_clk_query_isr.
pub const SIGNALS: Lines = Lines {
    query: 1,
    ready: 0,
    enabled: 1 << 1,
    valid: 1,
};
/// One row of the endpoint table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Row {
    /// IPA endpoint.
    pub id: u8,
    /// GSI channel in the owner's environment.
    pub channel: u8,
    /// Transfer elements the endpoint can hold.
    pub tlvs: u8,
    /// Resource group.
    pub group: u8,
    /// GSI prefetch policy.
    pub prefetch: Prefetch,
    /// Empty level of the prefetch policy.
    pub threshold: u8,
}
const fn row([id, channel, tlvs, group]: [u8; 4], prefetch: Prefetch, threshold: u8) -> Row {
    Row {
        id,
        channel,
        tlvs,
        group,
        prefetch,
        threshold,
    }
}
impl Row {
    /// GSI channel for this endpoint. Commands get the downstream weight.
    pub const fn channel(self, kind: ChannelKind) -> Channel {
        let mut c =
            Channel::new(self.channel, kind, self.tlvs).managed(self.prefetch, self.threshold);
        c.weight = if matches!(kind, ChannelKind::Command) {
            15
        } else {
            1
        };
        c
    }
}
/// Immediate commands.
pub const COMMAND: Row = row([14, 12, 20, UPLINK], Prefetch::Escape, 0);
/// Exceptions and tagged completions.
pub const LAN: Row = row([17, 14, 9, UPLINK], Prefetch::Escape, 0);
/// Cellular uplink.
pub const WAN_UP: Row = row([2, 11, 25, UPLINK], Prefetch::Smart, 3);
/// Cellular downlink.
pub const WAN_DOWN: Row = row([24, 1, 9, DOWNLINK], Prefetch::Smart, 3);
/// Coalesced cellular downlink.
pub const WAN_COALESCED: Row = row([23, 4, 8, DOWNLINK], Prefetch::Smart, 3);
/// Outgoing MAP commands.
pub const CONTROL_UP: Row = row([4, 9, 8, URGENT], Prefetch::Smart, 3);
/// Incoming MAP commands.
pub const CONTROL_DOWN: Row = row([32, 8, 9, DOWNLINK], Prefetch::Smart, 3);
/// Low-latency uplink. Use [`qcom_gsi::Queues::low_latency`] for its queue.
pub const URGENT_UP: Row = row([10, 5, 10, URGENT], Prefetch::Smart, 3);
/// Low-latency downlink. Use [`qcom_gsi::Queues::low_latency`] for its queue.
pub const URGENT_DOWN: Row = row([33, 10, 9, DOWNLINK], Prefetch::Smart, 3);
/// Modem consumer of the uplink, which also receives its packet status.
pub const MODEM_UPLINK: u8 = 22;
/// Every endpoint of a data call. The aggregation policies are for
/// [`WAN_DOWN`], [`WAN_COALESCED`] and [`URGENT_DOWN`]. The downstream driver
/// uses a hard limit and [`crate::endpoint::Framing::Coalescing`] on the
/// second, and [`crate::endpoint::Framing::Generic`] on the others.
pub fn pipes(aggregation: [Option<Aggregation>; 3]) -> [Pipe; 18] {
    const fn ap(row: Row, e: Endpoint) -> Pipe {
        Pipe::ap(row.id, row.channel, e)
    }
    let [wan, coalesced, urgent] = aggregation;
    let command = Endpoint::new(COMMAND.group, Direction::Transmit(Tx::dma(LAN.id)));
    let status = Some(MODEM_UPLINK);
    [
        ap(COMMAND, command),
        ap(LAN, Endpoint::lan(LAN.group, None)),
        ap(WAN_UP, Endpoint::uplink(WAN_UP.group, true, status)).filtered(),
        ap(WAN_DOWN, Endpoint::downlink(WAN_DOWN.group, true, wan)),
        ap(
            WAN_COALESCED,
            Endpoint::downlink(WAN_COALESCED.group, true, coalesced),
        ),
        ap(CONTROL_UP, control::routed(CONTROL_UP.group, MODEM_UPLINK)),
        ap(CONTROL_DOWN, control::consumer(CONTROL_DOWN.group)),
        ap(URGENT_UP, Endpoint::uplink(URGENT_UP.group, true, status)).filtered(),
        ap(
            URGENT_DOWN,
            Endpoint::downlink(URGENT_DOWN.group, true, urgent),
        ),
        // Modem downlink, commands, and the two network-layer offload paths.
        Pipe::remote(12, 0, MODEM, true).filtered(),
        Pipe::remote(13, 1, MODEM, true),
        Pipe::remote(15, 2, MODEM, true).filtered(),
        Pipe::remote(5, 8, MODEM, true).filtered(),
        // Modem exceptions, tethered status, offloaded uplink and its
        // acknowledgements, and the uplink.
        Pipe::remote(18, 3, MODEM, false),
        Pipe::remote(19, 4, MODEM, false),
        Pipe::remote(20, 5, MODEM, false),
        Pipe::remote(21, 6, MODEM, false),
        Pipe::remote(MODEM_UPLINK, 7, MODEM, false),
    ]
}
const fn point(mhz: u64, paths: [[u64; 2]; 3]) -> Point<3> {
    const fn path([average, peak]: [u64; 2]) -> Bandwidth {
        Bandwidth {
            average: average * 1000,
            peak: peak * 1000,
        }
    }
    let [a, b, c] = paths;
    Point {
        hz: mhz * 1_000_000,
        paths: [path(a), path(b), path(c)],
    }
}
/// Clock rates and bus votes. Bind the RPMh IPA clock and, in this order, the
/// paths from IPA to the system cache, from there to memory, and from the
/// application cores to the IPA registers.
pub const POWER: pm::Plan<'static, 3> = pm::Plan {
    points: [
        point(75, [[0, 1], [0, 1_300_000], [0, 76_800]]),
        point(240, [[1_200_000, 0], [1_200_000, 2_800_000], [0, 150_000]]),
        point(500, [[2_400_000, 0], [2_400_000, 5_500_000], [0, 400_000]]),
        point(600, [[3_600_000, 0], [3_600_000, 5_500_000], [0, 400_000]]),
    ],
    thresholds: [2000, 4000, 8000],
    exceptions: &[],
    delay: pm::DEFERRED,
};
