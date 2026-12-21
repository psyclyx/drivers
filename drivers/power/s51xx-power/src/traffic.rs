//! CPIF receive telemetry and thresholded resource demands.
//!
//! linux: `cpif_tp_monitor.c` tpmon_add_rx_bytes, tpmon_calc_rx_speed,
//! tpmon_check_to_boost, tpmon_check_to_unboost and tpmon_monitor_work.
//!
//! Feed each delivered downlink packet to one [`Meter`]. Poll on arrivals
//! and on the statistics deadline while any resource is elevated. Use
//! the same [`Sample`] for every [`Rule`]. The host owns the target
//! tables, provider calls and scheduling. A rule reports a *desired*
//! setting. It cannot commit or roll back a hardware operation.
use crate::{Invalid, Policy, Result, Speed};
use hw::{ByteSource, Instant, time::ms};

/// Trigger and periodic work intervals. All rates are decimal Mb/s.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Timing {
    /// Minimum interval between throughput triggers.
    pub trigger_min_ms: u32,
    /// Discard a trigger later than this. The statistics bucket
    /// continues to measure the entire interval independently.
    pub trigger_max_ms: u32,
    /// Poll interval for level release and inactivity checks.
    pub monitor_ms: u32,
    /// Minimum time since a raise or a sample at or above the release
    /// threshold, before reducing the level by one.
    pub hold_ms: u32,
    /// Stop monitoring after sustained traffic below this rate.
    /// Zero disables the inactivity cutoff.
    pub stop_mbps: u32,
    /// Inactivity duration before releasing all elevated levels.
    pub idle_ms: u32,
}
/// Network-layer bytes or rates per protocol, including IP headers.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Traffic {
    /// Total over all protocols.
    pub total: u64,
    /// TCP.
    pub tcp: u64,
    /// UDP.
    pub udp: u64,
    /// Other IP payloads or unrecognized packets.
    pub other: u64,
}
impl Traffic {
    fn add(&mut self, protocol: u8, bytes: u64) {
        self.total = self.total.saturating_add(bytes);
        let counter = match protocol {
            6 => &mut self.tcp,
            17 => &mut self.udp,
            _ => &mut self.other,
        };
        *counter = counter.saturating_add(bytes);
    }
    fn rate(self, elapsed: u128) -> Self {
        let rate = |n| crate::policy::mbps(n, elapsed);
        Self {
            total: rate(self.total),
            tcp: rate(self.tcp),
            udp: rate(self.udp),
            other: rate(self.other),
        }
    }
    /// Value for one selected traffic class.
    pub const fn get(self, protocol: Protocol) -> u64 {
        match protocol {
            Protocol::All => self.total,
            Protocol::Tcp => self.tcp,
            Protocol::Udp => self.udp,
            Protocol::Other => self.other,
        }
    }
}
/// Current aggregate queue occupancy. Supply zero for absent queues.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Queues {
    /// Host network stack backlog, in packets.
    pub backlog: u32,
    /// Number of pending PKTPROC downlink descriptors.
    pub downlink: u32,
    /// Optional DIT source queue occupancy.
    pub dit: u32,
}

/// A coherent observation of all trigger sources.
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    /// Rate calculated on arrivals within the trigger window.
    pub trigger: Option<Traffic>,
    /// Rate over the full statistics interval when due.
    pub statistics: Option<Traffic>,
    /// Queue occupancy on this call, including between rate triggers.
    pub queues: Queues,
    /// Sustained low throughput. Drop remaining boosts for idle sources.
    pub idle: bool,
    now: Instant,
    hold_ms: u32,
}
impl Sample {
    /// Dynamic PCIe link speed request. Apply with traffic quiesced.
    pub fn speed(self, policy: Policy) -> Option<Speed> {
        self.trigger.and_then(|t| policy.target(t.total))
    }
}

#[derive(Clone, Copy)]
struct Bucket {
    start: Instant,
    bytes: Traffic,
}
impl Bucket {
    fn take(&mut self, now: Instant, min: u32, max: Option<u32>) -> Option<Traffic> {
        let elapsed = now.since(self.start).as_millis();
        if elapsed < u128::from(min) {
            return None;
        }
        self.start = now;
        let bytes = core::mem::take(&mut self.bytes);
        if max.is_some_and(|max| elapsed > u128::from(max)) {
            return None;
        }
        Some(bytes.rate(elapsed))
    }
}
/// Independent timing for immediate throughput triggers and slow release.
/// Create a fresh meter at boot or after replacing the peer.
pub struct Meter {
    timing: Timing,
    trigger: Bucket,
    monitor: Bucket,
    quiet: Option<Instant>,
}
impl Meter {
    /// Both windows start empty at `now`.
    pub fn new(now: Instant, timing: Timing) -> Result<Self> {
        if timing.trigger_min_ms == 0
            || timing.trigger_min_ms > timing.trigger_max_ms
            || timing.monitor_ms == 0
        {
            return Err(Invalid::Policy.into());
        }
        let bucket = Bucket {
            start: now,
            bytes: Traffic::default(),
        };
        Ok(Self {
            timing,
            trigger: bucket,
            monitor: bucket,
            quiet: None,
        })
    }
    /// Count packet bytes with a known IP protocol or next header.
    pub fn add(&mut self, protocol: u8, bytes: u64) {
        self.trigger.bytes.add(protocol, bytes);
        self.monitor.bytes.add(protocol, bytes);
    }
    /// Attribute an IP packet using checked IPv4/IPv6 and fragment parsing.
    /// The counted length is the full supplied receive buffer. Malformed
    /// headers count toward other traffic without trusting their fields.
    pub fn packet(&mut self, src: &(impl ByteSource + ?Sized)) {
        let protocol = raw_ip::Packet::parse(src).map_or(0, raw_ip::Packet::protocol);
        self.add(protocol, src.len() as u64);
    }
    /// Next scheduled release check. No polling is needed while every
    /// rule is at its base level and no packets arrive.
    pub fn deadline(&self) -> Instant {
        self.monitor
            .start
            .saturating_add(ms(u64::from(self.timing.monitor_ms)))
    }
    /// Take due samples without discarding bytes on early calls.
    pub fn sample(&mut self, now: Instant, queues: Queues) -> Sample {
        let t = self.timing;
        let trigger = self
            .trigger
            .take(now, t.trigger_min_ms, Some(t.trigger_max_ms));
        let statistics = self.monitor.take(now, t.monitor_ms, None);
        let mut idle = false;
        if trigger.is_some_and(|x| x.total >= u64::from(t.stop_mbps)) {
            self.quiet = None;
        } else if let Some(stats) = statistics {
            if stats.total >= u64::from(t.stop_mbps) {
                self.quiet = None;
            } else {
                let since = *self.quiet.get_or_insert(now);
                idle = now.since(since) >= ms(u64::from(t.idle_ms));
            }
        }
        Sample {
            trigger,
            statistics,
            queues,
            idle,
            now,
            hold_ms: t.hold_ms,
        }
    }
}

/// Protocol used to measure traffic and release thresholds.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Protocol {
    /// Entire downlink.
    All,
    /// TCP.
    Tcp,
    /// UDP.
    Udp,
    /// Other traffic.
    Other,
}
/// Boost trigger source. Release always tests throughput.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Measure {
    /// Protocol receive speed in decimal Mb/s.
    Rate,
    /// Network backlog.
    Backlog,
    /// PKTPROC downlink.
    Downlink,
    /// DIT source.
    Dit,
}
/// One transition from a lower to a higher demand.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Step<T> {
    /// Inclusive raise threshold in Mb/s or queue entries.
    pub raise: u32,
    /// Strictly below this rate, a sustained drop permits one step down.
    pub lower_mbps: u32,
    /// Desired setting, e.g. `false` to inhibit L1.
    pub value: T,
}
/// One caller-selected target and trigger. For multiple triggers acting
/// on the same target, use identical level tables and select the largest
/// [level](Self::level) before changing the provider.
pub struct Rule<'a, T> {
    base: T,
    steps: &'a [Step<T>],
    protocol: Protocol,
    measure: Measure,
    level: usize,
    retained: Option<Instant>,
}
impl<'a, T: Copy> Rule<'a, T> {
    /// Configure the transition table. Raise thresholds are strictly
    /// increasing. The downstream TP monitor has ten threshold slots.
    pub fn new(
        base: T,
        steps: &'a [Step<T>],
        protocol: Protocol,
        measure: Measure,
    ) -> Result<Self> {
        if !(1..=10).contains(&steps.len())
            || steps[0].raise == 0
            || steps.windows(2).any(|w| w[0].raise >= w[1].raise)
            || (measure == Measure::Rate && steps.iter().any(|s| s.lower_mbps > s.raise))
        {
            return Err(Invalid::Policy.into());
        }
        Ok(Self {
            base,
            steps,
            protocol,
            measure,
            level: 0,
            retained: None,
        })
    }
    /// Zero at baseline, otherwise the one-based step number.
    pub const fn level(&self) -> usize {
        self.level
    }
    /// Current desired setting. Retained across a failed or cancelled
    /// provider call, irrespective of the last applied setting.
    pub const fn target(&self) -> T {
        if self.level == 0 {
            self.base
        } else {
            self.steps[self.level - 1].value
        }
    }
    /// Forget the demand on peer loss or after draining the monitor.
    /// Returns the baseline if a release is required.
    pub fn reset(&mut self) -> Option<T> {
        let active = self.level != 0;
        self.level = 0;
        self.retained = None;
        active.then_some(self.base)
    }
    /// Jump directly to a higher level, or drop one level per hold.
    /// Returns the new setting only on a transition. Supply samples
    /// once in monotonic order on the same monitor.
    pub fn update(&mut self, s: Sample) -> Option<T> {
        let usage = match self.measure {
            Measure::Rate => s.trigger.map_or(0, |x| x.get(self.protocol)),
            Measure::Backlog => u64::from(s.queues.backlog),
            Measure::Downlink => u64::from(s.queues.downlink),
            Measure::Dit => u64::from(s.queues.dit),
        };
        let level = self
            .steps
            .partition_point(|step| u64::from(step.raise) <= usage);
        if level > self.level {
            self.level = level;
            self.retained = Some(s.now);
            return Some(self.target());
        }
        if self.level == 0 {
            return None;
        }
        if s.idle && level == 0 {
            return self.reset();
        }
        let hold = |rate: Traffic| {
            rate.get(self.protocol) >= u64::from(self.steps[self.level - 1].lower_mbps)
        };
        if level == self.level || s.trigger.is_some_and(hold) || s.statistics.is_some_and(hold) {
            self.retained = Some(s.now);
            return None;
        }
        if s.statistics.is_none() || s.now.since(self.retained?) < ms(u64::from(s.hold_ms)) {
            return None;
        }
        self.level -= 1;
        self.retained = Some(s.now);
        Some(self.target())
    }
}
