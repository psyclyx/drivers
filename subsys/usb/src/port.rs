//! The port connection machine: `hub_port_connect`'s debounce and its
//! enumeration attempts (with the power cycle halfway) as a synchronous
//! state machine, D5.5 of cohesion pass 4.
//!
//! Linux runs `hub_port_debounce` and the `PORT_INIT_TRIES` loop inside
//! the hub's workqueue, sleeping in place. Here the decisions are a value:
//! [`PortMachine`] takes what was observed and the current time and returns
//! the next [`Action`]: read the port at an instant, clear the connect
//! change, run one `port_init` attempt, switch power off or on. The
//! caller performs it however it likes. A 2 s debounce is a deadline the
//! caller holds ([`Action::Poll`]'s `at`), not a borrow of the host or
//! the hub: an event loop can service other ports and devices meanwhile.
//! [`enumerate::port_connect`](crate::enumerate::port_connect) is the
//! async wrapper that performs every action in order.
//!
//! The machine measures stability in time, not in counted steps: Linux
//! adds `HUB_DEBOUNCE_STEP` per stable look after a 25 ms `msleep`, which
//! is the same when every sleep lasts a step, and stays right when the
//! caller looks early or late (a `Sleep` may return early).

use core::time::Duration;

use hw::Instant;

use crate::ctrl::Config;
use crate::wire::hub::{PortChange, PortStatus};

/// `hub_port_debounce` as a value: feed it every port status read; it
/// says when to look again and when the connection is stable.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Debounce {
    start: Instant,
    deadline: Instant,
    poll: Duration,
    stable_for: Duration,
    must_be_connected: bool,
    /// The connection state being timed and since when it was stable.
    since: Option<(bool, Instant)>,
}

/// What [`Debounce::on_status`] decided.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DebounceStep {
    /// Clear C_PORT_CONNECTION first when `clear_connect_change`, then
    /// read the port status again at `at` (no earlier is useful).
    Poll {
        /// When to look again.
        at: Instant,
        /// Clear the connect-change bit now (Linux clears it each time it
        /// sees it).
        clear_connect_change: bool,
    },
    /// The connection was stable for `debounce_stable`: this status.
    Stable(PortStatus),
    /// `HUB_DEBOUNCE_TIMEOUT` passed without a stable connection
    /// ("connect-debounce failed"); the last status read. Clear
    /// C_PORT_CONNECTION first when `clear_connect_change`.
    Failed {
        /// The last status.
        status: PortStatus,
        /// Clear the connect-change bit now.
        clear_connect_change: bool,
    },
}

impl Debounce {
    /// Start debouncing at `now` with `cfg.timeouts.debounce` (limit and
    /// step) and `debounce_stable`. With `must_be_connected` only a stable
    /// *connected* state counts.
    #[must_use]
    pub const fn new(now: Instant, cfg: &Config, must_be_connected: bool) -> Self {
        let t = &cfg.timeouts;
        Self {
            start: now,
            deadline: t.debounce.deadline(now),
            poll: t.debounce.poll,
            stable_for: t.debounce_stable,
            must_be_connected,
            since: None,
        }
    }

    /// One look at the port (Linux `hub_port_debounce`'s loop body).
    pub fn on_status(
        &mut self,
        now: Instant,
        status: PortStatus,
        change: PortChange,
    ) -> DebounceStep {
        let connected = status.connected();
        let changed = change.any(PortChange::CONNECTION);
        match self.since {
            Some((c, since)) if !changed && c == connected => {
                if self.must_be_connected && !connected {
                    // Not counting: a disconnected port does not age.
                    self.since = Some((c, now));
                } else if now.since(since) >= self.stable_for {
                    return DebounceStep::Stable(status);
                }
            }
            _ => self.since = Some((connected, now)),
        }
        if now >= self.deadline {
            return DebounceStep::Failed {
                status,
                clear_connect_change: changed,
            };
        }
        DebounceStep::Poll {
            at: now.saturating_add(self.poll).min(self.deadline),
            clear_connect_change: changed,
        }
    }

    /// How long the debounce has run at `now` (for a diagnostic line).
    #[must_use]
    pub const fn elapsed(&self, now: Instant) -> Duration {
        now.since(self.start)
    }
}

/// The next thing [`PortMachine`]'s caller does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// Debouncing: clear C_PORT_CONNECTION if asked, then read the port
    /// status at `at` and call [`PortMachine::on_status`].
    Poll {
        /// When to look.
        at: Instant,
        /// Clear the connect-change bit first.
        clear_connect_change: bool,
    },
    /// The connection settled (or debounce failed, and then `status` shows
    /// no connection, as `hub_port_connect` treats it). The caller checks
    /// whether a device is there to enumerate (connected, not removed by
    /// software) and calls [`PortMachine::start`] or stops.
    Settled {
        /// The port status to judge.
        status: PortStatus,
        /// Debounce failed ("connect-debounce failed").
        debounce_failed: bool,
        /// Clear the connect-change bit first.
        clear_connect_change: bool,
    },
    /// Run enumeration attempt `attempt` (`hub_port_init(.., retry_counter)`),
    /// then call [`PortMachine::on_init`].
    Init {
        /// 0-based attempt.
        attempt: u8,
    },
    /// Switch port power off and call [`PortMachine::on_power`] at `until`
    /// (`hub_port_connect`: "attempt power cycle", twice the power-good
    /// delay).
    PowerOff {
        /// When power may come back.
        until: Instant,
    },
    /// Switch port power on and call [`PortMachine::on_power`] at `until`
    /// (the power-good delay).
    PowerOn {
        /// When the next attempt may start.
        until: Instant,
    },
    /// Every attempt failed ("unable to enumerate USB device"): disable the
    /// port.
    GiveUp,
    /// An attempt succeeded, or the caller stopped: nothing more to do.
    Done,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    Debounce(Debounce),
    Settled,
    Attempt(u8),
    PowerOff(u8),
    PowerOn(u8),
    Done,
}

/// `hub_port_connect` for one port as a synchronous machine: debounce (if
/// the change bits ask for it), then up to `cfg.retries.port_init`
/// enumeration attempts with a power cycle after attempt
/// `(tries - 1) / 2`. See the [module docs](self).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PortMachine {
    phase: Phase,
    tries: u8,
    power_good: Duration,
}

impl PortMachine {
    /// A connect or enable change on a port, seen at `now` with `status`
    /// and `change` (what `port_event` returned). `power_good` is the
    /// hub's power-on-to-power-good delay
    /// ([`Hub::power_on_good_delay`](crate::hub::Hub::power_on_good_delay)).
    /// Returns the machine and its first action.
    #[must_use]
    pub fn connect(
        now: Instant,
        cfg: &Config,
        power_good: Duration,
        status: PortStatus,
        change: PortChange,
    ) -> (Self, Action) {
        let mut m = Self {
            phase: Phase::Settled,
            tries: cfg.retries.port_init,
            power_good,
        };
        if change.any(PortChange::CONNECTION | PortChange::ENABLE) {
            m.phase = Phase::Debounce(Debounce::new(now, cfg, false));
            (
                m,
                Action::Poll {
                    at: now,
                    clear_connect_change: false,
                },
            )
        } else {
            (
                m,
                Action::Settled {
                    status,
                    debounce_failed: false,
                    clear_connect_change: false,
                },
            )
        }
    }

    /// A port status read for an [`Action::Poll`].
    pub fn on_status(&mut self, now: Instant, status: PortStatus, change: PortChange) -> Action {
        let Phase::Debounce(d) = &mut self.phase else {
            return Action::Done;
        };
        match d.on_status(now, status, change) {
            DebounceStep::Poll {
                at,
                clear_connect_change,
            } => Action::Poll {
                at,
                clear_connect_change,
            },
            DebounceStep::Stable(status) => {
                self.phase = Phase::Settled;
                Action::Settled {
                    status,
                    debounce_failed: false,
                    clear_connect_change: false,
                }
            }
            DebounceStep::Failed {
                status,
                clear_connect_change,
            } => {
                self.phase = Phase::Settled;
                Action::Settled {
                    status: PortStatus(status.0 & !PortStatus::CONNECTION),
                    debounce_failed: true,
                    clear_connect_change,
                }
            }
        }
    }

    /// After [`Action::Settled`] showed a device to enumerate: the first
    /// attempt (or [`Action::GiveUp`] with no attempts configured).
    pub fn start(&mut self) -> Action {
        if self.phase != Phase::Settled {
            return Action::Done;
        }
        self.attempt(0)
    }

    fn attempt(&mut self, n: u8) -> Action {
        if n >= self.tries {
            self.phase = Phase::Done;
            return Action::GiveUp;
        }
        self.phase = Phase::Attempt(n);
        Action::Init { attempt: n }
    }

    /// The outcome of an [`Action::Init`]: `Ok` ends the machine; an
    /// error that makes retrying pointless (`retry == false`: the device
    /// or host is gone, not really SuperSpeed, a bus-powered hub on bus
    /// power, unsupported) gives up; otherwise the next attempt, with the
    /// power cycle after attempt `(tries - 1) / 2`.
    pub fn on_init(&mut self, now: Instant, ok: bool, retry: bool) -> Action {
        let Phase::Attempt(n) = self.phase else {
            return Action::Done;
        };
        if ok {
            self.phase = Phase::Done;
            return Action::Done;
        }
        if !retry {
            self.phase = Phase::Done;
            return Action::GiveUp;
        }
        // linux: hub_port_connect(): "if (i == (PORT_INIT_TRIES - 1) / 2)"
        // power cycle the port.
        if n == self.tries.saturating_sub(1) / 2 {
            self.phase = Phase::PowerOff(n);
            return Action::PowerOff {
                until: now.saturating_add(self.power_good.saturating_mul(2)),
            };
        }
        self.attempt(n + 1)
    }

    /// A power step finished (at or after its `until`).
    pub fn on_power(&mut self, now: Instant) -> Action {
        match self.phase {
            Phase::PowerOff(n) => {
                self.phase = Phase::PowerOn(n);
                Action::PowerOn {
                    until: now.saturating_add(self.power_good),
                }
            }
            Phase::PowerOn(n) => self.attempt(n + 1),
            _ => Action::Done,
        }
    }

    /// The caller ended the machine (nothing to enumerate).
    pub fn stop(&mut self) {
        self.phase = Phase::Done;
    }

    /// Finished (an attempt succeeded, it gave up, or it was stopped).
    #[must_use]
    pub const fn is_done(&self) -> bool {
        matches!(self.phase, Phase::Done)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::time::ms;
    use proptest::prelude::*;
    use std::vec::Vec;

    fn at(t_ms: u64) -> Instant {
        Instant::from_nanos(t_ms * 1_000_000)
    }
    const CONN: PortStatus = PortStatus(PortStatus::CONNECTION);
    const NONE: PortChange = PortChange(0);
    const CSC: PortChange = PortChange(PortChange::CONNECTION);

    /// Linux's loop, step-counted, over `looks` taken exactly a step apart.
    fn linux(looks: &[(bool, bool)], must: bool) -> (usize, bool) {
        let cfg = Config::LINUX;
        let step = cfg.timeouts.debounce.poll;
        let (mut total, mut stable) = (Duration::ZERO, Duration::ZERO);
        let mut connection: Option<bool> = None;
        for (i, &(conn, csc)) in looks.iter().enumerate() {
            if !csc && connection == Some(conn) {
                if !must || conn {
                    stable += step;
                }
                if stable >= cfg.timeouts.debounce_stable {
                    return (i, true);
                }
            } else {
                stable = Duration::ZERO;
                connection = Some(conn);
            }
            if total >= cfg.timeouts.debounce.limit {
                return (i, false);
            }
            total += step;
        }
        (looks.len(), false)
    }

    proptest! {
        /// Polled exactly when it asks, the machine stops at the same
        /// look with the same verdict as Linux's step-counted loop.
        #[test]
        fn debounce_matches_linux(
            looks in prop::collection::vec((any::<bool>(), prop::bool::weighted(0.1)), 0..120),
            must: bool,
        ) {
            let cfg = Config::LINUX;
            let mut d = Debounce::new(at(0), &cfg, must);
            let mut now = at(0);
            let mut got = (looks.len(), false);
            for (i, &(conn, csc)) in looks.iter().enumerate() {
                let s = if conn { CONN } else { PortStatus(0) };
                let c = if csc { CSC } else { NONE };
                match d.on_status(now, s, c) {
                    DebounceStep::Poll { at, clear_connect_change } => {
                        prop_assert_eq!(clear_connect_change, csc);
                        prop_assert_eq!(at, now + cfg.timeouts.debounce.poll);
                        now = at;
                    }
                    DebounceStep::Stable(st) => { prop_assert_eq!(st, s); got = (i, true); break; }
                    DebounceStep::Failed { .. } => { got = (i, false); break; }
                }
            }
            prop_assert_eq!(got, linux(&looks, must));
        }

        /// Attempts run in order, the power cycle happens once, after
        /// attempt (tries - 1) / 2, and the machine always ends.
        #[test]
        fn attempts_follow_hub_port_connect(tries in 0u8..8, fail_at in prop::collection::vec(any::<bool>(), 8)) {
            let cfg = Config { retries: crate::ctrl::Retries { port_init: tries, ..Config::LINUX.retries }, ..Config::LINUX };
            let (mut m, a) = PortMachine::connect(at(0), &cfg, ms(100), CONN, NONE);
            prop_assert_eq!(a, Action::Settled { status: CONN, debounce_failed: false, clear_connect_change: false });
            let mut a = m.start();
            let mut seen = Vec::new();
            let mut cycles = 0;
            for _ in 0..40 {
                match a {
                    Action::Init { attempt } => {
                        seen.push(attempt);
                        let ok = !fail_at[usize::from(attempt)];
                        a = m.on_init(at(0), ok, true);
                        if ok { prop_assert_eq!(a, Action::Done); }
                    }
                    Action::PowerOff { .. } => { cycles += 1; prop_assert_eq!(seen.last().copied(), Some(tries.saturating_sub(1) / 2)); a = m.on_power(at(0)); }
                    Action::PowerOn { .. } => a = m.on_power(at(0)),
                    Action::GiveUp | Action::Done => break,
                    _ => prop_assert!(false, "{a:?}"),
                }
            }
            prop_assert!(m.is_done());
            prop_assert!(cycles <= 1);
            let want: Vec<u8> = (0..tries).take_while(|&i| i == 0 || fail_at[usize::from(i - 1)]).collect();
            prop_assert_eq!(seen, want);
        }
    }

    #[test]
    fn debounce_waits_for_stability_and_gives_up_at_the_deadline() {
        let cfg = Config::LINUX;
        let (mut m, a) = PortMachine::connect(at(0), &cfg, ms(100), CONN, CSC);
        assert_eq!(
            a,
            Action::Poll {
                at: at(0),
                clear_connect_change: false
            }
        );
        // First look sees the change: clear it.
        assert_eq!(
            m.on_status(at(0), CONN, CSC),
            Action::Poll {
                at: at(25),
                clear_connect_change: true
            }
        );
        // The connection is timed from the first look (Linux sets
        // `connection` there); 100 ms of it later it is debounced.
        assert!(matches!(
            m.on_status(at(25), CONN, NONE),
            Action::Poll { .. }
        ));
        assert!(matches!(
            m.on_status(at(75), CONN, NONE),
            Action::Poll { .. }
        ));
        assert_eq!(
            m.on_status(at(100), CONN, NONE),
            Action::Settled {
                status: CONN,
                debounce_failed: false,
                clear_connect_change: false
            }
        );
        assert_eq!(m.start(), Action::Init { attempt: 0 });
        // A flapping port never settles: failure at the 2 s deadline, as
        // a disconnected status.
        let (mut m, _) = PortMachine::connect(at(0), &cfg, ms(100), CONN, CSC);
        let mut now = at(0);
        let last = loop {
            match m.on_status(now, CONN, CSC) {
                Action::Poll { at, .. } => now = at,
                a => break a,
            }
        };
        assert_eq!(now, at(2000));
        assert_eq!(
            last,
            Action::Settled {
                status: PortStatus(0),
                debounce_failed: true,
                clear_connect_change: true
            }
        );
    }
}
