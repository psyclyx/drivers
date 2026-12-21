//! Charge taper decisions for a caller-scheduled worker.
//! linux: smb1398_taper_work. The owner resolves the separate maximum
//! battery current, primary converter current and input current votes.
/// End-of-charge voting thresholds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Taper {
    /// Minimum input current per pump.
    pub minimum_ua: u32,
    /// Battery current below which the second pump drops out.
    pub disable_secondary_ua: u32,
    /// Primary charger input ceiling while tapering in CC.
    pub cc_main_ua: u32,
    /// Reduction per ordinary tick.
    pub step_ua: u32,
    /// Reduction per constant-current tick.
    pub cc_step_ua: u32,
}

/// Effective limits before the next scheduled tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Float voltage.
    pub voltage_uv: u32,
    /// Battery charge current.
    pub charge_ua: u32,
    /// Main charger share.
    pub main_ua: u32,
    /// Adapter in constant-current mode.
    pub cc: bool,
    /// Battery in adaptive charging.
    pub adaptive: bool,
    /// Both pumps enabled.
    pub paired: bool,
}

/// One set of votes. A new charge cycle or higher float voltage
/// clears the taper votes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Votes {
    /// Maximum charge current.
    pub charge_ua: Option<u32>,
    /// Maximum main charger input current.
    pub main_ua: Option<u32>,
    /// Block the secondary converter.
    pub single: bool,
    /// Disable both charge pumps.
    pub disable: bool,
}
/// Progress across scheduled samples. Reset on disconnect.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Progress {
    voltage_uv: Option<u32>,
    votes: Votes,
}
impl Taper {
    /// Downstream taper increments and current thresholds.
    pub const LINUX: Self = Self {
        minimum_ua: 1_000_000,
        disable_secondary_ua: 3_000_000,
        cc_main_ua: 500_000,
        step_ua: 100_000,
        cc_step_ua: 200_000,
    };
    /// Apply one tick. The input current budget remains a hard ceiling
    /// even when the adapter provides closed-loop current regulation.
    pub fn step(self, progress: &mut Progress, input: Sample) -> Votes {
        let previous = progress.voltage_uv.replace(input.voltage_uv);
        if previous.is_some_and(|v| input.voltage_uv > v) {
            progress.votes = Votes::default();
        } else if input.adaptive && !progress.votes.disable {
            let delta = if input.cc {
                self.cc_step_ua
            } else {
                self.step_ua
            };
            let next = input.charge_ua.saturating_sub(delta);
            let available = next.saturating_sub(input.main_ua);
            if available < self.minimum_ua.saturating_mul(2) {
                progress.votes = Votes {
                    disable: true,
                    single: true,
                    ..Votes::default()
                };
            } else {
                let single =
                    progress.votes.single || input.paired && available < self.disable_secondary_ua;
                progress.votes = Votes {
                    charge_ua: Some(next),
                    main_ua: (single && input.cc).then_some(self.cc_main_ua),
                    single,
                    disable: false,
                };
            }
        }
        progress.votes
    }
}
