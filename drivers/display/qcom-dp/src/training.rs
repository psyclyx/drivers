//! Receiver discovery and main link training.
//!
//! linux: dp_ctrl.c dp_ctrl_link_setup, dp_ctrl_link_train and dp_panel.c
//! dp_panel_read_dpcd.
use crate::{
    Controller, Error, Fault, Invalid, Lanes, Link, Pattern, Rate, Request, Result, Sink, State,
    Status, Unsupported, Wait,
    ctrl::{Vote, change, read},
    phy,
    regs::{
        DP_CONFIGURATION_CTRL, DP_LOGICAL2PHYSICAL_LANE_MAPPING, DP_MAINLINK_CTRL,
        DP_MAINLINK_LEVELS, DP_MAINLINK_READY, DP_PHY_PD_CTL, DP_STATE_CTRL, DP_SW_RESET,
    },
};
use dp::{Drive, dpcd as d};
use hw::{Diag, Mmio, Sleep, lifecycle::enter, wait};

/// Revision from which the strongest swing and the board codes apply.
const FULL_SWING: u32 = 0x1002_0003;
/// linux: fec_en, fec_seq_mode, sde_flush and fb_boundary_sel.
const FEC_ON: u32 = 1 << 12 | 1 << 22 | 1 << 23 | 1 << 24 | 1 << 25;
const FEC_OFF: u32 = 1 << 12 | 1 << 23 | 1 << 24;

/// Receiver discovery.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capabilities {
    /// Receiver capability block.
    pub receiver: Sink,
    /// The receiver corrects errors.
    pub fec: bool,
    /// Monitors behind the receiver.
    pub count: u8,
}
/// A working main link.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Training {
    /// Rate, lanes and options.
    pub link: Link,
    /// Drive of all lanes.
    pub drive: Drive,
    /// Trials used.
    pub trials: u8,
}
/// Why one trial ended without a link.
enum Miss {
    /// Try again with the settings in place.
    Again,
    /// Lower the rate first.
    Slower,
}

/// Strongest request of all lanes within the drive budget.
/// linux: dp_link_adjust_levels.
#[must_use]
pub fn adjust(status: Status, lanes: Lanes, limit: u8) -> Drive {
    let requests = status.requests(lanes);
    let requests = &requests[..lanes.count()];
    let max = |f: fn(Drive) -> u8| requests.iter().map(|d| f(*d)).max().unwrap_or(0);
    let swing = max(Drive::swing).min(limit);
    let pre = max(Drive::pre).min(3 - swing);
    Drive::new(swing, pre).unwrap_or(Drive::ZERO)
}
/// Leading lanes with a recovered clock, as a lane count.
/// linux: dp_ctrl_get_active_lanes.
#[must_use]
pub fn active(status: Status, lanes: Lanes) -> Option<Lanes> {
    let n = status.lanes()[..lanes.count()]
        .iter()
        .take_while(|v| *v & 1 != 0)
        .count();
    match n {
        0 => None,
        1 => Some(Lanes::One),
        2 | 3 => Some(Lanes::Two),
        _ => Some(Lanes::Four),
    }
}

impl<M: Mmio, P: Mmio> Controller<M, P> {
    /// Wake the sink and read its capabilities.
    pub async fn probe(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<Capabilities> {
        if !matches!(self.state, State::Aux | State::Trained) {
            return Err(Invalid::State.into());
        }
        let mut raw = [0; d::CAP_SIZE];
        self.dpcd_read(h, d::REV, &mut raw).await?;
        if raw[14] & 0x80 != 0 {
            self.dpcd_read(h, d::EXT_REV, &mut raw).await?;
        }
        // linux: dp_panel_read_dpcd limits newer receivers to HBR3.
        raw[1] = raw[1].min(Rate::Hbr3 as u8);
        let receiver = Sink::parse(&raw).map_err(Fault::Sink)?;
        if receiver.rev >= 0x11 {
            // linux: dp_link_power_up.
            let v = self.byte(h, d::SET_POWER).await?;
            self.dpcd_write(h, d::SET_POWER, &[v & !3 | 1]).await?;
            wait::delay(h, self.cfg.timeouts.power).await;
        }
        let fec = receiver.rev >= 0x14 && self.byte(h, d::FEC_CAPABILITY).await? & 1 != 0;
        let count = d::sink_count(self.byte(h, d::SINK_COUNT).await?);
        let sink = Capabilities {
            receiver,
            fec,
            count,
        };
        self.sink = Some(sink);
        Ok(sink)
    }
    /// Put the sink to sleep or wake it. Retrain after waking.
    pub async fn sink_power(&mut self, h: &(impl Sleep + Diag + ?Sized), on: bool) -> Result<()> {
        if !matches!(self.state, State::Aux | State::Trained) {
            return Err(Invalid::State.into());
        }
        let sink = self.sink.ok_or(Invalid::State)?;
        if sink.receiver.rev >= 0x11 {
            let v = self.byte(h, d::SET_POWER).await?;
            let bits = if on { 1 } else { 2 };
            self.dpcd_write(h, d::SET_POWER, &[v & !3 | bits]).await?;
            wait::delay(h, self.cfg.timeouts.power).await;
        }
        Ok(())
    }
    /// Six status bytes of the sink. Read them after an attention event.
    pub async fn status(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<Status> {
        let mut raw = [0; 6];
        self.dpcd_read(h, d::LANE0_1_STATUS, &mut raw).await?;
        Ok(Status(raw))
    }
    pub(crate) fn fec(&self, on: bool) -> Result<()> {
        // linux: dp_catalog_ctrl_fec_config.
        if on {
            change(&self.m, DP_MAINLINK_CTRL, FEC_ON, FEC_ON)
        } else {
            change(&self.m, DP_MAINLINK_CTRL, FEC_OFF, 0)
        }
    }
    // linux: dp_catalog_ctrl_mainlink_ctrl.
    fn main_link(&self, on: bool) -> Result<()> {
        let m = &self.m;
        let v = read(m, DP_MAINLINK_CTRL)? & !3;
        if on {
            for bits in [0, 2, 0, 1] {
                m.write(DP_MAINLINK_CTRL, v | bits);
            }
        } else {
            m.write(DP_MAINLINK_CTRL, v);
        }
        Ok(())
    }
    // linux: dp_ctrl_configure_source_link_params.
    fn source(&self, lanes: Lanes) -> Result<()> {
        let m = &self.m;
        m.write(DP_LOGICAL2PHYSICAL_LANE_MAPPING, 0xe4);
        // Single stream. linux: dp_catalog_ctrl_mst_config.
        change(m, DP_MAINLINK_CTRL, 1 << 8 | 1 << 26, 0)?;
        // linux: dp_catalog_ctrl_config_ctrl. Bit 10 is the eDP scrambler
        // seed, set after reset.
        change(
            m,
            DP_CONFIGURATION_CTRL,
            3 << 4 | 1 << 10,
            (lanes as u32 - 1) << 4,
        )?;
        change(m, DP_MAINLINK_CTRL, 0, 1 << 25)?;
        // linux: dp_catalog_ctrl_mainlink_levels.
        let level = match lanes {
            Lanes::One => 14,
            Lanes::Two => 8,
            Lanes::Four => 5,
        };
        change(m, DP_MAINLINK_LEVELS, !0xfe0, level)?;
        self.main_link(true)
    }
    // linux: dp_ctrl_enable_link_clock.
    async fn open_link(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        link: Link,
        reserved: Lanes,
    ) -> Result<()> {
        self.rate = link.rate;
        let (flipped, t) = (self.cfg.flipped, self.cfg.timeouts);
        phy::configure(&self.p, link.rate, reserved, flipped)?;
        if link.rate == Rate::Hbr3 {
            self.vote(op, Vote::Rail, true).await?;
        }
        phy::enable(h, &self.p, &t).await?;
        self.vote(op, Vote::Link, true).await?;
        phy::lanes(h, &self.p, link.lanes, flipped, &t).await?;
        self.source(link.lanes)
    }
    // linux: dp_ctrl_off.
    pub(crate) async fn close_link(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        removed: bool,
    ) -> Result<()> {
        let powered = !removed && self.votes.status(Vote::Power as u8) != Some(false);
        if powered && self.votes.status(Vote::Link as u8) != Some(false) {
            self.fec(false)?;
            self.main_link(false)?;
            self.m.write(DP_STATE_CTRL, 0);
            read(&self.m, DP_STATE_CTRL)?;
        }
        self.trained = None;
        self.vote(op, Vote::Link, false).await?;
        if powered {
            phy::disable(&self.p);
            read(&self.p, DP_PHY_PD_CTL)?;
        }
        self.vote(op, Vote::Rail, false).await
    }
    // linux: dp_catalog_ctrl_reset.
    async fn link_reset(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        change(&self.m, DP_SW_RESET, 1, 1)?;
        read(&self.m, DP_SW_RESET)?;
        wait::delay(h, self.cfg.timeouts.reset).await;
        change(&self.m, DP_SW_RESET, 1, 0)
    }
    // linux: dp_catalog_ctrl_set_pattern, dp_ctrl_update_sink_pattern.
    async fn pattern(&mut self, h: &(impl Sleep + Diag + ?Sized), pattern: Pattern) -> Result<()> {
        let bit = match pattern {
            Pattern::Normal => None,
            Pattern::Tps1 => Some(0),
            Pattern::Tps2 => Some(1),
            Pattern::Tps3 => Some(2),
            Pattern::Tps4 => Some(3),
        };
        let m = &self.m;
        m.write(DP_STATE_CTRL, 0);
        if let Some(bit) = bit {
            m.write(DP_STATE_CTRL, 1 << bit);
            let bound = self.cfg.timeouts.pattern;
            let sent = wait::until(h, Wait::Pattern, bound, || {
                match read(m, DP_MAINLINK_READY) {
                    Ok(v) if v >> (bit + 3) & 1 == 0 => None,
                    r => Some(r.map(|_| ())),
                }
            })
            .await;
            // Linux only reports a missing pattern. The sink decides.
            match sent {
                Ok(r) => r?,
                Err(e) => hw::ignore(h, Wait::Pattern, Err::<(), Error>(e.into())),
            }
        }
        self.dpcd_write(h, d::TRAINING_PATTERN_SET, &[pattern.encode()])
            .await
    }
    /// One phase of training. `Ok(None)` is success.
    /// linux: dp_ctrl_link_training_1 and dp_ctrl_link_training_2.
    async fn phase(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        link: Link,
        pattern: Pattern,
        drive: &mut Drive,
    ) -> Result<Option<Status>> {
        let receiver = self.sink.ok_or(Invalid::State)?.receiver;
        let recovery = pattern == Pattern::Tps1;
        let limit = if self.version >= FULL_SWING { 3 } else { 2 };
        let levels = if link.rate >= Rate::Hbr2 {
            self.cfg.high
        } else {
            self.cfg.low
        };
        let mut first = true;
        let mut same = 0;
        loop {
            phy::drive(&self.p, &levels, *drive);
            if first {
                self.pattern(h, pattern).await?;
                first = false;
            }
            let set = [drive.encode(); 4];
            self.dpcd_write(h, d::TRAINING_LANE0_SET, &set[..link.lanes.count()])
                .await?;
            wait::delay(h, receiver.delay(recovery)).await;
            let status = self.status(h).await?;
            let recovered = status.clock_recovered(link.lanes);
            let done = if recovery {
                recovered
            } else {
                status.equalized(link.lanes)
            };
            if done {
                return Ok(None);
            }
            let next = adjust(status, link.lanes, limit);
            // Clock recovery ends at the strongest swing or after five
            // tries at one swing, equalization after six tries.
            let over = if recovery {
                same = if next.swing() == drive.swing() {
                    same + 1
                } else {
                    0
                };
                drive.swing() == limit || same == 5
            } else {
                same += 1;
                !recovered || same > 5
            };
            if over {
                return Ok(Some(status));
            }
            *drive = next;
        }
    }
    /// Train with fixed settings. linux: dp_ctrl_setup_main_link.
    async fn trial(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        link: &mut Link,
        best: Link,
        equalizer: Pattern,
    ) -> Result<core::result::Result<Drive, Miss>> {
        self.link_reset(h).await?;
        if link.fec {
            self.dpcd_write(h, d::FEC_CONFIGURATION, &[1]).await?;
        }
        self.dpcd_write(h, d::LINK_BW_SET, &link.config()).await?;
        self.dpcd_write(h, d::DOWNSPREAD_CTRL, &link.coding())
            .await?;
        self.fec(false)?;
        let receiver = self.sink.ok_or(Invalid::State)?.receiver;
        let mut drive = Drive::ZERO;
        let mut miss = None;
        if let Some(status) = self.phase(h, *link, Pattern::Tps1, &mut drive).await? {
            miss = Some(Miss::Slower);
            // linux: at the lowest rate, keep the lanes that work.
            if link.rate == Rate::Rbr
                && let Some(lanes) = active(status, link.lanes)
            {
                *link = Link { lanes, ..best };
                miss = Some(Miss::Again);
            }
        } else if let Some(status) = self.phase(h, *link, equalizer, &mut drive).await? {
            miss = Some(Miss::Slower);
            // linux: dp_ctrl_lane_count_down_shift.
            if status.clock_recovered(link.lanes) && receiver.rev == 0x14 {
                let lanes = match link.lanes {
                    Lanes::Four => Some(Lanes::Two),
                    Lanes::Two => Some(Lanes::One),
                    // Linux repeats the trial unchanged if the best link has
                    // one lane. A lower rate is the only change left.
                    Lanes::One => None,
                };
                if let Some(lanes) = lanes {
                    link.lanes = lanes;
                    miss = Some(Miss::Again);
                }
            }
        }
        // linux: dp_ctrl_clear_training_pattern.
        self.pattern(h, Pattern::Normal).await?;
        wait::delay(h, receiver.delay(false)).await;
        Ok(miss.map_or(Ok(drive), Err))
    }
    // linux: dp_ctrl_link_setup.
    async fn negotiate(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        best: Link,
        strongest: Pattern,
    ) -> Result<Training> {
        let mut link = best;
        let mut equalizer = strongest;
        for trials in 1..=self.cfg.timeouts.trials {
            // The reserved count selects the PHY power, not the link.
            self.open_link(h, op, link, best.lanes).await?;
            let used = link;
            match self.trial(h, &mut link, best, equalizer).await? {
                Ok(drive) => {
                    return Ok(Training {
                        link: used,
                        drive,
                        trials,
                    });
                }
                Err(Miss::Again) => {}
                Err(Miss::Slower) => link.rate = link.rate.lower().unwrap_or(Rate::Rbr),
            }
            if trials % 10 == 0 {
                link = best;
                equalizer = match strongest {
                    Pattern::Tps4 => Pattern::Tps3,
                    _ => Pattern::Tps2,
                };
            }
            self.close_link(op, false).await?;
            wait::delay(h, self.cfg.timeouts.trial).await;
        }
        Err(Fault::Training.into())
    }
    /// Train the main link, starting with the best common settings.
    pub async fn train(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<Training> {
        if !matches!(self.state, State::Aux | State::Trained) {
            return Err(Invalid::State.into());
        }
        let sink = self.sink.ok_or(Invalid::State)?;
        if sink.count == 0 {
            return Err(Unsupported::Empty.into());
        }
        let best = sink.receiver.negotiate(self.cfg.source, sink.fec);
        enter(h, &mut self.state, State::Training);
        let r = async {
            self.close_link(op, false).await?;
            self.negotiate(h, op, best, sink.receiver.equalizer()).await
        }
        .await;
        let next = match &r {
            Ok(t) => {
                self.trained = Some(*t);
                State::Trained
            }
            Err(e) => {
                let gone = *e == Error::Gone;
                let cleanup = self.close_link(op, gone).await;
                let clean = cleanup.is_ok() && !gone;
                hw::ignore(h, Wait::Release, cleanup);
                if clean { State::Aux } else { State::Failed }
            }
        };
        enter(h, &mut self.state, next);
        r
    }
    /// Train again with the settings in use. linux: dp_ctrl_link_retrain.
    pub(crate) async fn retrain(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let sink = self.sink.ok_or(Invalid::State)?;
        let mut training = self.trained.ok_or(Invalid::State)?;
        let mut link = training.link;
        let equalizer = sink.receiver.equalizer();
        let Ok(drive) = self.trial(h, &mut link, training.link, equalizer).await? else {
            return Err(Fault::Retrain.into());
        };
        training.drive = drive;
        self.trained = Some(training);
        Ok(())
    }
}
