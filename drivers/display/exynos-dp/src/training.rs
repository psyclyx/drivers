//! Receiver discovery and bounded main-link training.
//! linux: `exynos_drm_dp.c` dp_link_up, dp_do_full_link_training.
use crate::{
    Controller, Drive, Error, Fault, Invalid, Link, Pattern, Rate, Request, Result, Sink, State,
    Status, Unsupported, Wait,
    ctrl::{apply, change, verify},
    regs as r,
};
use core::time::Duration;
use dp::dpcd as d;
use hw::{Diag, Mmio, Sleep, lifecycle::enter, time::us, wait};

/// Receiver and downstream port discovery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capabilities {
    /// Receiver capability block, using extended capabilities if present.
    pub receiver: Sink,
    /// Receiver advertises FEC.
    pub fec: bool,
    /// DSC capability, advisory only.
    pub dsc: bool,
    /// Number of connected downstream sinks.
    pub count: u8,
    /// First sixteen bytes of the downstream port descriptor area.
    pub downstream: [u8; 16],
}
impl Capabilities {
    /// Reject impossible counts while allowing an empty branch.
    #[must_use]
    pub const fn valid_count(self, n: u8) -> bool {
        if self.receiver.branch {
            n <= self.receiver.ports.saturating_add(1)
        } else {
            n == 1
        }
    }
    /// linux: dp_get_training_interval_us. LINK observes a longer
    /// minimum than the protocol floor for clock recovery.
    #[must_use]
    pub const fn interval(self) -> Duration {
        match self.receiver.interval {
            0 => us(400),
            i @ 1..=4 => us(4000 << (i - 1)),
            _ => us(4000),
        }
    }
}
/// Successful training result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Training {
    /// Selected link, including any fallback.
    pub link: Link,
    /// Final voltage swing and pre-emphasis per lane.
    pub levels: [Drive; 4],
    /// Number of link combinations attempted.
    pub attempts: u8,
    /// Equalizer pattern chosen for this sink.
    pub equalizer: Pattern,
}

/// Pattern number at LINK and scrambling bypass. TPS4 has distinct
/// encodings on the wire (7) and at LINK (5).
#[must_use]
pub const fn pattern(p: Pattern) -> (u32, bool) {
    match p {
        Pattern::Normal => (0, false),
        Pattern::Tps1 => (1, true),
        Pattern::Tps2 => (2, true),
        Pattern::Tps3 => (3, true),
        Pattern::Tps4 => (5, false),
    }
}

impl<M: Mmio> Controller<M> {
    async fn optional_byte(&mut self, h: &(impl Sleep + Diag + ?Sized), addr: u32) -> Result<u8> {
        match self.byte(h, addr).await {
            Err(Error::Device(Fault::Aux { status: 1 | 7, .. })) => Ok(0),
            other => other,
        }
    }
    async fn power(&mut self, h: &(impl Sleep + Diag + ?Sized), rev: u8, up: bool) -> Result<()> {
        if rev >= 0x11 {
            let v = self.byte(h, d::SET_POWER).await? & !7;
            self.dpcd_write(h, d::SET_POWER, &[v | if up { 1 } else { 2 }])
                .await?;
            wait::delay(h, self.cfg.timeouts.power).await;
        }
        Ok(())
    }
    /// Read receiver capabilities and power up the sink. Call again
    /// after a topology change with video and audio stopped.
    pub async fn probe(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<Capabilities> {
        if !matches!(self.state, State::Aux | State::Standby | State::Trained) || self.testing {
            return Err(Invalid::State.into());
        }
        self.sink = None;
        self.trained = None;
        enter(h, &mut self.state, State::Aux);
        self.fec(false)?;
        let mut bytes = [0; d::CAP_SIZE];
        self.dpcd_read(h, d::REV, &mut bytes).await?;
        if bytes[14] & 0x80 != 0 {
            self.dpcd_read(h, d::EXT_REV, &mut bytes).await?;
        }
        // linux: dp_link_up limits backwards-compatible links to HBR3.
        if bytes[0] >= 0x14 && bytes[1] > Rate::Hbr3 as u8 {
            bytes[1] = Rate::Hbr3 as u8;
        }
        let receiver = Sink::parse(&bytes).map_err(Fault::Sink)?;
        let fec = receiver.rev >= 0x14 && self.optional_byte(h, d::FEC_CAPABILITY).await? & 1 != 0;
        let dsc = receiver.rev >= 0x14 && self.optional_byte(h, d::DSC_SUPPORT).await? & 1 != 0;
        self.power(h, receiver.rev, true).await?;
        let count = d::sink_count(self.byte(h, d::SINK_COUNT).await?);
        let mut downstream = [0; 16];
        if receiver.branch {
            self.dpcd_read(h, d::DOWNSTREAM_PORT_0, &mut downstream)
                .await?;
        }
        let caps = Capabilities {
            receiver,
            fec,
            dsc,
            count,
            downstream,
        };
        if !caps.valid_count(count) {
            return Err(Fault::Topology(count).into());
        }
        self.sink = Some(caps);
        Ok(caps)
    }
    /// Request D0 or D3 without shutting down AUX. Retrain afterwards.
    pub async fn sink_power(&mut self, h: &(impl Sleep + Diag + ?Sized), up: bool) -> Result<()> {
        if !matches!(self.state, State::Aux | State::Standby | State::Trained) || self.testing {
            return Err(Invalid::State.into());
        }
        let sink = self.sink.ok_or(Invalid::State)?;
        self.trained = None;
        enter(h, &mut self.state, State::Standby);
        self.fec(false)?;
        self.power(h, sink.receiver.rev, up).await?;
        if up {
            enter(h, &mut self.state, State::Aux);
        }
        Ok(())
    }
    // linux: dp_fec_init. Negotiated FEC may still be unavailable on a
    // bridge. A NAK or a missing ready bit disables the optional feature.
    async fn fec_ready(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<bool> {
        let r = async {
            self.dpcd_write(h, d::FEC_STATUS, &[3]).await?;
            self.dpcd_write(h, d::FEC_CONFIGURATION, &[1]).await?;
            self.byte(h, d::FEC_CONFIGURATION).await
        }
        .await;
        match r {
            Err(Error::Device(Fault::Aux { status: 1 | 7, .. })) => Ok(false),
            other => other.map(|v| v & 1 != 0),
        }
    }
    fn fec(&self, enabled: bool) -> Result<()> {
        let m = &self.m;
        let on = u32::from(enabled);
        change(m, r::PCS_DEBUG, |v| {
            v.with(r::Decode::ON, on).with(r::Decode::OFF, on)
        })?;
        change(m, r::HDCP13_HIDDEN, |v| {
            v.with(r::Hold::LINE, on).with(r::Hold::CIPHER, on)
        })?;
        change(m, r::PCS, |v| {
            v.with(r::Coding::FEC, on).with(r::Coding::FEC_READY, on)
        })?;
        verify(m, r::PCS, 0x300, on * 0x300)
    }
    pub(crate) fn local_pattern(&self, p: Pattern) -> Result<()> {
        let (code, bypass) = pattern(p);
        change(&self.m, r::PCS_PATTERN, |v| v.without(r::Quality::PATTERN))?;
        change(&self.m, r::PCS, |v| {
            v.with(r::Coding::TRAIN, code)
                .with(r::Coding::BIT_SWAP, 1)
                .with(r::Coding::BYPASS, u32::from(bypass))
        })
    }
    async fn set_pattern(&mut self, h: &(impl Sleep + Diag + ?Sized), p: Pattern) -> Result<()> {
        self.local_pattern(p)?;
        self.dpcd_write(h, d::TRAINING_PATTERN_SET, &[p.encode()])
            .await
    }
    async fn prepare(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        link: Link,
    ) -> Result<()> {
        self.dpcd_write(h, d::TRAINING_PATTERN_SET, &[0]).await?;
        self.configure(h, op, link).await?;
        change(&self.m, r::MAIN, |v| {
            v.with(r::Stream::ENHANCED, u32::from(link.enhanced))
        })?;
        change(&self.m, r::FUNCTION, |v| v.with(r::Function::VIDEO, 1))?;
        change(&self.m, r::PCS, |v| {
            v.with(r::Coding::FEC_READY, u32::from(link.fec))
        })?;
        self.dpcd_write(h, d::LINK_BW_SET, &link.config()).await?;
        self.dpcd_write(h, d::DOWNSPREAD_CTRL, &link.coding()).await
    }
    pub(crate) async fn drive(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        link: Link,
        levels: [Drive; 4],
    ) -> Result<()> {
        apply(op, Request::Drive(levels)).await?;
        let encoded = levels.map(Drive::encode);
        self.dpcd_write(h, d::TRAINING_LANE0_SET, &encoded[..link.lanes.count()])
            .await
    }
    // linux: dp_do_link_training_cr and dp_do_link_training_eq. Give
    // maximum swing one attempt. Permit at most five repeated requests,
    // ten total CR attempts and six EQ attempts per combination.
    async fn attempt(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        caps: Capabilities,
        candidate: &mut Training,
    ) -> Result<bool> {
        let link = candidate.link;
        let n = link.lanes;
        self.prepare(h, op, link).await?;
        for p in [Pattern::Tps1, candidate.equalizer] {
            self.set_pattern(h, p).await?;
            let cr = p == Pattern::Tps1;
            let mut same = 0;
            let mut success = false;
            for _ in 0..if cr { 10 } else { 6 } {
                let current = candidate.levels;
                self.drive(h, op, link, current).await?;
                wait::delay(h, caps.interval()).await;
                let mut bytes = [0; 6];
                self.dpcd_read(h, d::LANE0_1_STATUS, &mut bytes).await?;
                let status = Status(bytes);
                let recovered = status.clock_recovered(n);
                if (cr && recovered) || (!cr && status.equalized(n)) {
                    success = true;
                    break;
                }
                if !cr && !recovered {
                    return Ok(false);
                }
                candidate.levels = status.requests(n);
                if cr {
                    if current[..n.count()]
                        .iter()
                        .zip(status.lanes())
                        .any(|(level, flags)| flags & 1 == 0 && level.swing() == 3)
                    {
                        return Ok(false);
                    }
                    same = if candidate.levels == current {
                        same + 1
                    } else {
                        0
                    };
                    if same == 5 {
                        return Ok(false);
                    }
                }
            }
            if !success {
                return Ok(false);
            }
        }
        Ok(true)
    }
    async fn negotiate(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        caps: Capabilities,
        mut link: Link,
        fallback: bool,
    ) -> Result<Training> {
        self.fec(false)?;
        if link.fec {
            link.fec = self.fec_ready(h).await?;
        }
        let max_rate = link.rate;
        let mut attempts = 0;
        loop {
            attempts += 1;
            let mut candidate = Training {
                link,
                levels: [Drive::ZERO; 4],
                attempts,
                equalizer: caps.receiver.equalizer(),
            };
            if self.attempt(h, op, caps, &mut candidate).await? {
                self.set_pattern(h, Pattern::Normal).await?;
                self.fec(link.fec)?;
                return Ok(candidate);
            }
            link = link
                .lower(max_rate)
                .filter(|_| fallback)
                .ok_or(Fault::Training)?;
        }
    }
    /// Train the best supported link. Reduce the rate before halving
    /// lane count on each unsuccessful combination.
    pub async fn train(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<Training> {
        self.do_train(h, op, None).await
    }
    /// Train one precise rate and lane count without fallback. This is
    /// also the compliance-test path.
    pub async fn train_at(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        rate: Rate,
        lanes: dp::Lanes,
    ) -> Result<Training> {
        self.do_train(h, op, Some((rate, lanes))).await
    }
    async fn do_train(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        exact: Option<(Rate, dp::Lanes)>,
    ) -> Result<Training> {
        if !matches!(self.state, State::Aux | State::Trained) {
            return Err(Invalid::State.into());
        }
        let caps = self.sink.ok_or(Invalid::State)?;
        if caps.count == 0 {
            return Err(Unsupported::Empty.into());
        }
        let mut link = caps.receiver.negotiate(self.cfg.source, caps.fec);
        if let Some((rate, lanes)) = exact {
            if rate > link.rate || lanes > link.lanes {
                return Err(Invalid::Link.into());
            }
            link.rate = rate;
            link.lanes = lanes;
        }
        self.trained = None;
        self.testing = false;
        enter(h, &mut self.state, State::Training);
        let result = self.negotiate(h, op, caps, link, exact.is_none()).await;
        let state = match result {
            Ok(t) => {
                self.trained = Some(t);
                State::Trained
            }
            Err(Error::Gone) => State::Failed,
            Err(e) => {
                // linux: dp_do_full_link_training restores normal data
                // at both ends even on exhausted fallback.
                let cleanup = self.set_pattern(h, Pattern::Normal).await;
                let retry = cleanup.is_ok() && e == Error::Device(Fault::Training);
                hw::ignore(h, Wait::Release, cleanup);
                if retry { State::Aux } else { State::Failed }
            }
        };
        enter(h, &mut self.state, state);
        result
    }
}
