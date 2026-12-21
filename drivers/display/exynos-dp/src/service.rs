//! Receiver service over AUX and automated compliance requests.
//! linux: `exynos_drm_dp.c` dp_hpd_irq_work and dp_automated_test_irq_handler.
use crate::{
    Controller, Fault, Invalid, Lanes, Pattern, Quality, Rate, Request, Result, State, Status,
    aux::write_words, ctrl::change, regs as r,
};
use dp::dpcd as d;
use hw::{Diag, Mmio, Sleep, wait};

/// Work to schedule after an HPD IRQ.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// No topology or link change.
    Stable,
    /// A branch gained or lost a downstream sink.
    Reprobe,
    /// Stop audio and scanout before training again.
    Retrain,
}
/// Snapshot of acknowledged receiver events.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Service {
    /// Updated downstream sink count.
    pub count: u8,
    /// Device service vector 0.
    pub irq: u8,
    /// Device service vector 1 on DP 1.3+.
    pub irq2: u8,
    /// Link service vector on DP 1.3+.
    pub link_irq: u8,
    /// Receiver-reported lane status.
    pub status: Status,
    /// Recommended response to topology or channel loss.
    pub action: Action,
}
impl Service {
    /// Run [`Controller::automated_test`] when ready.
    #[must_use]
    pub const fn test(self) -> bool {
        self.irq & 2 != 0
    }
    /// Notify the authentication owner.
    #[must_use]
    pub const fn authentication(self) -> bool {
        self.irq & 4 != 0
    }
}
/// Automated request outcome.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Test {
    /// Final EDID block checksum.
    Edid(u8),
    /// PHY test pattern.
    Pattern(Quality),
    /// Trained the exact requested rate and lane count.
    Trained,
    /// Request rejected.
    Nak,
}
impl Test {
    /// ACK, NAK and optional checksum-present flag.
    #[must_use]
    pub const fn response(self) -> u8 {
        match self {
            Self::Nak => 2,
            Self::Edid(_) => 5,
            _ => 1,
        }
    }
}

impl<M: Mmio> Controller<M> {
    /// Sample receiver status and acknowledge the captured service
    /// bytes. Topology changes take precedence over link loss.
    pub async fn service(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<Service> {
        let caps = self.sink.ok_or(Invalid::State)?;
        let extended = caps.receiver.rev > 0x12;
        let (base, vector, status_addr, n) = if extended {
            (
                d::SINK_COUNT_ESI,
                d::DEVICE_SERVICE_IRQ_VECTOR_ESI0,
                d::LANE0_1_STATUS_ESI,
                3,
            )
        } else {
            (
                d::SINK_COUNT,
                d::DEVICE_SERVICE_IRQ_VECTOR,
                d::LANE0_1_STATUS,
                1,
            )
        };
        let mut bytes = [0; 4];
        self.dpcd_read(h, base, &mut bytes[..=n]).await?;
        let [raw, irq, irq2, link_irq] = bytes;
        let count = d::sink_count(raw);
        let mut status = Status([0; 6]);
        self.dpcd_read(h, status_addr, &mut status.0).await?;
        self.dpcd_write(h, vector, &bytes[1..=n]).await?;
        let action = if !caps.valid_count(count)
            || count != caps.count
            || (caps.receiver.branch && status.port_changed())
        {
            Action::Reprobe
        } else if self
            .trained
            .is_some_and(|t| !status.equalized(t.link.lanes))
        {
            Action::Retrain
        } else {
            Action::Stable
        };
        Ok(Service {
            count,
            irq,
            irq2,
            link_irq,
            status,
            action,
        })
    }

    /// Select a compliance pattern while no stream is active. Return
    /// to [`Quality::Normal`] or retrain before enabling video.
    pub fn quality(&mut self, quality: Quality) -> Result<()> {
        if self.state != State::Trained {
            return Err(Invalid::State.into());
        }
        self.testing = true;
        self.local_pattern(Pattern::Normal)?;
        let m = &self.m;
        match quality {
            Quality::Custom(bytes) => write_words(m, r::PCS_CUSTOM, &bytes),
            Quality::Cp2520 => change(m, r::PCS_EYE, |v| v.with(r::Eye::COUNT, 504))?,
            _ => {}
        }
        let (code, bypass) = quality.encode();
        change(m, r::PCS_PATTERN, |v| v.with(r::Quality::PATTERN, code))?;
        change(m, r::PCS, |v| v.with(r::Coding::BYPASS, u32::from(bypass)))?;
        self.testing = quality != Quality::Normal;
        Ok(())
    }
    async fn test_phy(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<Test> {
        let link = self.trained.ok_or(Invalid::State)?.link;
        wait::delay(h, self.cfg.timeouts.test).await;
        let mut status = Status([0; 6]);
        self.dpcd_read(h, d::LANE0_1_STATUS, &mut status.0).await?;
        let quality = match self.byte(h, d::PHY_TEST_PATTERN).await? & 7 {
            0 => Quality::Normal,
            1 => Quality::D10_2,
            2 => Quality::ErrorCount,
            3 => Quality::Prbs7,
            4 => {
                let mut custom = [0; 10];
                self.dpcd_read(h, d::TEST_80BIT_CUSTOM_PATTERN, &mut custom)
                    .await?;
                Quality::Custom(custom)
            }
            5 => Quality::Cp2520,
            _ => return Ok(Test::Nak),
        };
        let levels = status.requests(link.lanes);
        self.testing = true;
        self.drive(h, op, link, levels).await?;
        self.quality(quality)?;
        if let Some(t) = self.trained.as_mut() {
            t.levels = levels;
        }
        Ok(Test::Pattern(quality))
    }
    async fn test_link(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<Test> {
        let Ok(rate) = Rate::parse(self.byte(h, d::TEST_LINK_RATE).await?) else {
            return Ok(Test::Nak);
        };
        let Ok(lanes) = Lanes::parse(self.byte(h, d::TEST_LANE_COUNT).await? & 31) else {
            return Ok(Test::Nak);
        };
        match self.train_at(h, op, rate, lanes).await {
            Ok(_) => Ok(Test::Trained),
            Err(crate::Error::Invalid(Invalid::Link) | crate::Error::Device(Fault::Training)) => {
                Ok(Test::Nak)
            }
            Err(e) => Err(e),
        }
    }
    /// Complete an automated EDID, PHY pattern or training request.
    /// Unknown combinations are explicitly rejected. Stop audio and
    /// video before any training or PHY test.
    pub async fn automated_test(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<Test> {
        let request = self.byte(h, d::TEST_REQUEST).await?;
        let test = match request {
            1 => self.test_link(h, op).await?,
            4 => {
                let mut block = [0; 128];
                self.read_edid(h, 0, &mut block).await?;
                for n in 1..=block[126] {
                    self.read_edid(h, n, &mut block).await?;
                }
                self.dpcd_write(h, d::TEST_EDID_CHECKSUM, &[block[127]])
                    .await?;
                Test::Edid(block[127])
            }
            8 if self.state == State::Trained => self.test_phy(h, op).await?,
            _ => Test::Nak,
        };
        self.dpcd_write(h, d::TEST_RESPONSE, &[test.response()])
            .await?;
        Ok(test)
    }
}
