//! Nonblocking ALRM1 release on a shared INTB.
//!
//! linux: max77779_fg_irq_thread_fn and MAX77779_FG_TICLR_MS.
//! Up to 351 ms can elapse before the alarm line drops. Keep only
//! the gauge masked for 500 ms. The host services other children in
//! the meantime and calls [`Controller::rearm_gauge`] at the deadline.
use super::{Controller, INTSRC_STS, Source, State};
use crate::{Gauge, Invalid, Result, error::bus};
use hw::{Diag, Instant, Sleep, lifecycle::enter, time::ms};
use i2c::{Addr, I2c};

const LINE: u8 = Source::Gauge.bit();

hw::flags! {
    /// Gauge interrupt status in FG_INT_STS order.
    pub struct Alerts(u16){
        /// Power-on reset. Complete battery model initialization first.
        RESET=1,"PONR";
        /// Below minimum current.
        CURRENT_LOW=2,"Imn";
        /// Battery absent. A live indication.
        ABSENT=3,"Bst";
        /// Above maximum current.
        CURRENT_HIGH=6,"Imx";
        /// Integer charge percentage changed.
        SOC=7,"dSOCi";
        /// Low battery voltage.
        VOLTAGE_LOW=8,"Vmn";
        /// Low battery temperature.
        TEMP_LOW=9,"Tmn";
        /// Low state of charge.
        SOC_LOW=10,"Smn";
        /// Battery insertion.
        INSERTED=11,"Bi";
        /// High battery voltage.
        VOLTAGE_HIGH=12,"Vmx";
        /// High battery temperature.
        TEMP_HIGH=13,"Tmx";
        /// High state of charge.
        SOC_HIGH=14,"Smx";
        /// Battery removal.
        REMOVED=15,"Br";
    }
}
impl Alerts {
    /// Sources with programmable forwarding.
    pub const MASK: Self = Self(0xffce);
    /// Write-one-to-clear events. A reset is cleared by model load.
    pub const EVENTS: Self = Self::MASK.without(Self::RESET).without(Self::ABSENT);
}

/// Forwarding state for the fuel gauge. The configured INTB sources
/// can change while an alert is held.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Alarm {
    /// Delivery follows the configured parent mask.
    Ready,
    /// A mask change or protected acknowledgement for this gauge is incomplete.
    Interrupted(Addr),
    /// Gauge target and absolute deadline. Other children remain available.
    Waiting(Addr, Instant),
}
impl Alarm {
    pub(super) const fn enabled(self, mask: u8) -> u8 {
        match self {
            Self::Ready => mask,
            _ => mask & !LINE,
        }
    }
}

impl Controller {
    /// Current gauge hold, retained across changes to the parent mask.
    pub const fn alarm(&self) -> Alarm {
        self.alarm
    }

    /// Mask just the gauge and acknowledge the events the host has
    /// processed. Do not include RESET or ABSENT. Reload the model on
    /// reset and check pack presence separately. After a failed or
    /// cancelled operation, drain the transport and use [`Self::rearm_gauge`]
    /// before another gauge operation. Do not replay a stale W1C.
    pub async fn ack_gauge<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        gauge: &mut Gauge,
        handled: Alerts,
    ) -> Result<Instant> {
        self.running()?;
        if self.alarm != Alarm::Ready || self.enabled & LINE == 0 {
            return Err(Invalid::State.into());
        }
        if handled.is_empty() || !Alerts::EVENTS.contains(handled) {
            return Err(Invalid::Mask.into());
        }
        if gauge.c.addr == self.c.addr {
            return Err(Invalid::Service.into());
        }
        self.alarm = Alarm::Interrupted(gauge.c.addr);
        self.unmask(b, h, self.enabled).await?;
        gauge.ack(b, h, handled.0).await?;
        let until = h.now() + ms(500);
        self.alarm = Alarm::Waiting(gauge.c.addr, until);
        Ok(until)
    }

    /// Recover any interrupted acknowledgement and restore forwarding
    /// at expiry. Return the next deadline or `None` when finished.
    /// Newly latched alerts survive the hold. After completion check
    /// [`Gauge::alerts`] and the parent before enabling host delivery.
    pub async fn rearm_gauge<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        gauge: &mut Gauge,
    ) -> Result<Option<Instant>> {
        self.can_mask()?;
        match self.alarm {
            Alarm::Ready => {
                self.running()?;
                return Ok(None);
            }
            Alarm::Interrupted(a) | Alarm::Waiting(a, _) if a != gauge.c.addr => {
                return Err(Invalid::Service.into());
            }
            Alarm::Interrupted(_) => {
                self.unmask(b, h, self.enabled).await?;
                gauge.secure(b, h).await?;
                let until = h.now() + ms(500);
                self.alarm = Alarm::Waiting(gauge.c.addr, until);
                return Ok(Some(until));
            }
            Alarm::Waiting(_, until) if h.now() < until => {
                self.running()?;
                return Ok(Some(until));
            }
            Alarm::Waiting(_, _) => {}
        }
        // Do not retire the parent latch if another child event exists.
        // Forward the latest requested mask, even after a lost reply.
        if gauge.alerts(b, h).await?.is_empty() {
            self.c
                .write_reg8(b, h, INTSRC_STS, LINE)
                .await
                .map_err(bus)?;
        }
        self.forward(b, h, self.enabled).await?;
        self.alarm = Alarm::Ready;
        enter(h, &mut self.state, State::Running);
        Ok(None)
    }
}

#[cfg(kani)]
#[kani::proof]
fn masks_are_disjoint() {
    let sources: u8 = kani::any();
    let cause = Alerts(kani::any());
    let addr = i2c::Addr::new(0x36);
    let wait = Alarm::Waiting(addr, Instant::from_nanos(kani::any()));
    for active in [Alarm::Interrupted(addr), wait] {
        assert_eq!(active.enabled(sources) & LINE, 0);
        assert_eq!(active.enabled(sources) | LINE, sources | LINE);
    }
    assert_eq!(Alarm::Ready.enabled(sources), sources);
    let writable = Alerts(cause.0 & Alerts::EVENTS.0);
    assert!(!writable.intersects(Alerts::RESET.with(Alerts::ABSENT)));
    assert!(Alerts::MASK.contains(writable));
    assert_eq!(writable.0, cause.0 & 0xffc4);
}
