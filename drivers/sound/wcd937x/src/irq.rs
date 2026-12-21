//! Codec interrupt masks and write-one-to-clear service.
//! linux: wcd937x_irqs and wcd937x_handle_post_irq. The SoundWire
//! manager's IRQ handle runs on the interrupt stack. This register
//! service runs after the manager defers the alert to a worker.
use crate::{Controller, Result, error::bus, io::Io, regs as r};
use hw::{Diag, Sleep};
use soundwire::{Bus, Client, wire};

hw::flags! {
    /// Codec interrupt bits, in register order.
    pub struct Events(u32) {
        /// Button pressed.
        PRESS = 0, "MBHC_BUTTON_PRESS_DET";
        /// Button released.
        RELEASE = 1, "MBHC_BUTTON_RELEASE_DET";
        /// Electrical insertion or removal.
        ELECTRICAL = 2, "MBHC_ELECT_INS_REM_DET";
        /// Legacy electrical insertion or removal.
        LEGACY = 3, "MBHC_ELECT_INS_REM_LEG_DET";
        /// Mechanical insertion or removal.
        SWITCH = 4, "MBHC_SW_DET";
        /// Right overcurrent.
        RIGHT_OCP = 5, "HPHR_OCP_INT";
        /// Right click suppression.
        RIGHT_CNP = 6, "HPHR_CNP_INT";
        /// Left overcurrent.
        LEFT_OCP = 7, "HPHL_OCP_INT";
        /// Left click suppression.
        LEFT_CNP = 8, "HPHL_CNP_INT";
        /// Earpiece click suppression.
        EAR_CNP = 9, "EAR_CNP_INT";
        /// Earpiece short circuit.
        EAR_SHORT = 10, "EAR_SCD_INT";
        /// Auxiliary click suppression.
        AUX_CNP = 11, "AUX_CNP_INT";
        /// Auxiliary short circuit.
        AUX_SHORT = 12, "AUX_SCD_INT";
        /// Left PDM clock lost.
        LEFT_WATCHDOG = 13, "HPHL_PDM_WD_INT";
        /// Right PDM clock lost.
        RIGHT_WATCHDOG = 14, "HPHR_PDM_WD_INT";
        /// Auxiliary PDM clock lost.
        AUX_WATCHDOG = 15, "AUX_PDM_WD_INT";
        /// Regulator short circuit.
        LDO_SHORT = 16, "LDORT_SCD_INT";
        /// Moisture alert.
        MOISTURE = 17, "MBHC_MOISTURE_INT";
        /// Left surge.
        LEFT_SURGE = 18, "HPHL_SURGE_DET_INT";
        /// Right surge.
        RIGHT_SURGE = 19, "HPHR_SURGE_DET_INT";
    }
}

impl Events {
    /// Protective indicators that can remain enabled while idle.
    pub const PROTECTION: Self = Self::RIGHT_OCP
        .with(Self::LEFT_OCP)
        .with(Self::EAR_SHORT)
        .with(Self::AUX_SHORT)
        .with(Self::LDO_SHORT)
        .with(Self::LEFT_SURGE)
        .with(Self::RIGHT_SURGE);
    /// All PDM clock watchdogs.
    pub const WATCHDOGS: Self = Self::LEFT_WATCHDOG
        .with(Self::RIGHT_WATCHDOG)
        .with(Self::AUX_WATCHDOG);
    /// Jack detection and button sources.
    pub const HEADSET: Self = Self::PRESS
        .with(Self::RELEASE)
        .with(Self::SWITCH)
        .with(Self::ELECTRICAL)
        .with(Self::LEGACY)
        .with(Self::MOISTURE);
    /// Return three mask bytes with a one for each disabled interrupt.
    pub const fn masks(self) -> [u8; 3] {
        let v = (!self.0 & 0xf_ffff).to_le_bytes();
        [v[0], v[1], v[2]]
    }
}
/// Sequence numbers never repeat during one controller's lifetime.
#[derive(Default)]
pub(crate) struct Delivery {
    issued: u64,
    protection: u64,
    headset: u64,
}
impl Delivery {
    pub(crate) fn stop_playback(&mut self) {
        self.protection = self.issued;
    }
    pub(crate) fn stop_headset(&mut self) {
        self.headset = self.issued;
    }
    pub(crate) fn retire(&mut self) {
        self.stop_playback();
        self.stop_headset();
    }
    fn issue(&mut self) -> Result<u64> {
        self.issued = self.issued.checked_add(1).ok_or(crate::Invalid::Sequence)?;
        Ok(self.issued)
    }
    fn check(&self, seq: u64, after: u64) -> Result<()> {
        if seq <= after || seq > self.issued {
            return Err(crate::Invalid::Stale.into());
        }
        Ok(())
    }
}
/// One transmit-link alert snapshot. Give the unmodified snapshot
/// to the originating [Controller]. Process snapshots in order and
/// discard them on controller replacement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Interrupts {
    /// Enabled and acknowledged events.
    pub active: Events,
    /// New events seen after clearing, to be serviced again.
    pub pending: Events,
    ticket: u64,
}

async fn status<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut Io<'_, B, H>,
    enabled: Events,
) -> Result<Events> {
    let mut raw = [0; 4];
    for (i, v) in raw[..3].iter_mut().enumerate() {
        *v = io.read(r::DIGITAL_INTR_STATUS_0.at(i, 1)).await?;
    }
    Ok(Events(u32::from_le_bytes(raw) & enabled.0))
}
impl Controller {
    /// Enabled codec sources.
    pub const fn enabled(&self) -> Events {
        self.events
    }
    pub(crate) async fn mask<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut Io<'_, B, H>,
        enabled: Events,
    ) -> Result<()> {
        for (i, v) in enabled.masks().into_iter().enumerate() {
            io.write(r::DIGITAL_INTR_MASK_0.at(i, 1), v).await?;
        }
        self.events = enabled;
        Ok(())
    }
    /// Consume the implementation-defined SoundWire interrupt. Other
    /// SCP causes and per-port interrupt registers remain with the bus
    /// owner. If `pending` is nonempty schedule another pass. Once
    /// acknowledgement starts, cancellation leaves [crate::State::Changing].
    /// Mute and reset before reuse after this or a bus error.
    pub async fn interrupts<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
    ) -> Result<Interrupts> {
        self.running()?;
        let ticket = self.delivery.issue()?;
        let links = self.begin(tx, h)?;
        let result = async {
            let client = Client(links.tx);
            client
                .write(tx, h, wire::INT1, wire::IMPLEMENTATION)
                .await
                .map_err(bus)?;
            client.write(tx, h, wire::INT1, 0).await.map_err(bus)?;
            let mut io = Io::new(tx, h, links.tx);
            let active = status(&mut io, self.events).await?;
            for (i, v) in active.0.to_le_bytes()[..3].iter().copied().enumerate() {
                if v != 0 {
                    let reg = r::DIGITAL_INTR_CLEAR_0.at(i, 1);
                    io.write(reg, v).await?;
                    io.write(reg, 0).await?;
                }
            }
            let pending = if active.is_empty() {
                Events::NONE
            } else {
                status(&mut io, self.events).await?
            };
            Ok(Interrupts {
                active,
                pending,
                ticket,
            })
        }
        .await;
        self.finish(h, result)
    }
    /// Process the headset portion of an [Interrupts] snapshot once,
    /// in arrival order. The ownership check is independent of [Self::protect].
    /// Stop delivery on reset, detector reconfiguration or controller
    /// replacement. Externally sampled events can use [Self::service_jack].
    pub async fn service_jack_irq<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        irq: Interrupts,
    ) -> Result<crate::JackEvent> {
        self.delivery.check(irq.ticket, self.delivery.headset)?;
        let event = self.service_jack(tx, h, irq.active).await?;
        self.delivery.headset = irq.ticket;
        Ok(event)
    }
}

/// Outcome of a protection interrupt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protection {
    /// No output protection event.
    Unrelated,
    /// A transient headphone overcurrent was cleared.
    Rearmed(Events),
    /// Amplifiers stopped and reset required.
    Stopped(Events),
}

fn faults(events: Events) -> Events {
    Events(events.0 & (Events::PROTECTION.0 | Events::WATCHDOGS.0))
}
pub(crate) fn remaining(available: [u8; 2], events: Events) -> Option<[u8; 2]> {
    if events.is_empty()
        || !events
            .without(Events::LEFT_OCP | Events::RIGHT_OCP)
            .is_empty()
    {
        return None;
    }
    Some([
        available[0].checked_sub(u8::from(events.contains(Events::LEFT_OCP)))?,
        available[1].checked_sub(u8::from(events.contains(Events::RIGHT_OCP)))?,
    ])
}
impl Controller {
    /// Handle a protection snapshot on the worker. Mute the source first
    /// and keep it muted until the caller has checked the outcome. Only
    /// acknowledged, transient headphone overcurrents can be rearmed.
    /// A pending or repeated fault, exhausted budget, inactive channel,
    /// short circuit, surge, or clock watchdog stops the amplifiers.
    /// Reset on cancellation, control failure or [`Protection::Stopped`].
    ///
    /// linux: wcd_mbhc_hphl_ocp_irq and wcd_mbhc_hphr_ocp_irq.
    pub async fn protect<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        irq: Interrupts,
    ) -> Result<Protection> {
        self.running()?;
        let links = self.check_tx(tx, h)?;
        self.delivery.check(irq.ticket, self.delivery.protection)?;
        self.delivery.protection = irq.ticket;
        let active = faults(irq.active);
        let pending = faults(irq.pending);
        let seen = active | pending;
        if seen.is_empty() {
            return Ok(Protection::Unrelated);
        }
        let Some(next) = remaining(self.ocp, active).filter(|_| pending.is_empty()) else {
            self.emergency_stop(tx, h).await?;
            return Ok(Protection::Stopped(seen));
        };
        self.begin(tx, h)?;
        let result = async {
            let mut io = Io::new(tx, h, links.tx);
            let prior = io.read(r::HPH_OCP_CTL).await?;
            // State-machine rearm resets both channels. Preserve thresholds and timing.
            io.write(r::HPH_OCP_CTL, prior & !0x10).await?;
            // Check the low edge before driving high. A stale high bit
            // alone does not establish that the state machine reset.
            if io.read(r::HPH_OCP_CTL).await? & 0x10 != 0 {
                return Ok(active);
            }
            io.write(r::HPH_OCP_CTL, prior | 0x10).await?;
            if io.read(r::HPH_OCP_CTL).await? & 0x10 == 0 {
                return Ok(active);
            }
            status(&mut io, faults(self.events)).await
        }
        .await;
        match result {
            Ok(events) if events.is_empty() => {
                self.ocp = next;
                self.finish(h, Ok(Protection::Rearmed(active)))
            }
            Ok(events) => {
                self.emergency_stop(tx, h).await?;
                Ok(Protection::Stopped(events | active))
            }
            Err(crate::Error::Gone) => self.finish(h, Err(crate::Error::Gone)),
            Err(error) => {
                self.emergency_stop(tx, h).await?;
                Err(error)
            }
        }
    }
}

#[cfg(kani)]
#[kani::proof]
fn retired_alerts_cannot_be_consumed_in_another_session() {
    let mut delivery = Delivery {
        issued: kani::any(),
        ..Delivery::default()
    };
    let old: u64 = kani::any();
    kani::assume(old <= delivery.issued);
    delivery.retire();
    assert!(delivery.check(old, delivery.protection).is_err());
    assert!(delivery.check(old, delivery.headset).is_err());
    if let Ok(next) = delivery.issue() {
        assert!(next > old);
        assert!(delivery.check(next, delivery.protection).is_ok());
        delivery.stop_playback();
        assert!(delivery.check(next, delivery.protection).is_err());
        assert!(delivery.check(next, delivery.headset).is_ok());
    } else {
        assert_eq!(delivery.issued, u64::MAX);
    }
}
