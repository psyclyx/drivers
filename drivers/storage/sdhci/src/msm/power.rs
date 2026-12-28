//! Linux `sdhci_msm_handle_pwr_irq`, `sdhci_msm_check_power_status` and
//! `sdhci_msm_set_regulator_caps`. A W1C releases the interrupt source.
//! PWRCTL_CTL completes the actual transaction after the supplies settle.

use hw::wait::Paced;
use hw::{DmaBuffer, Fence, Hal, Mmio, wait};

use super::regs::{self as r, BUS_OFF, BUS_ON, IO_HIGH, IO_LOW, POWER};
use super::{Action, Msm, Pads, Resources, read, update};
use crate::regs::{self as hc, HostControl2, PowerControl};
use crate::wire::ocr;
use crate::{
    Controller, Error, Fault, Invalid, PowerMode, Result, SignalVoltage, Unsupported, Wait,
};

// The IRQ is cleared before the first regulator transaction. Keep
// its status until acknowledgement, even across future cancellation.
#[derive(Clone, Copy)]
pub(super) enum Pending {
    Waiting(u32),
    Clearing(u32),
    Voting(u32),
    Releasing,
}

/// Snapshot for the control owner. Recheck the live status on delivery
/// because a synchronous voltage change can consume the same request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PowerIrq {
    /// PWRCTL_STATUS source bits. Zero means the line was idle.
    pub status: u32,
}

/// Clone of the register handle for the vendor power interrupt line.
#[derive(Debug, Clone)]
pub struct PowerIrqHandle<M>(M);

impl<M: Mmio> PowerIrqHandle<M> {
    /// Mask an asserted line. Only the control owner may clear and
    /// acknowledge it, since acknowledgement commits a voltage change.
    #[inline]
    pub fn take_irq(&self) -> Result<PowerIrq> {
        let status = read(&self.0, r::PWRCTL_STATUS)? & POWER;
        if status != 0 {
            self.0.write(r::PWRCTL_MASK, 0);
            read(&self.0, r::PWRCTL_MASK)?;
        }
        Ok(PowerIrq { status })
    }
}

impl<M: Mmio, D: DmaBuffer, R: Resources> Controller<M, D, Msm<R>> {
    /// A separate handle from the ordinary SDHCI interrupt.
    #[inline]
    pub fn power_irq_handle(&self) -> PowerIrqHandle<M>
    where
        M: Clone,
    {
        PowerIrqHandle(self.regs.clone())
    }

    /// Complete the power transaction, if still pending, and unmask the
    /// line. Host-initiated power requests also run this service directly.
    pub async fn on_power_irq<H: Hal>(&mut self, h: &H, irq: PowerIrq) -> Result<()> {
        if self.platform.power_pending() {
            return self.retry_power(h).await;
        }
        if irq.status == 0 {
            return Ok(());
        }
        self.recover_clock(h).await?;
        self.service_power(h).await
    }

    /// Resume a cancelled PWRCTL transfer or failed supply recovery.
    /// Recover the transport first if necessary. No new IRQ edge is
    /// required. Repair the previous vote before replaying the captured
    /// request. Restart any enclosing identification or reset separately.
    /// For a vanished register bank call [Self::remove_host] directly.
    pub async fn retry_power<H: Hal>(&mut self, h: &H) -> Result<()> {
        let Some(pending) = self.platform.pending else {
            return Ok(());
        };
        if let Pending::Releasing = pending {
            return release(&mut self.platform).await;
        }
        if self.is_dead() {
            return Err(Error::Gone);
        }
        if let Pending::Waiting(bits) = pending {
            self.platform.pending = None;
            let result = request(self, h, bits).await;
            return self.gone_on(h, result);
        }
        self.service_power(h).await
    }

    async fn service_power<H: Hal>(&mut self, h: &H) -> Result<()> {
        let result = service(self, h).await;
        if !matches!(result, Err(Error::Gone)) && !self.platform.power_pending() {
            self.regs.write(r::PWRCTL_MASK, POWER);
            h.fence(Fence::Full);
        }
        self.gone_on(h, result.map(|_| ()))
    }
}

impl<R> Msm<R> {
    pub(super) const fn off_voltage(&self) -> SignalVoltage {
        match self.pads {
            Pads::Fixed330 => SignalVoltage::V330,
            Pads::Fixed180 | Pads::Switchable => SignalVoltage::V180,
        }
    }

    const fn on_voltage(&self) -> SignalVoltage {
        match self.pads {
            Pads::Fixed180 => SignalVoltage::V180,
            Pads::Fixed330 | Pads::Switchable => SignalVoltage::V330,
        }
    }
}

// Also used on teardown after hot removal, with no further MMIO.
pub(super) async fn release<R: Resources>(p: &mut Msm<R>) -> Result<()> {
    if matches!(p.pending, Some(Pending::Voting(_) | Pending::Releasing)) {
        p.resources.recover_power().await?;
    }
    p.pending = None;
    if p.powered {
        p.pending = Some(Pending::Releasing);
        p.resources
            .apply(Action::Power {
                vdd: None,
                signal: p.off_voltage(),
            })
            .await?;
        p.pending = None;
        p.powered = false;
        p.requested_vdd = None;
    }
    Ok(())
}

pub(super) async fn prepare<M: Mmio, D: DmaBuffer, R: Resources, H: Hal>(
    c: &mut Controller<M, D, Msm<R>>,
    h: &H,
) -> Result<()> {
    let pwr = c.regs.read(hc::POWER_CONTROL);
    if pwr.is_all_ones() {
        return Err(Error::Gone);
    }
    c.regs.write(r::PWRCTL_MASK, 0);
    c.regs.write(r::VENDOR_SPEC, 0xa9c | r::PAD_SWITCH_EN);
    update(&c.regs, r::VENDOR_SPEC3, r::FIFO_ALT_EN, 0)?;
    if c.platform.external_feedback {
        // linux: sdhci_enable_ext_fb_clk
        let fb = r::EXTERNAL_FEEDBACK;
        update(&c.regs, r::VENDOR_SPEC4, fb, fb)?;
    }
    c.regs.write(r::VENDOR_CAPABILITIES0, c.info.caps.0);
    // Preserve the power handshake for a warm handoff until RESET_ALL.
    c.platform.powered = pwr.0 & PowerControl::ON != 0;
    c.pwr = if c.platform.powered {
        pwr.0 & !PowerControl::ON
    } else {
        0
    };
    c.platform.requested_vdd = c.platform.powered.then(|| ocr::vdd_bit(c.info.ocr_avail));
    c.platform.signal = if c.platform.powered {
        c.platform.on_voltage()
    } else {
        c.platform.off_voltage()
    };
    pad(c, c.platform.signal)?;
    service(c, h).await?;
    h.fence(Fence::Full);
    c.regs.write(r::PWRCTL_MASK, POWER);
    Ok(())
}

fn pad<M: Mmio, D: DmaBuffer, R: Resources>(
    c: &Controller<M, D, Msm<R>>,
    v: SignalVoltage,
) -> Result<()> {
    let bits = if v == SignalVoltage::V180 {
        r::PAD_LOW
    } else {
        0
    };
    update(&c.regs, r::VENDOR_SPEC, r::PAD_LOW, bits)
}

fn acknowledge(status: u32, ok: bool) -> u32 {
    let mut ack = 0;
    if status & (BUS_ON | BUS_OFF) != 0 {
        ack |= if ok { r::BUS_SUCCESS } else { r::BUS_FAIL };
    }
    if status & (IO_LOW | IO_HIGH) != 0 {
        ack |= if ok { r::IO_SUCCESS } else { r::IO_FAIL };
    }
    ack
}

async fn apply<M: Mmio, D: DmaBuffer, R: Resources, H: Hal>(
    c: &mut Controller<M, D, Msm<R>>,
    h: &H,
    bits: u32,
) -> Result<()> {
    if (bits & (BUS_ON | BUS_OFF)) == (BUS_ON | BUS_OFF)
        || (bits & (IO_LOW | IO_HIGH)) == (IO_LOW | IO_HIGH)
    {
        return Err(Fault::PowerRequest(bits).into());
    }
    if c.platform.needs_power_reset() && bits & BUS_OFF == 0 {
        return Err(Invalid::PowerReset.into());
    }
    if bits & BUS_ON != 0 && !c.card_present() {
        return Err(Fault::NoCard.into());
    }
    let on = bits & BUS_ON != 0 || (c.platform.powered && bits & BUS_OFF == 0);
    if on {
        // A captured BUS_ON or voltage vote belongs to the old card.
        c.check_medium()?;
    }
    let p = &mut c.platform;
    let vdd = if on {
        Some(p.requested_vdd.ok_or(Fault::PowerRequest(bits))?)
    } else {
        None
    };
    let signal = if !on || bits & IO_LOW != 0 {
        p.off_voltage()
    } else {
        p.on_voltage()
    };
    if on
        && ((bits & IO_LOW != 0 && signal != SignalVoltage::V180)
            || (bits & IO_HIGH != 0 && signal != SignalVoltage::V330))
    {
        return Err(Unsupported::SignalVoltage.into());
    }
    let power = match vdd {
        Some(bit) => ocr::power_control_voltage(bit).ok_or(Invalid::Vdd(bit))?,
        None => 0,
    };
    p.pending = Some(Pending::Voting(bits));
    p.resources.apply(Action::Power { vdd, signal }).await?;
    p.powered = on;
    p.signal = signal;
    if bits & BUS_OFF != 0 {
        p.requested_vdd = None;
    }
    c.ios.signal_voltage = signal;
    c.pwr = power;
    c.bus_on = on;
    h.fence(Fence::Full);
    Ok(())
}

async fn service<M: Mmio, D: DmaBuffer, R: Resources, H: Hal>(
    c: &mut Controller<M, D, Msm<R>>,
    h: &H,
) -> Result<u32> {
    let live = read(&c.regs, r::PWRCTL_STATUS)? & POWER;
    let bits = match c.platform.pending {
        None if live == 0 => return Ok(0),
        None => live,
        Some(Pending::Voting(bits)) => {
            c.platform.resources.recover_power().await?;
            bits
        }
        Some(Pending::Clearing(bits)) => bits,
        Some(_) => return Err(Invalid::PowerPending.into()),
    };
    if !matches!(c.platform.pending, Some(Pending::Voting(_))) {
        c.platform.pending = Some(Pending::Clearing(bits));
        let mut pace = Paced::start(h, Wait::PowerClear { bits }, c.platform.timeouts.clear);
        let mut status = live;
        while status & bits != 0 {
            c.regs.write(r::PWRCTL_CLEAR, bits);
            h.fence(Fence::Full);
            status = read(&c.regs, r::PWRCTL_STATUS)?;
            if status & bits != 0 {
                pace.not_yet(status).await?;
            }
        }
        pace.ready(());
    }
    let result = apply(c, h, bits).await;
    if matches!(result, Err(Error::Device(Fault::Supply { .. }))) {
        // Do not reject a transition while a rail is uncertain.
        c.platform.resources.recover_power().await?;
    }
    c.platform.pending = None;
    if !matches!(result, Err(Error::Gone)) {
        // linux: sdhci_msm_handle_pwr_irq acknowledges the settled rail
        // first, then selects CORE_IO_PAD_PWR_SWITCH before rearming.
        h.fence(Fence::Full);
        if bits & (BUS_ON | BUS_OFF) != 0 && result.is_err() {
            c.platform.bus_failed = true;
        }
        c.regs
            .write(r::PWRCTL_CTL, acknowledge(bits, result.is_ok()));
        h.fence(Fence::Full);
        if result.is_ok() {
            pad(c, c.platform.signal)?;
            h.fence(Fence::Full);
        }
    }
    result.map(|()| bits)
}

async fn request<M: Mmio, D: DmaBuffer, R: Resources, H: Hal>(
    c: &mut Controller<M, D, Msm<R>>,
    h: &H,
    bits: u32,
) -> Result<()> {
    h.fence(Fence::Full);
    let mut pace = Paced::start(h, Wait::PowerRequest { bits }, c.platform.timeouts.power);
    loop {
        let status = service(c, h).await?;
        if status & bits != 0 {
            c.regs.write(r::PWRCTL_MASK, POWER);
            return pace.ready(Ok(()));
        }
        c.platform.pending = Some(Pending::Waiting(bits));
        let waited = pace.not_yet(status).await;
        c.platform.pending = None;
        if waited.is_err() {
            // POWER_CONTROL or HOST_CONTROL2 already changed. Block
            // commands and clock restart until RESET_ALL reconciles
            // the pins. A delayed PWRCTL IRQ may still arrive.
            c.platform.bus_failed = true;
        }
        waited?;
    }
}

pub(super) async fn reset_all<M: Mmio, D: DmaBuffer, R: Resources, H: Hal>(
    c: &mut Controller<M, D, Msm<R>>,
    h: &H,
) -> Result<()> {
    if c.platform.bus_failed {
        // A rejected BUS_OFF can leave POWER_CONTROL already zero. In
        // that case RESET_ALL produces no new edge, but the restored
        // votes still need withdrawing. Drain an actual request once.
        if read(&c.regs, r::PWRCTL_STATUS)? & BUS_OFF != 0 {
            request(c, h, BUS_OFF).await?;
        } else {
            release(&mut c.platform).await?;
        }
        c.platform.bus_failed = false;
    } else if c.pwr != 0 || c.platform.powered {
        request(c, h, BUS_OFF).await?;
    }
    c.platform.requested_vdd = None;
    c.platform.use_cdr = false;
    c.platform.calibrated = false;
    c.platform.phase = None;
    c.platform.core_hz = 0;
    Ok(())
}

pub(super) async fn set<M: Mmio, D: DmaBuffer, R: Resources, H: Hal>(
    c: &mut Controller<M, D, Msm<R>>,
    h: &H,
    mode: PowerMode,
    bit: u8,
) -> Result<()> {
    let on = mode != PowerMode::Off;
    let vdd = on.then_some(bit);
    if on && !c.card_present() {
        return Err(Fault::NoCard.into());
    }
    if c.platform.powered == on {
        return if on && c.platform.requested_vdd != vdd {
            Err(Invalid::Vdd(bit).into())
        } else {
            Ok(())
        };
    }
    let power = if on {
        if bit >= 32 || c.info.ocr_avail & (1 << bit) == 0 {
            return Err(Invalid::Vdd(bit).into());
        }
        ocr::power_control_voltage(bit).ok_or(Invalid::Vdd(bit))?
    } else {
        0
    };
    let desired = if on { power | PowerControl::ON } else { 0 };
    c.platform.requested_vdd = vdd.or(c.platform.requested_vdd);
    c.regs.write(hc::POWER_CONTROL, PowerControl(desired));
    request(c, h, if on { BUS_ON } else { BUS_OFF }).await?;
    c.pwr = power;
    c.bus_on = on;
    c.platform.requested_vdd = vdd;
    c.ios.signal_voltage = c.platform.signal;
    Ok(())
}

pub(super) async fn voltage<M: Mmio, D: DmaBuffer, R: Resources, H: Hal>(
    c: &mut Controller<M, D, Msm<R>>,
    h: &H,
    v: SignalVoltage,
) -> Result<()> {
    let low = match v {
        SignalVoltage::V180 if c.info.signaling_180 => true,
        SignalVoltage::V330 if c.info.signaling_330 => false,
        _ => return Err(Unsupported::SignalVoltage.into()),
    };
    let old = c.regs.read(hc::HOST_CONTROL2);
    if old.is_all_ones() {
        return Err(Error::Gone);
    }
    if old.is_set(HostControl2::VDD_180) != low {
        c.regs.write(
            hc::HOST_CONTROL2,
            old.with(HostControl2::VDD_180, u16::from(low)),
        );
        if c.platform.powered {
            request(c, h, if low { IO_LOW } else { IO_HIGH }).await?;
        }
        if !low {
            wait::delay(h, c.cfg.timeouts.signal_voltage_settle).await;
        }
        let actual = c.regs.read(hc::HOST_CONTROL2);
        if actual.is_all_ones() {
            return Err(Error::Gone);
        }
        if actual.is_set(HostControl2::VDD_180) != low {
            return Err(Fault::VoltageSwitchFailed.into());
        }
    }
    if c.platform.powered && c.platform.signal != v {
        return Err(Fault::VoltageSwitchFailed.into());
    }
    c.ios.signal_voltage = v;
    Ok(())
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(4)]
fn acknowledgement_only_answers_requested_domains() {
    let status: u32 = kani::any();
    let accepted = kani::any();
    let ack = acknowledge(status, accepted);
    for (request, yes, no) in [
        (BUS_ON | BUS_OFF, r::BUS_SUCCESS, r::BUS_FAIL),
        (IO_LOW | IO_HIGH, r::IO_SUCCESS, r::IO_FAIL),
    ] {
        let requested = status & request != 0;
        assert_eq!(ack & yes != 0, requested && accepted);
        assert_eq!(ack & no != 0, requested && !accepted);
    }
}
