//! Codec interrupt masks and write-one-to-clear service.
//! linux: wcd939x_irqs and wcd939x_handle_post_irq. The SoundWire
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
        /// Left pulse density clock lost.
        LEFT_WATCHDOG = 13, "HPHL_PDM_WD_INT";
        /// Right pulse density clock lost.
        RIGHT_WATCHDOG = 14, "HPHR_PDM_WD_INT";
        /// Earpiece pulse density clock lost.
        EAR_WATCHDOG = 15, "EAR_PDM_WD_INT";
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
        .with(Self::LEFT_SURGE)
        .with(Self::RIGHT_SURGE);
    /// Bits of the headset block.
    pub const HEADSET: Self = Self::PRESS
        .with(Self::RELEASE)
        .with(Self::ELECTRICAL)
        .with(Self::LEGACY)
        .with(Self::SWITCH)
        .with(Self::MOISTURE);
    /// All pulse density clock watchdogs.
    pub const WATCHDOGS: Self = Self::LEFT_WATCHDOG
        .with(Self::RIGHT_WATCHDOG)
        .with(Self::EAR_WATCHDOG);
    /// Return three mask bytes with a one for each disabled interrupt.
    pub const fn masks(self) -> [u8; 3] {
        let v = (!self.0 & 0xff_ffff).to_le_bytes();
        [v[0], v[1], v[2]]
    }
}
/// One transmit-link alert snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Interrupts {
    /// Enabled and acknowledged events.
    pub active: Events,
    /// New events seen after clearing, to be serviced again.
    pub pending: Events,
}
impl Interrupts {
    /// Events that require the amplifiers to stop.
    pub const fn faults(self) -> Events {
        const STOP: u32 = Events::PROTECTION.0 | Events::WATCHDOGS.0;
        Events((self.active.0 | self.pending.0) & STOP)
    }
}
async fn status<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut Io<'_, B, H>,
    enabled: Events,
) -> Result<Events> {
    let mut raw = [0; 4];
    for (i, v) in raw[..3].iter_mut().enumerate() {
        *v = io.read(r::INTR_STATUS_0.at(i, 1)).await?;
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
            io.write(r::INTR_MASK_0.at(i, 1), v).await?;
        }
        self.events = enabled;
        Ok(())
    }
    /// Consume the implementation-defined SoundWire interrupt. Other
    /// SCP causes and per-port interrupt registers remain with the bus
    /// owner. If `pending` is nonempty schedule another pass. Once
    /// acknowledgement starts, cancellation leaves [`crate::State::Changing`].
    /// Mute and reset before reuse after this or a bus error.
    pub async fn interrupts<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
    ) -> Result<Interrupts> {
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
                    let reg = r::INTR_CLEAR_0.at(i, 1);
                    io.write(reg, v).await?;
                    io.write(reg, 0).await?;
                }
            }
            let pending = if active.is_empty() {
                Events::NONE
            } else {
                status(&mut io, self.events).await?
            };
            Ok(Interrupts { active, pending })
        }
        .await;
        self.finish(h, result)
    }
    /// Stop every amplifier if a snapshot reports an overcurrent, short
    /// circuit, surge or lost clock. Mute the source first. Returns the
    /// faults. A nonempty result requires [`Self::reset`] before reuse.
    pub async fn protect<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        irq: Interrupts,
    ) -> Result<Events> {
        let faults = irq.faults();
        if !faults.is_empty() {
            self.emergency_stop(tx, h).await?;
        }
        Ok(faults)
    }
}
