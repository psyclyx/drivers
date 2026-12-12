//! The Application Processing Engine: the management processor on
//! 5761/5717/5719/5720/5762 boards that shares the PHY, the GRC and NIC
//! SRAM with the driver (Linux `tg3_ape_lock_init()`, `tg3_ape_lock()`,
//! `tg3_ape_unlock()`, `tg3_ape_event_lock()`, `tg3_ape_send_event()`,
//! `tg3_ape_driver_state_change()`, `tg3_send_ape_heartbeat()`).
//!
//! The locks are request/grant register pairs in BAR2, one per resource;
//! the driver requests by writing its bit, owns the resource while the
//! grant reads back exactly that bit, and releases by writing the bit to
//! the grant register. Events are a pending bit in APE shared memory and a
//! doorbell.

use hw::bits::Field;
use hw::{Diag, Mmio, Reg, Sleep, wait};

use crate::chip::ApeLocks;
use crate::ctx::Hw;
use crate::error::{Error, Fault, Result, Wait};
use crate::regs::{
    TG3_APE_EVENT, TG3_APE_EVENT_STATUS, TG3_APE_FW_STATUS, TG3_APE_HOST_BEHAVIOR,
    TG3_APE_HOST_DRIVER_ID, TG3_APE_HOST_DRVR_STATE, TG3_APE_HOST_HEARTBEAT_COUNT,
    TG3_APE_HOST_INIT_COUNT, TG3_APE_HOST_SEG_LEN, TG3_APE_HOST_SEG_SIG, TG3_APE_HOST_WOL_SPEED,
    TG3_APE_LOCK_GRANT, TG3_APE_LOCK_REQ, TG3_APE_PER_LOCK_GRANT, TG3_APE_PER_LOCK_REQ,
    TG3_APE_SEG_SIG, ape,
};

/// `TG3_APE_LOCK_*`: the shared resources.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Lock {
    /// `TG3_APE_LOCK_PHY0`.
    Phy0 = 0,
    /// `TG3_APE_LOCK_GRC`.
    Grc = 1,
    /// `TG3_APE_LOCK_PHY1`.
    Phy1 = 2,
    /// `TG3_APE_LOCK_PHY2`.
    Phy2 = 3,
    /// `TG3_APE_LOCK_MEM`.
    Mem = 4,
    /// `TG3_APE_LOCK_PHY3`.
    Phy3 = 5,
    /// `TG3_APE_LOCK_GPIO`.
    Gpio = 7,
}

impl Lock {
    /// `tg3_phy_probe()`: the PHY lock of PCI function `pci_fn`.
    #[must_use]
    pub const fn phy(pci_fn: u8) -> Self {
        match pci_fn & 3 {
            0 => Lock::Phy0,
            1 => Lock::Phy1,
            2 => Lock::Phy2,
            _ => Lock::Phy3,
        }
    }
    const fn is_phy(self) -> bool {
        matches!(self, Lock::Phy0 | Lock::Phy1 | Lock::Phy2 | Lock::Phy3)
    }
}

/// `RESET_KIND_*`, as the APE and the bootcode see a reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResetKind {
    /// `RESET_KIND_SHUTDOWN`.
    Shutdown,
    /// `RESET_KIND_INIT`.
    Init,
    /// `RESET_KIND_SUSPEND`.
    Suspend,
}

/// `TG3_MAJ_NUM`/`TG3_MIN_NUM`: the driver version the APE is told
/// (`APE_HOST_DRIVER_ID_MAGIC(3, 137)`).
pub const DRIVER_ID: u32 = ape::HOST_DRIVER_ID_LINUX | (3 << 16) | (137 << 8);

/// The APE as the driver sees it: which lock registers, which function,
/// and the heartbeat count (`tp->ape_hb`). Present only when the bootcode
/// enabled the APE (`TG3_FLAG_ENABLE_APE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ape {
    /// The lock register layout.
    pub locks: ApeLocks,
    /// `tp->pci_fn`.
    pub pci_fn: u8,
    /// `tp->ape_hb`.
    pub heartbeat: u32,
}

impl Ape {
    /// `tg3_ape_lock()`'s request bit: the driver's bit for the PHY locks
    /// and function 0, `1 << pci_fn` otherwise. `None` for the GPIO lock on
    /// a 5761 (which has none: success without a request).
    #[must_use]
    pub const fn bit(&self, lock: Lock) -> Option<u32> {
        if matches!(lock, Lock::Gpio) && matches!(self.locks, ApeLocks::Legacy) {
            return None;
        }
        Some(if lock.is_phy() || self.pci_fn == 0 {
            ape::LOCK_DRIVER
        } else {
            1 << self.pci_fn
        })
    }

    const fn regs(self, lock: Lock) -> (Reg<u32>, Reg<u32>) {
        let i = lock as usize;
        match self.locks {
            ApeLocks::Legacy => (TG3_APE_LOCK_REQ.at(i, 4), TG3_APE_LOCK_GRANT.at(i, 4)),
            ApeLocks::PerFunction => (
                TG3_APE_PER_LOCK_REQ.at(i, 4),
                TG3_APE_PER_LOCK_GRANT.at(i, 4),
            ),
        }
    }
}

/// `tg3_ape_lock_init()`: "Make sure the driver hasn't any stale locks":
/// release every lock this function could hold.
pub fn lock_init<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, a: &Ape) {
    let Some(regs) = hw.ape else { return };
    for lock in [
        Lock::Phy0,
        Lock::Grc,
        Lock::Phy1,
        Lock::Phy2,
        Lock::Mem,
        Lock::Phy3,
        Lock::Gpio,
    ] {
        let bit = if lock.is_phy() || a.pci_fn == 0 {
            ape::LOCK_DRIVER
        } else {
            1 << a.pci_fn
        };
        regs.write(a.regs(lock).1, bit);
    }
}

/// `tg3_ape_lock()`: request `lock` and wait up to a millisecond for the
/// grant; on a timeout revoke the request and fail
/// ([`Fault::ApeBusy`]). Nothing without an APE.
pub async fn lock<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    a: Option<&Ape>,
    lock: Lock,
) -> Result<()> {
    let (Some(a), Some(regs)) = (a, hw.ape) else {
        return Ok(());
    };
    let Some(bit) = a.bit(lock) else {
        return Ok(());
    };
    let (req, gnt) = a.regs(lock);
    regs.write(req, bit);
    match wait::field(
        hw.hal,
        Wait::ApeLock,
        regs,
        gnt,
        Field::new(0, 32),
        bit,
        hw.t.ape_lock,
    )
    .await
    {
        Ok(_) => Ok(()),
        Err(wait::Waited::Gone { .. }) => Err(Error::Gone),
        Err(wait::Waited::TimedOut { .. }) => {
            // linux: "Revoke the lock request."
            regs.write(gnt, bit);
            Err(Fault::ApeBusy(lock as u8).into())
        }
    }
}

/// `tg3_ape_unlock()`.
pub fn unlock<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, a: Option<&Ape>, lock: Lock) {
    let (Some(a), Some(regs)) = (a, hw.ape) else {
        return;
    };
    let Some(bit) = a.bit(lock) else { return };
    regs.write(a.regs(lock).1, bit);
}

/// `tg3_ape_event_lock()`: take the memory lock while no event is
/// pending, within `bound` (re-taking the lock between looks, as Linux
/// does). On success the memory lock is held.
async fn event_lock<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    a: &Ape,
    regs: &M,
) -> Result<()> {
    let mut w = wait::Paced::start(hw.hal, Wait::ApeEvent, hw.t.ape_event);
    loop {
        lock(hw, Some(a), Lock::Mem).await?;
        let st = regs.read(TG3_APE_EVENT_STATUS);
        if st == u32::MAX {
            unlock(hw, Some(a), Lock::Mem);
            return Err(Error::Gone);
        }
        if st & ape::EVENT_STATUS_EVENT_PENDING == 0 {
            let _ = w.ready(st);
            return Ok(());
        }
        unlock(hw, Some(a), Lock::Mem);
        w.not_yet(st).await?;
    }
}

/// `tg3_ape_send_event()`: check the APE's signature and readiness
/// ([`Fault::ApeNotReady`], Linux `-EAGAIN`), take the event lock, post
/// `event | APE_EVENT_STATUS_EVENT_PENDING`, release, ring `APE_EVENT_1`.
pub async fn send_event<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    a: &Ape,
    event: u32,
) -> Result<()> {
    let Some(regs) = hw.ape else { return Ok(()) };
    let sig = regs.read(TG3_APE_SEG_SIG);
    if sig == u32::MAX {
        return Err(Error::Gone);
    }
    if sig != ape::SEG_SIG_MAGIC || regs.read(TG3_APE_FW_STATUS) & ape::FW_STATUS_READY == 0 {
        return Err(Fault::ApeNotReady.into());
    }
    event_lock(hw, a, regs).await?;
    regs.write(
        TG3_APE_EVENT_STATUS,
        event | ape::EVENT_STATUS_EVENT_PENDING,
    );
    unlock(hw, Some(a), Lock::Mem);
    regs.write(TG3_APE_EVENT, ape::EVENT_1);
    Ok(())
}

/// `tg3_ape_driver_state_change()`: tell the APE the driver is starting
/// (the host segment, the init count, the driver id, "no PHY lock"
/// behaviour) or unloading (with Wake-on-LAN or not). The event's failure
/// is the caller's to ignore (Linux does).
pub async fn driver_state_change<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    a: &mut Ape,
    kind: ResetKind,
    wol: bool,
) -> Result<()> {
    let Some(regs) = hw.ape else { return Ok(()) };
    let event = match kind {
        ResetKind::Init => {
            regs.write(TG3_APE_HOST_HEARTBEAT_COUNT, a.heartbeat);
            a.heartbeat = a.heartbeat.wrapping_add(1);
            regs.write(TG3_APE_HOST_SEG_SIG, ape::HOST_SEG_SIG_MAGIC);
            regs.write(TG3_APE_HOST_SEG_LEN, ape::HOST_SEG_LEN_MAGIC);
            let n = regs.read(TG3_APE_HOST_INIT_COUNT);
            regs.write(TG3_APE_HOST_INIT_COUNT, n.wrapping_add(1));
            regs.write(TG3_APE_HOST_DRIVER_ID, DRIVER_ID);
            regs.write(TG3_APE_HOST_BEHAVIOR, ape::HOST_BEHAV_NO_PHYLOCK);
            regs.write(TG3_APE_HOST_DRVR_STATE, ape::HOST_DRVR_STATE_START);
            ape::EVENT_STATUS_STATE_START
        }
        ResetKind::Shutdown => {
            let state = if wol {
                regs.write(TG3_APE_HOST_WOL_SPEED, ape::HOST_WOL_SPEED_AUTO);
                ape::HOST_DRVR_STATE_WOL
            } else {
                ape::HOST_DRVR_STATE_UNLOAD
            };
            regs.write(TG3_APE_HOST_DRVR_STATE, state);
            ape::EVENT_STATUS_STATE_UNLOAD
        }
        ResetKind::Suspend => return Ok(()),
    };
    send_event(
        hw,
        a,
        event | ape::EVENT_STATUS_DRIVER_EVNT | ape::EVENT_STATUS_STATE_CHNGE,
    )
    .await
}

/// `tg3_send_ape_heartbeat()`'s write (the caller keeps the interval).
pub fn heartbeat<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, a: &mut Ape) {
    if let Some(regs) = hw.ape {
        regs.write(TG3_APE_HOST_HEARTBEAT_COUNT, a.heartbeat);
        a.heartbeat = a.heartbeat.wrapping_add(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn request_bits() {
        let a = Ape {
            locks: ApeLocks::PerFunction,
            pci_fn: 2,
            heartbeat: 0,
        };
        assert_eq!(a.bit(Lock::Phy2), Some(ape::LOCK_DRIVER));
        assert_eq!(a.bit(Lock::Grc), Some(1 << 2));
        assert_eq!(a.bit(Lock::Gpio), Some(1 << 2));
        let f0 = Ape { pci_fn: 0, ..a };
        assert_eq!(f0.bit(Lock::Mem), Some(ape::LOCK_DRIVER));
        let legacy = Ape {
            locks: ApeLocks::Legacy,
            ..f0
        };
        assert_eq!(legacy.bit(Lock::Gpio), None);
        assert_eq!(legacy.regs(Lock::Mem).1.offset, 0x4c + 16);
        assert_eq!(a.regs(Lock::Mem).0.offset, 0x8400 + 16);
        assert_eq!(Lock::phy(3), Lock::Phy3);
        assert_eq!(DRIVER_ID, 0xf003_8900);
    }
}
