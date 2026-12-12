//! The bootcode handshake: what the driver and the on-chip firmware (the
//! bootcode in NVRAM, and ASF management firmware where enabled) tell
//! each other through NIC SRAM mailboxes around a reset (Linux
//! `tg3_write_sig_pre_reset()`, `tg3_write_sig_post_reset()`,
//! `tg3_write_sig_legacy()`, `tg3_poll_fw()`, `tg3_stop_fw()`,
//! `tg3_generate_fw_event()`, `tg3_wait_for_event_ack()`).
//!
//! Before a reset the driver writes `NIC_SRAM_FIRMWARE_MBOX_MAGIC1` to
//! the firmware mailbox; the bootcode, once it has re-initialised the
//! chip, writes the complement. With ASF the driver also posts its state
//! (`DRV_STATE_START`, `_UNLOAD`, `_SUSPEND` and their `_DONE` forms) and
//! pauses the firmware before touching the hardware.

use hw::time::Instant;
use hw::{Diag, Mmio, Sleep, log, wait};

use crate::ape::ResetKind;
use crate::ctx::Hw;
use crate::error::{Error, Result, Wait};
use crate::regs::{self, GRC_RX_CPU_EVENT, VCPU_STATUS, rx_cpu_event, sram};

/// What the driver knows about the firmware, learned at run time
/// (`TG3_FLAG_ENABLE_ASF`, `ASF_NEW_HANDSHAKE`, `NO_FWARE_REPORTED`,
/// `tp->last_event_jiffies`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Firmware {
    /// `TG3_FLAG_ENABLE_ASF`: management firmware runs on the RX CPU.
    pub asf: bool,
    /// `TG3_FLAG_ASF_NEW_HANDSHAKE` (ASF on 5750 and later).
    pub new_handshake: bool,
    /// `TG3_FLAG_NO_FWARE_REPORTED`: the bootcode never answered; Linux
    /// stops waiting for it.
    pub absent: bool,
    /// When the last driver event was raised (`tp->last_event_jiffies`).
    pub last_event: Option<Instant>,
}

const fn drv_state(kind: ResetKind) -> u32 {
    match kind {
        ResetKind::Init => sram::drv_state::START,
        ResetKind::Shutdown => sram::drv_state::UNLOAD,
        ResetKind::Suspend => sram::drv_state::SUSPEND,
    }
}

/// `tg3_write_sig_pre_reset()`.
pub fn write_sig_pre_reset<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    fw: &Firmware,
    kind: ResetKind,
) {
    hw.write_mem(sram::FIRMWARE_MBOX, sram::FIRMWARE_MBOX_MAGIC1);
    if fw.new_handshake {
        hw.write_mem(sram::FW_DRV_STATE_MBOX, drv_state(kind));
    }
}

/// `tg3_write_sig_post_reset()`.
pub fn write_sig_post_reset<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    fw: &Firmware,
    kind: ResetKind,
) {
    if fw.new_handshake {
        match kind {
            ResetKind::Init => {
                hw.write_mem(sram::FW_DRV_STATE_MBOX, sram::drv_state::START_DONE);
            }
            ResetKind::Shutdown => {
                hw.write_mem(sram::FW_DRV_STATE_MBOX, sram::drv_state::UNLOAD_DONE);
            }
            ResetKind::Suspend => {}
        }
    }
}

/// `tg3_write_sig_legacy()`.
pub fn write_sig_legacy<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    fw: &Firmware,
    kind: ResetKind,
) {
    if fw.asf {
        hw.write_mem(sram::FW_DRV_STATE_MBOX, drv_state(kind));
    }
}

/// `tg3_generate_fw_event()`.
pub fn generate_event<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, fw: &mut Firmware) {
    let v = hw.r(GRC_RX_CPU_EVENT) | rx_cpu_event::DRIVER_EVENT;
    hw.wf(GRC_RX_CPU_EVENT, v);
    fw.last_event = Some(hw.hal.now());
}

/// `tg3_wait_for_event_ack()`: if the last event is recent, wait (at
/// most `TG3_FW_EVENT_TIMEOUT_USEC`) for the RX CPU to clear
/// `GRC_RX_CPU_DRIVER_EVENT`. Running out of time is not an error (Linux
/// carries on); a vanished device is.
pub async fn wait_for_event_ack<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    fw: &Firmware,
) -> Result<()> {
    let Some(at) = fw.last_event else {
        return Ok(());
    };
    if hw.hal.now() >= at + hw.t.fw_event_ack.limit {
        return Ok(());
    }
    let r = wait::field(
        hw.hal,
        Wait::FwEventAck,
        hw.regs,
        GRC_RX_CPU_EVENT,
        hw::bits::Field::bit(14),
        0,
        hw.t.fw_event_ack,
    )
    .await;
    match r {
        Err(wait::Waited::Gone { .. }) => Err(Error::Gone),
        _ => Ok(()),
    }
}

/// `tg3_stop_fw()`: with ASF and no APE, pause the firmware (wait for the
/// previous event, post `FWCMD_NICDRV_PAUSE_FW`, raise an event, wait for
/// its acknowledgement).
pub async fn stop<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    fw: &mut Firmware,
    ape: bool,
) -> Result<()> {
    if fw.asf && !ape {
        wait_for_event_ack(hw, fw).await?;
        hw.write_mem(sram::FW_CMD_MBOX, sram::fwcmd::PAUSE_FW);
        generate_event(hw, fw);
        wait_for_event_ack(hw, fw).await?;
    }
    Ok(())
}

/// `tg3_poll_fw()`: wait for the bootcode's complement of `MAGIC1`.
/// "Chip might not be fitted with firmware. Some Sun onboard parts are
/// configured like that. So don't signal the timeout of the above loop as
/// an error, but do report the lack of running firmware once."
/// `extra` is the 57765 A0's additional settle time. A 5906 (`vcpu`)
/// reports through `VCPU_STATUS_INIT_DONE` instead, and not finishing is
/// an error there ("Wait up to 20ms for init done"; `-ENODEV`).
pub async fn poll<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    fw: &mut Firmware,
    extra: bool,
    vcpu: bool,
) -> Result<()> {
    if fw.absent {
        return Ok(());
    }
    if vcpu {
        wait::field(
            hw.hal,
            Wait::Vcpu,
            hw.regs,
            VCPU_STATUS,
            hw::bits::Field::bit(regs::vcpu::STATUS_INIT_DONE.trailing_zeros()),
            1,
            hw.t.vcpu,
        )
        .await?;
        return Ok(());
    }
    let r = wait::until(hw.hal, Wait::Bootcode, hw.t.bootcode, || {
        let v = hw.read_mem(sram::FIRMWARE_MBOX);
        if v == !sram::FIRMWARE_MBOX_MAGIC1 {
            return Some(Ok(()));
        }
        if v == u32::MAX && hw.is_gone() {
            return Some(Err(Error::Gone));
        }
        None
    })
    .await;
    if let Ok(r) = r {
        r?;
    } else {
        fw.absent = true;
        log!(hw.hal, Info, "No firmware running");
    }
    if extra {
        // linux: "The 57765 A0 needs a little more time to do some
        // important work."
        hw.delay(hw.t.bootcode_57765_a0).await;
    }
    Ok(())
}
