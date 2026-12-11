//! The command helpers of `drivers/mmc/core/{core.c,sd_ops.c,mmc_ops.c}`:
//! one command with retries, `APP_CMD`, the identification commands, the
//! op-cond power-up polls, status polling with Linux's back-off, the
//! register reads that travel on the data lines, and the `ios` changes
//! (`mmc_power_up`, `mmc_set_clock`, `mmc_set_bus_width`,
//! `mmc_set_timing`).
//!
//! Every function takes the [`Controller`] and the caller's `hal` and waits
//! only through [`Controller::request`] and [`Sleep::sleep`].

use core::time::Duration;

use hw::{Barrier, Bound, Diag, DmaBuffer, Mmio, Segment, Sleep, Timeout, log};

use crate::card::{Card, CardKind};
use crate::ctrl::Controller;
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::io::{Data, Request};
use crate::ios::{BusWidth, DriverType, PowerMode, SignalVoltage, Timing};
use crate::wire::cmd::{
    CardStatus, Command, IF_COND_PATTERN, RespType, Response, if_cond_arg, opcode,
};
use crate::wire::{Direction, ocr};

/// `mmc_rescan`'s first initialisation frequency (`freqs[0]`, 400 kHz).
pub const F_INIT: u32 = 400_000;

/// `mmc_wait_for_cmd(host, cmd, retries)`: send `cmd`, resending it up to
/// `retries` more times on a command error (`mmc_request_done`'s
/// `cmd->retries` loop). A vanished card or controller is not retried.
pub async fn cmd<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    cmd: Command,
    retries: u8,
) -> Result<Response> {
    let mut left = retries;
    loop {
        match ctrl.request(hal, &Request::simple(cmd)).await {
            Ok(c) => return Ok(c.resp),
            Err(Error::Device(Fault::Command(_))) if left > 0 => left -= 1,
            Err(e) => return Err(e),
        }
    }
}

/// `mmc_app_cmd`: CMD55 with the card's RCA (0 before one is assigned);
/// `Err(Unsupported)`-like failure if the card does not acknowledge
/// `APP_CMD` ("Check that card supported application commands").
pub async fn app_cmd<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    rca: u16,
) -> Result<()> {
    let resp = cmd(
        ctrl,
        hal,
        Command::new(opcode::APP_CMD, u32::from(rca) << 16, RespType::R1),
        0,
    )
    .await?;
    if !resp.card_status().is_set(CardStatus::APP_CMD) {
        return Err(Error::Device(Fault::CardStatus(resp.card_status())));
    }
    Ok(())
}

/// `mmc_wait_for_app_cmd`: CMD55 then the application command, the pair
/// retried `MMC_CMD_RETRIES` times.
pub async fn app<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    rca: u16,
    acmd: Command,
) -> Result<Response> {
    let mut left = ctrl.config().retries.cmd;
    loop {
        let r = match app_cmd(ctrl, hal, rca).await {
            Ok(()) => cmd(ctrl, hal, acmd, 0).await,
            Err(e) => Err(e),
        };
        match r {
            Ok(resp) => return Ok(resp),
            Err(Error::Device(Fault::Command(_) | Fault::CardStatus(_))) if left > 0 => {
                left -= 1;
            }
            Err(e) => return Err(e),
        }
    }
}

/// `mmc_go_idle`: CMD0 with a millisecond on either side ("Non-SPI hosts
/// need to prevent chipselect going active during GO_IDLE").
pub async fn go_idle<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
) -> Result<()> {
    let d = ctrl.timeouts().go_idle_delay;
    hal.sleep(d).await;
    cmd(
        ctrl,
        hal,
        Command::new(opcode::GO_IDLE_STATE, 0, RespType::None),
        0,
    )
    .await?;
    hal.sleep(d).await;
    Ok(())
}

/// `mmc_send_if_cond`: CMD8 with the voltage window and check pattern;
/// `Err(IfCondMismatch)` if the echo differs, the command's error if the
/// card is not a v2.00 SD card.
pub async fn send_if_cond<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    ocr: u32,
) -> Result<()> {
    let r = cmd(
        ctrl,
        hal,
        Command::new(opcode::SEND_IF_COND, if_cond_arg(ocr), RespType::R7),
        0,
    )
    .await?;
    if r.r0() & 0xff != u32::from(IF_COND_PATTERN) {
        return Err(Error::Device(Fault::IfCondMismatch));
    }
    Ok(())
}

/// The op-cond poll shared by ACMD41 and CMD1 (`__mmc_poll_for_busy`
/// with `sd_busy_cb`/`mmc_busy_cb`): an inquiry (`ocr == 0`) is one shot;
/// otherwise poll every `period` until `OCR_CARD_BUSY` (power-up done) or
/// `bound` elapses.
async fn op_cond<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    sd: bool,
    ocr: u32,
    bound: Bound,
) -> Result<u32> {
    let start = hal.now();
    loop {
        let c = if sd {
            Command::new(opcode::APP_OP_COND, ocr, RespType::R3)
        } else {
            Command::new(opcode::SEND_OP_COND, ocr, RespType::R3)
        };
        let r = if sd {
            app(ctrl, hal, 0, c).await?
        } else {
            cmd(ctrl, hal, c, 0).await?
        };
        let rocr = r.r0();
        if ocr == 0 || ocr::Ocr(rocr).ready() {
            return Ok(rocr);
        }
        if hal.now().since(start) >= bound.limit {
            return Err(Error::Timeout {
                waiting_for: Wait::OpCond,
                timeout: Timeout {
                    after: bound.limit,
                    last: Some(u64::from(rocr)),
                },
            });
        }
        hal.sleep(bound.poll).await;
    }
}

/// `mmc_send_app_op_cond`: ACMD41 until the card reports power-up done
/// (2 s, every 10 ms). Returns the card's OCR.
pub async fn send_app_op_cond<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    ocr: u32,
) -> Result<u32> {
    let t = *ctrl.timeouts();
    op_cond(ctrl, hal, true, ocr, t.app_op_cond).await
}

/// `mmc_send_op_cond`: CMD1 until power-up is done (1 s, every 4 ms).
pub async fn send_op_cond<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    ocr: u32,
) -> Result<u32> {
    let t = *ctrl.timeouts();
    op_cond(ctrl, hal, false, ocr, t.op_cond).await
}

/// `mmc_send_cid` / `mmc_all_send_cid`: CMD2, the raw CID words.
pub async fn all_send_cid<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
) -> Result<[u32; 4]> {
    let retries = ctrl.config().retries.cmd;
    let r = cmd(
        ctrl,
        hal,
        Command::new(opcode::ALL_SEND_CID, 0, RespType::R2),
        retries,
    )
    .await?;
    Ok(r.words)
}

/// `mmc_send_relative_addr`: SD CMD3, the card publishes its RCA (R6).
pub async fn send_relative_addr<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
) -> Result<u16> {
    let retries = ctrl.config().retries.cmd;
    let r = cmd(
        ctrl,
        hal,
        Command::new(opcode::SET_RELATIVE_ADDR, 0, RespType::R6),
        retries,
    )
    .await?;
    Ok(r.rca())
}

/// `mmc_set_relative_addr`: MMC CMD3, the host assigns `rca`.
pub async fn set_relative_addr<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    rca: u16,
) -> Result<()> {
    let retries = ctrl.config().retries.cmd;
    cmd(
        ctrl,
        hal,
        Command::new(
            opcode::SET_RELATIVE_ADDR,
            u32::from(rca) << 16,
            RespType::R1,
        ),
        retries,
    )
    .await?;
    Ok(())
}

/// `mmc_send_csd`: CMD9, the raw CSD words.
pub async fn send_csd<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    rca: u16,
) -> Result<[u32; 4]> {
    let retries = ctrl.config().retries.cmd;
    let r = cmd(
        ctrl,
        hal,
        Command::new(opcode::SEND_CSD, u32::from(rca) << 16, RespType::R2),
        retries,
    )
    .await?;
    Ok(r.words)
}

/// `mmc_select_card` (`_mmc_select_card` with an RCA): CMD7, R1.
pub async fn select_card<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    rca: u16,
) -> Result<()> {
    let retries = ctrl.config().retries.cmd;
    cmd(
        ctrl,
        hal,
        Command::new(opcode::SELECT_CARD, u32::from(rca) << 16, RespType::R1),
        retries,
    )
    .await?;
    Ok(())
}

/// `mmc_send_status`: CMD13, the R1 card status.
pub async fn send_status<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    rca: u16,
) -> Result<CardStatus> {
    let retries = ctrl.config().retries.cmd;
    let r = cmd(
        ctrl,
        hal,
        Command::new(opcode::SEND_STATUS, u32::from(rca) << 16, RespType::R1),
        retries,
    )
    .await?;
    Ok(r.card_status())
}

/// `__mmc_poll_for_busy` with `mmc_busy_cb` over CMD13 (`card_busy_detect`
/// for block I/O): poll until the card is ready for data and out of the
/// programming state, sleeping 32 µs doubling to 32 ms between polls, up
/// to `bound`. Error bits in the status end the wait with
/// `Err(CardStatus)`.
pub async fn poll_for_busy<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    rca: u16,
    bound: Duration,
) -> Result<CardStatus> {
    let t = *ctrl.timeouts();
    let start = hal.now();
    let mut delay = t.busy_poll_start;
    loop {
        let st = send_status(ctrl, hal, rca).await?;
        if st.errors() != 0 {
            return Err(Error::Device(Fault::CardStatus(st)));
        }
        if !card_busy(st) {
            return Ok(st);
        }
        if hal.now().since(start) >= bound {
            return Err(Error::Timeout {
                waiting_for: Wait::CardReady,
                timeout: Timeout::new(bound),
            });
        }
        hal.sleep(delay).await;
        delay = next_busy_delay(delay, t.busy_poll_max);
    }
}

/// `__mmc_poll_for_busy` with `mmc_busy_cb` over the host's `card_busy`
/// (`sdhci_card_busy`: DAT0 low), as `__mmc_switch` and erase use it:
/// the same back-off, up to `bound`.
pub async fn poll_dat0<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    bound: Duration,
) -> Result<()> {
    let t = *ctrl.timeouts();
    let start = hal.now();
    let mut delay = t.busy_poll_start;
    loop {
        let ps = ctrl.present_state();
        if ctrl.is_dead() || ps.is_all_ones() {
            return Err(Error::Gone);
        }
        if ps.dat0_high() {
            return Ok(());
        }
        if hal.now().since(start) >= bound {
            return Err(Error::Timeout {
                waiting_for: Wait::CardReady,
                timeout: Timeout::new(bound),
            });
        }
        hal.sleep(delay).await;
        delay = next_busy_delay(delay, t.busy_poll_max);
    }
}

/// `mmc_busy_cb`'s test for CMD13: busy unless `mmc_ready_for_data`
/// (`R1_READY_FOR_DATA` set and `R1_CURRENT_STATE` is `TRAN`).
#[inline]
#[must_use]
pub const fn card_busy(st: CardStatus) -> bool {
    !st.ready_for_data()
}

/// `__mmc_poll_for_busy`'s back-off: double the sleep, capped at `max`.
#[inline]
#[must_use]
pub fn next_busy_delay(cur: Duration, max: Duration) -> Duration {
    cur.saturating_mul(2).min(max)
}

/// `mmc_set_data_timeout`: the data timeout for a transfer to or from
/// `card` at `clock` Hz, as `(timeout_ns, timeout_clks)`. SD cards are
/// capped at 100 ms reads / 3 s writes (and get the cap if the CSD says
/// zero); MMC uses ten times the CSD's access time, shifted by
/// `R2W_FACTOR` for writes.
#[must_use]
pub const fn data_timeout(card: &Card, dir: Direction, clock: u32) -> (u32, u32) {
    crate::clock::data_timeout(
        matches!(card.kind, CardKind::Sd),
        card.csd.taac_ns,
        card.csd.taac_clks,
        card.csd.r2w_factor,
        dir,
        clock,
        false,
    )
}

/// An ADTC read of `len` bytes (one block) into the start of `scratch`:
/// SCR, SD Status, CMD6 status, EXT_CSD (`mmc_app_send_scr`,
/// `mmc_read_ssr`, `mmc_sd_switch`, `mmc_send_cxd_data`). `app` sends
/// CMD55 first with `rca`. The bytes are left in `scratch` for the caller
/// to decode after `sync_for_cpu`.
pub async fn read_reg<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag, S: DmaBuffer>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    card: &Card,
    c: Command,
    app_rca: Option<u16>,
    scratch: &mut S,
    len: u16,
) -> Result<()> {
    if scratch.len() < usize::from(len) {
        return Err(Invalid::BufferTooSmall {
            need: usize::from(len),
            have: scratch.len(),
        }
        .into());
    }
    let (timeout_ns, timeout_clks) = data_timeout(card, Direction::Read, ctrl.ios().clock);
    let seg = [Segment::new(scratch.bus_addr(), u32::from(len))];
    let data = Data {
        blksz: len,
        blocks: 1,
        dir: Direction::Read,
        segments: &seg,
        timeout_ns,
        timeout_clks,
    };
    scratch.sync_for_device(0, usize::from(len));
    if let Some(rca) = app_rca {
        app_cmd(ctrl, hal, rca).await?;
    }
    ctrl.request(hal, &Request::with_data(c, data)).await?;
    scratch.sync_for_cpu(0, usize::from(len));
    Ok(())
}

/// `mmc_power_up(host, ocr)`: VDD at the highest voltage of `ocr`, 1-bit
/// bus, legacy timing, 3.3 V signalling, wait `power_delay`, start the
/// clock at [`F_INIT`] (or the host minimum above it), wait again.
pub async fn power_up<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    ocr: u32,
) -> Result<()> {
    if ctrl.ios().power_mode == PowerMode::On {
        return Ok(());
    }
    let mut ios = *ctrl.ios();
    ios.vdd = ocr::vdd_bit(ocr);
    ios.power_mode = PowerMode::Up;
    ios.bus_width = BusWidth::W1;
    ios.timing = Timing::Legacy;
    ios.drv_type = DriverType::B;
    ios.enhanced_strobe = false;
    ios.clock = 0;
    ctrl.set_ios(hal, ios).await?;
    // mmc_set_initial_signal_voltage: 3.3 V (v3 hosts only switch).
    match ctrl
        .start_signal_voltage_switch(hal, SignalVoltage::V330)
        .await
    {
        Ok(()) | Err(Error::Unsupported(_)) => {}
        Err(e) => return Err(e),
    }
    let d = ctrl.timeouts().power_delay;
    hal.sleep(d).await;
    let mut ios = *ctrl.ios();
    ios.clock = F_INIT.max(ctrl.info().f_min);
    ios.power_mode = PowerMode::On;
    ctrl.set_ios(hal, ios).await?;
    hal.sleep(d).await;
    Ok(())
}

/// `mmc_power_off`: clock and VDD off, initial bus state, then 1 ms
/// ("Some configurations ... need to wait a while").
pub async fn power_off<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
) -> Result<()> {
    if ctrl.ios().power_mode == PowerMode::Off {
        return Ok(());
    }
    let mut ios = *ctrl.ios();
    ios.clock = 0;
    ios.vdd = 0;
    ios.power_mode = PowerMode::Off;
    ios.bus_width = BusWidth::W1;
    ios.timing = Timing::Legacy;
    ctrl.set_ios(hal, ios).await?;
    hal.sleep(ctrl.timeouts().power_off_delay).await;
    Ok(())
}

/// `mmc_set_clock`: clamp to the host's `f_max` and apply.
pub async fn set_clock<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    hz: u32,
) -> Result<()> {
    let mut ios = *ctrl.ios();
    ios.clock = hz.min(ctrl.info().f_max);
    ctrl.set_ios(hal, ios).await
}

/// `mmc_set_bus_width`.
pub async fn set_bus_width<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    w: BusWidth,
) -> Result<()> {
    let mut ios = *ctrl.ios();
    ios.bus_width = w;
    ctrl.set_ios(hal, ios).await
}

/// `mmc_set_timing`.
pub async fn set_timing<M: Mmio, D: DmaBuffer, H: Sleep + Barrier + Diag>(
    ctrl: &mut Controller<M, D>,
    hal: &H,
    t: Timing,
) -> Result<()> {
    let mut ios = *ctrl.ios();
    ios.timing = t;
    ctrl.set_ios(hal, ios).await
}

/// `mmc_select_voltage(host, ocr)` without a full power cycle: drop the
/// low-voltage bits, intersect with the host, keep the highest pair;
/// `Err(NoCommonVoltage)` if nothing is left.
pub fn select_voltage<M: Mmio, D: DmaBuffer, H: Diag>(
    ctrl: &Controller<M, D>,
    hal: &H,
    card_ocr: u32,
) -> Result<u32> {
    let Some((ocr, bit)) = ocr::select_voltage(ctrl.info().ocr_avail, card_ocr) else {
        return Err(Error::Device(Fault::NoCommonVoltage));
    };
    if bit != ctrl.ios().vdd {
        log!(hal, Warn, "exceeding card's volts");
    }
    Ok(ocr)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::card::CardKind;
    use crate::wire::cmd::CardState;

    #[test]
    fn busy_backoff_doubles_to_cap() {
        let max = Duration::from_micros(32768);
        let mut d = Duration::from_micros(32);
        let mut n = 0;
        while d < max {
            d = next_busy_delay(d, max);
            n += 1;
        }
        assert_eq!((d, n), (max, 10));
        assert_eq!(next_busy_delay(max, max), max);
    }

    #[test]
    fn sd_data_timeouts_are_capped() {
        let mut c = Card::blank(CardKind::Sd, 0);
        // SDHC CSD v2: TAAC 1 ms, NSAC 0, R2W 2.
        c.csd.taac_ns = 1_000_000;
        c.csd.r2w_factor = 2;
        assert_eq!(
            data_timeout(&c, Direction::Read, 25_000_000),
            (100_000_000, 0)
        );
        assert_eq!(
            data_timeout(&c, Direction::Write, 25_000_000),
            (400_000_000, 0)
        );
        c.csd.taac_ns = 0;
        assert_eq!(data_timeout(&c, Direction::Read, 0), (100_000_000, 0));
        let mut m = Card::blank(CardKind::Mmc, 0);
        m.csd.taac_ns = 1_500_000;
        m.csd.taac_clks = 100;
        m.csd.r2w_factor = 3;
        assert_eq!(data_timeout(&m, Direction::Write, 0), (120_000_000, 8000));
    }

    #[test]
    fn busy_states() {
        assert!(card_busy(CardStatus::in_state(CardState::Prg, true)));
        assert!(card_busy(CardStatus::in_state(CardState::Tran, false)));
        assert!(!card_busy(CardStatus::in_state(CardState::Tran, true)));
    }
}
