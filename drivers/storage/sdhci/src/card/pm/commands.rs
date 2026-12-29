//! MMC core's `mmc_deselect_cards`, `mmc_sleepawake`, `mmc_sleep`
//! and `mmc_poweroff_notify`. Once the card has left transfer state
//! use DAT0 for busy detection. CMD13 is no longer available.

use super::{Card, Mode, mmc, ops};
use crate::platform::Platform;
use crate::wire::cmd::{CardStatus, Command, RespType, opcode};
use crate::wire::ext_csd::{self, CMD_SET_NORMAL, field, switch_arg};
use crate::{Controller, Fault, Invalid, Result, Unsupported};
use core::time::Duration;
use hw::{ByteSource, DmaBuffer, DmaBytes, Hal, Mmio};

// S_A_TIMEOUT counts 100 ns units. Linux mmc_can_sleep requires
// EXT_CSD revision 3 or newer. Do not guess a missing sleep timeout.
pub(super) const fn timeout(rev: u8, units: u32) -> Option<u32> {
    if rev >= 3 && units != 0 {
        Some(units.div_ceil(10_000))
    } else {
        None
    }
}

pub(super) fn sleep_timeout(card: &Card) -> Option<u32> {
    card.ext_csd
        .as_ref()
        .and_then(|e| timeout(e.rev, e.sa_timeout))
}

const fn sleep_arg(rca: u16, sleep: bool) -> u32 {
    (rca as u32) << 16 | ((sleep as u32) << 15)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Action {
    Notify { value: u8, ms: u32 },
    Sleep(u32),
    Deselect,
}

pub(super) fn plan(card: &Card, mode: Mode, fixed: bool) -> Result<Action> {
    if mode.retained() {
        if !fixed || !card.is_mmc() {
            return Err(Unsupported::Sleep.into());
        }
        return sleep_timeout(card)
            .map(Action::Sleep)
            .ok_or_else(|| Unsupported::Sleep.into());
    }
    if card.is_sd() {
        return Ok(Action::Deselect);
    }
    if card.poweroff_notify_on {
        let ext = card.ext_csd.as_ref().ok_or(Invalid::CardState)?;
        // EXT_CSD_POWER_OFF_LONG on shutdown, POWER_OFF_SHORT for
        // a planned full power cycle.
        let (value, ms) = if mode == Mode::Shutdown {
            (3, ext.power_off_longtime_ms)
        } else {
            (2, ext.generic_cmd6_time_ms)
        };
        return Ok(Action::Notify {
            value,
            ms: if ms == 0 {
                ext_csd::DEFAULT_CMD6_TIMEOUT_MS
            } else {
                ms
            },
        });
    }
    Ok(sleep_timeout(card).map_or(Action::Deselect, Action::Sleep))
}

pub(super) async fn deselect<M: Mmio, D: DmaBuffer, H: Hal>(
    c: &mut Controller<M, D, impl Platform<H>>,
    h: &H,
) -> Result<()> {
    let retries = c.config().retries.cmd;
    ops::cmd(
        c,
        h,
        Command::new(opcode::SELECT_CARD, 0, RespType::None),
        retries,
    )
    .await?;
    Ok(())
}

async fn busy<M: Mmio, D: DmaBuffer, H: Hal>(
    c: &mut Controller<M, D, impl Platform<H>>,
    h: &H,
    op: u8,
    arg: u32,
    ms: u32,
) -> Result<()> {
    let cmd = ops::busy_command(c.info(), op, arg, ms);
    // The issuer cannot distinguish a lost reply from a device that
    // changed state. Never retry a notification or a sleep command.
    let st = ops::cmd(c, h, cmd, 0).await?.card_status();
    if st.errors() != 0 || st.is_set(CardStatus::SWITCH_ERROR) {
        return Err(Fault::CardStatus(st).into());
    }
    ops::poll_dat0(c, h, Duration::from_millis(u64::from(ms))).await
}

pub(super) async fn sleep<M: Mmio, D: DmaBuffer, H: Hal>(
    c: &mut Controller<M, D, impl Platform<H>>,
    h: &H,
    rca: u16,
    enter: bool,
    ms: u32,
) -> Result<()> {
    busy(c, h, opcode::SLEEP_AWAKE, sleep_arg(rca, enter), ms).await
}

pub(super) async fn notify<M: Mmio, D: DmaBuffer, H: Hal>(
    c: &mut Controller<M, D, impl Platform<H>>,
    h: &H,
    value: u8,
    ms: u32,
) -> Result<()> {
    let arg = switch_arg(CMD_SET_NORMAL, field::POWER_OFF_NOTIFICATION as u8, value);
    busy(c, h, opcode::SWITCH, arg, ms).await
}

// linux: mmc_cache_card_ext_csd / mmc_test_awake_ext_csd. Also check
// partition routing and notification state before allowing user I/O.
#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(super) struct Settings([u8; 6]);

pub(super) async fn settings<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    c: &mut Controller<M, D, impl Platform<H>>,
    h: &H,
    card: &Card,
    scratch: &mut S,
) -> Result<Settings> {
    mmc::read_ext_csd(c, h, card, scratch).await?;
    let bytes = DmaBytes(&*scratch);
    Ok(Settings(
        [
            field::CMDQ_MODE_EN,
            field::CACHE_CTRL,
            field::BUS_WIDTH,
            field::HS_TIMING,
            field::PART_CONFIG,
            field::POWER_OFF_NOTIFICATION,
        ]
        .map(|i| bytes.u8_at(i)),
    ))
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    #[kani::stub(u32::div_ceil, hw::stubs::div_ceil_u32)]
    fn sleep_fields_and_timeout() {
        let rca: u16 = kani::any();
        let enter: bool = kani::any();
        let arg = sleep_arg(rca, enter);
        assert_eq!(arg >> 16, u32::from(rca));
        assert_eq!(arg & 0xffff, if enter { 0x8000 } else { 0 });
        let units: u32 = kani::any();
        let rev: u8 = kani::any();
        if let Some(ms) = timeout(rev, units) {
            let end = u64::from(ms) * 10_000;
            assert!(rev >= 3 && units != 0);
            assert!(end >= u64::from(units) && end - u64::from(units) < 10_000);
        } else {
            assert!(rev < 3 || units == 0);
        }
    }
}
