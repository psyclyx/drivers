//! The control path: reading and setting the clock around the update
//! cycle, alarms, interrupt enables, the periodic rate, NVRAM.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `cmos_do_probe` up to its first write (reads `RTC_VALID`) |
//! | [`Controller::does_rtc_work`] | `mc146818_does_rtc_work` |
//! | [`Controller::read_time`] | `mc146818_get_time` + `mc146818_avoid_UIP` + `rtc_valid_tm` |
//! | [`Controller::set_time`] | `mc146818_set_time` |
//! | [`Controller::read_alarm`] | `cmos_read_alarm` |
//! | [`Controller::set_alarm`] | `cmos_validate_alarm` + `cmos_set_alarm` |
//! | [`Controller::alarm_irq_enable`], [`Controller::periodic_irq_enable`], [`Controller::update_irq_enable`] | `cmos_alarm_irq_enable`, `cmos_irq_enable` / `cmos_irq_disable` |
//! | [`Controller::handle_irq`] | `cmos_interrupt` |
//! | [`Controller::set_periodic_rate`] | the `RTC_RATE_SELECT` programming of the legacy `rtc_ioctl(RTC_IRQP_SET)` |
//! | [`Controller::nvram_read`], [`Controller::nvram_write`] | `cmos_nvram_read`, `cmos_nvram_write` |
//!
//! Everything that waits is an `async fn` whose only `Pending` comes from
//! `Hal::sleep`, bounded by [`Timeouts`].

use core::time::Duration;

use pure_hw::wait::wait_for;
use pure_hw::{Hal, Mmio, log};

use crate::error::{AlarmRange, Error, Invalid, Result, Unsupported, Wait};
use crate::regs::{
    self, INDEX_NMI_DISABLE, NVRAM_OFFSET, PC_CENTURY_REG, RTC_AIE, RTC_AMD_BANK_SELECT,
    RTC_DIV_RESET2, RTC_IRQF, RTC_IRQMASK, RTC_PIE, RTC_SET, RTC_UIE, RTC_UIP, RegA, RegC, RegD,
    Regs,
};
use crate::wire::{
    AlarmKind, AlarmTime, Encoding, RtcTime, decode_alarm_field, encode_alarm_field, month_days,
    rate_select_for_hz, year_from_registers, year_to_registers,
};

/// Every bounded wait the control path performs, with Linux's values. A
/// bound `x` is polled every `x_poll`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `RTC_UIP` to clear for a time read (`cmos_read_time` passes
    /// `mc146818_get_time(t, 1000)`: 1000 ms).
    pub uip: Duration,
    /// Poll interval while `UIP` is set (`UIP_RECHECK_DELAY`: `udelay(100)`).
    pub uip_poll: Duration,
    /// `RTC_UIP` to clear for an alarm read or write (`cmos_read_alarm` /
    /// `cmos_set_alarm` pass 10 ms).
    pub uip_alarm: Duration,
    /// How long `UIP` may stay set before the chip is "apparently broken
    /// or not present" (`mc146818_does_rtc_work`: 1000 ms).
    pub rtc_works: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        uip: Duration::from_millis(1000),
        uip_poll: Duration::from_micros(100),
        uip_alarm: Duration::from_millis(10),
        rtc_works: Duration::from_millis(1000),
    };
}

impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// What the platform knows about its RTC: the register indices the FADT
/// supplies (`struct cmos_rtc_board_info`), the address space, the
/// architecture's `RTC_ALWAYS_BCD`, and the NMI bit in the index port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// OR-ed into every index write: 0, or
    /// [`INDEX_NMI_DISABLE`] to keep NMIs
    /// off while the index is set (the PC/AT convention; Linux x86 writes
    /// 0).
    pub nmi_mask: u8,
    /// `RTC_ALWAYS_BCD`: treat the time bytes as BCD whatever
    /// `RTC_DM_BINARY` says. 1 on x86.
    pub always_bcd: bool,
    /// The century byte's index (`acpi_gbl_FADT.century`), if the
    /// platform has one. `None`: two-digit years, 1970..=2069.
    pub century_reg: Option<u8>,
    /// The day-of-month alarm register (`FADT.day_alrm`), if any.
    pub day_alarm_reg: Option<u8>,
    /// The month alarm register (`FADT.mon_alrm`), if any; only used when
    /// `day_alarm_reg` is set, as in `cmos_read_alarm`.
    pub mon_alarm_reg: Option<u8>,
    /// Bytes of CMOS address space (`cmos_do_probe`: 64 on Atari, 128 on
    /// PCs, 256 when the bank-2 ports `0x72`/`0x73` exist). NVRAM is the
    /// part above [`NVRAM_OFFSET`].
    pub address_space: u16,
    /// `apply_amd_register_a_behavior`: on AMD/Hygon `set_time` clears
    /// `RTC_AMD_BANK_SELECT` in register A instead of writing
    /// `RTC_DIV_RESET2` ("AMD systems don't allow access to AltCentury
    /// with DV1").
    pub amd_register_a: bool,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// A PC with the usual FADT: century at `0x32`, no enhanced alarm
    /// registers, 128 bytes of CMOS, `RTC_ALWAYS_BCD`. QEMU's `q35` and
    /// `pc` machines are this; a real kernel takes `century_reg`,
    /// `day_alarm_reg` and `mon_alarm_reg` from the FADT.
    #[must_use]
    pub const fn default_pc() -> Self {
        Self {
            nmi_mask: 0,
            always_bcd: true,
            century_reg: Some(PC_CENTURY_REG),
            day_alarm_reg: None,
            mon_alarm_reg: None,
            address_space: 128,
            amd_register_a: false,
            timeouts: Timeouts::LINUX,
        }
    }

    /// From the FADT fields (`century`, `day_alrm`, `mon_alrm`, 0 meaning
    /// absent, as ACPI encodes them), on a PC.
    #[must_use]
    pub const fn for_fadt(century: u8, day_alrm: u8, mon_alrm: u8) -> Self {
        const fn nz(v: u8) -> Option<u8> {
            if v == 0 { None } else { Some(v) }
        }
        Self {
            century_reg: nz(century),
            day_alarm_reg: nz(day_alrm),
            mon_alarm_reg: nz(mon_alrm),
            ..Self::default_pc()
        }
    }

    /// How far ahead an alarm may be set with these registers.
    #[must_use]
    pub const fn alarm_range(&self) -> AlarmRange {
        match (self.day_alarm_reg, self.mon_alarm_reg) {
            (None, _) => AlarmRange::Day,
            (Some(_), None) => AlarmRange::Month,
            (Some(_), Some(_)) => AlarmRange::Year,
        }
    }

    /// Bytes of NVRAM (`address_space - NVRAM_OFFSET`).
    #[must_use]
    pub const fn nvram_size(&self) -> u16 {
        self.address_space.saturating_sub(NVRAM_OFFSET as u16)
    }
}

impl Default for Config {
    fn default() -> Self {
        Self::default_pc()
    }
}

/// The interrupt flags one `RTC_INTR_FLAGS` read reported, masked by the
/// enables in `RTC_CONTROL` as `cmos_checkintr` and `cmos_interrupt` do
/// (`irqstat &= (rtc_control & RTC_IRQMASK) | RTC_IRQF`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IrqStatus {
    /// `RTC_PF` with `RTC_PIE`.
    pub periodic: bool,
    /// `RTC_AF` with `RTC_AIE`.
    pub alarm: bool,
    /// `RTC_UF` with `RTC_UIE`.
    pub update: bool,
    /// `RTC_IRQF`: the line was asserted.
    pub irqf: bool,
}

impl IrqStatus {
    /// `is_intr`: did an enabled event happen?
    #[inline]
    #[must_use]
    pub const fn is_intr(&self) -> bool {
        self.irqf && (self.periodic || self.alarm || self.update)
    }

    const fn from_masked(v: u8) -> Self {
        Self {
            periodic: v & regs::RTC_PF != 0,
            alarm: v & regs::RTC_AF != 0,
            update: v & regs::RTC_UF != 0,
            irqf: v & RTC_IRQF != 0,
        }
    }
}

/// An alarm as `cmos_read_alarm` reports it (`struct rtc_wkalrm`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Alarm {
    /// The time fields, `None` for "don't care".
    pub time: AlarmTime,
    /// `RTC_AIE` is set.
    pub enabled: bool,
}

/// The driver: the register pair, the platform's configuration, and the
/// one piece of state Linux keeps (`cmos->alarm_expires`).
///
/// All register access is through `&self` (the [`Mmio`] contract); the
/// caller serialises accesses to the index/data pair as Linux's
/// `rtc_lock` does. Methods that change driver state take `&mut self`.
#[derive(Debug)]
pub struct Controller<M> {
    regs: Regs<M>,
    cfg: Config,
    alarm_expires: Option<i64>,
}

impl<M: Mmio> Controller<M> {
    /// Attach to the register pair behind `mmio` (bytes 0 and 1: the
    /// index and data ports; 2 and 3: bank 2 when `address_space` is
    /// 256). Reads `RTC_VALID` once to see that something answers; writes
    /// nothing.
    pub fn new(mmio: M, cfg: Config) -> Result<Self> {
        let regs = Regs::new(mmio, cfg.nmi_mask & INDEX_NMI_DISABLE);
        if regs.read(regs::RTC_VALID) == 0xff {
            return Err(Error::ControllerGone);
        }
        Ok(Self {
            regs,
            cfg,
            alarm_expires: None,
        })
    }

    /// The configuration.
    #[inline]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }

    /// The register pair, for a caller that needs a byte this driver does
    /// not cover.
    #[inline]
    pub const fn regs(&self) -> &Regs<M> {
        &self.regs
    }

    /// When the last alarm set through [`set_alarm`](Self::set_alarm)
    /// expires, as seconds since the epoch (`cmos->alarm_expires`).
    #[inline]
    pub const fn alarm_expires(&self) -> Option<i64> {
        self.alarm_expires
    }

    /// `RTC_VALID.VRT`: the battery kept RAM and time valid.
    #[inline]
    pub fn is_valid(&self) -> bool {
        self.regs.reg_d().is_set(RegD::VRT)
    }

    /// The encoding the chip is using right now (`RTC_CONTROL` read).
    #[inline]
    pub fn encoding(&self) -> Encoding {
        Encoding::from_control(self.regs.read(regs::RTC_CONTROL), self.cfg.always_bcd)
    }

    /// `mc146818_avoid_UIP`: run `callback` while no update is in
    /// progress, bounded by `timeout` on the caller's clock.
    ///
    /// The sequence per attempt is Linux's: read `RTC_SECONDS`, bail out
    /// (and sleep `uip_poll`) if `RTC_UIP` is set, revalidate the seconds
    /// ("a long lasting NMI which happens to hit after the UIP check
    /// cannot make an update cycle invisible"), run the callback, check
    /// `UIP` again ("if it is set now then the above values may contain
    /// garbage"), and revalidate the seconds once more. Linux bounds the
    /// loop by iteration count (10 per millisecond of `timeout`); this
    /// bounds it on `Hal::now`, which is the same bound when every
    /// iteration sleeps and a shorter one when the chip keeps changing
    /// seconds without raising `UIP`. "Warning: callback may be executed
    /// more then once."
    async fn avoid_uip<H: Hal + ?Sized, R>(
        &self,
        hal: &H,
        timeout: Duration,
        mut callback: impl FnMut(&Regs<M>, u8) -> R,
    ) -> Result<R> {
        let regs = &self.regs;
        wait_for(hal, timeout, self.cfg.timeouts.uip_poll, || {
            let seconds = regs.read(regs::RTC_SECONDS);
            let a = regs.read(regs::RTC_FREQ_SELECT);
            // Register A all ones is no chip: `DV = 7` holds the divider
            // in reset, so `UIP` cannot be set with it. Linux would spin
            // out its timeout; report the empty port at once.
            if a == 0xff {
                return Some(Err(Error::ControllerGone));
            }
            if a & RTC_UIP != 0 {
                return None;
            }
            if seconds != regs.read(regs::RTC_SECONDS) {
                return None;
            }
            let r = callback(regs, seconds);
            if regs.read(regs::RTC_FREQ_SELECT) & RTC_UIP != 0 {
                return None;
            }
            if seconds != regs.read(regs::RTC_SECONDS) {
                return None;
            }
            Some(Ok(r))
        })
        .await
        .map_err(|t| Error::timed_out(Wait::UipClear, t))?
    }

    /// `mc146818_does_rtc_work`: "If the UIP (Update-in-progress) bit of
    /// the RTC is set for more then 10ms, the RTC is apparently broken or
    /// not present." Succeeds once a consistent read window is found
    /// within `Timeouts::rtc_works`.
    pub async fn does_rtc_work<H: Hal + ?Sized>(&self, hal: &H) -> Result<()> {
        self.avoid_uip(hal, self.cfg.timeouts.rtc_works, |_, _| ())
            .await
    }

    /// `mc146818_get_time` + `rtc_valid_tm`: the current time.
    pub async fn read_time<H: Hal + ?Sized>(&self, hal: &H) -> Result<RtcTime> {
        let century_reg = self.cfg.century_reg;
        // The callback mirrors `mc146818_get_time_callback`: minutes,
        // hours, day, month, year, century, control; seconds come from
        // the UIP check.
        let (sec, min, hour, mday, mon, year, century, ctrl) = self
            .avoid_uip(hal, self.cfg.timeouts.uip, |r, seconds| {
                let min = r.read(regs::RTC_MINUTES);
                let hour = r.read(regs::RTC_HOURS);
                let mday = r.read(regs::RTC_DAY_OF_MONTH);
                let mon = r.read(regs::RTC_MONTH);
                let year = r.read(regs::RTC_YEAR);
                let century = century_reg.map(|c| r.read(c));
                let ctrl = r.read(regs::RTC_CONTROL);
                (seconds, min, hour, mday, mon, year, century, ctrl)
            })
            .await?;
        let enc = Encoding::from_control(ctrl, self.cfg.always_bcd);
        let t = RtcTime {
            sec: enc.decode(sec),
            min: enc.decode(min),
            hour: enc.decode_hours(hour),
            mday: enc.decode(mday),
            // `time->tm_mon--`
            mon: enc.decode(mon).wrapping_sub(1),
            year: year_from_registers(year, century, enc),
        };
        if !t.is_valid() {
            log!(
                hal,
                Error,
                "rtc-cmos: invalid date/time read: {t:?} (ctrl {ctrl:#04x})"
            );
            return Err(Invalid::Time.into());
        }
        Ok(t)
    }

    /// `mc146818_set_time`: set the clock. Updates are held off with
    /// `RTC_SET` and the divider is reset (`RTC_DIV_RESET2`, or the AMD
    /// bank-select rule) so the first update happens 500 ms after the
    /// seconds write; registers are written year first, seconds last, in
    /// the chip's current encoding; then control and register A are
    /// restored. No waits: a sync method.
    pub fn set_time(&self, t: &RtcTime) -> Result<()> {
        if !t.is_valid() {
            return Err(Invalid::Time.into());
        }
        let (yrs, century) = year_to_registers(t.year, self.cfg.century_reg.is_some())?;
        let r = &self.regs;
        let save_control = r.read(regs::RTC_CONTROL);
        let enc = Encoding::from_control(save_control, self.cfg.always_bcd);
        let (sec, min, hrs, day, mon, yrs, century) = (
            enc.encode(t.sec),
            enc.encode(t.min),
            enc.encode_hours(t.hour),
            enc.encode(t.mday),
            enc.encode(t.month()),
            enc.encode(yrs),
            enc.encode(century),
        );
        // The second `RTC_CONTROL` read Linux does under the lock.
        let save_control = r.read(regs::RTC_CONTROL);
        r.write(regs::RTC_CONTROL, save_control | RTC_SET);
        let save_freq_select = r.read(regs::RTC_FREQ_SELECT);
        if self.cfg.amd_register_a {
            r.write(
                regs::RTC_FREQ_SELECT,
                save_freq_select & !RTC_AMD_BANK_SELECT,
            );
        } else {
            r.write(regs::RTC_FREQ_SELECT, save_freq_select | RTC_DIV_RESET2);
        }
        r.write(regs::RTC_YEAR, yrs);
        r.write(regs::RTC_MONTH, mon);
        r.write(regs::RTC_DAY_OF_MONTH, day);
        r.write(regs::RTC_HOURS, hrs);
        r.write(regs::RTC_MINUTES, min);
        r.write(regs::RTC_SECONDS, sec);
        if let Some(c) = self.cfg.century_reg {
            r.write(c, century);
        }
        r.write(regs::RTC_CONTROL, save_control);
        r.write(regs::RTC_FREQ_SELECT, save_freq_select);
        Ok(())
    }

    /// `cmos_read_alarm`: the alarm registers, read around the update
    /// cycle ("Some Intel chipsets disconnect the alarm registers when
    /// the clock update is in progress"), decoded with the wildcard rules.
    /// A chip in 12-hour mode is [`Unsupported::Alarm12Hour`], as Linux
    /// refuses its alarm interrupt at probe.
    pub async fn read_alarm<H: Hal + ?Sized>(&self, hal: &H) -> Result<Alarm> {
        let (day_reg, mon_reg) = (self.cfg.day_alarm_reg, self.cfg.mon_alarm_reg);
        let (sec, min, hour, mday, mon, ctrl) = self
            .avoid_uip(hal, self.cfg.timeouts.uip_alarm, |r, _| {
                let sec = r.read(regs::RTC_SECONDS_ALARM);
                let min = r.read(regs::RTC_MINUTES_ALARM);
                let hour = r.read(regs::RTC_HOURS_ALARM);
                let mut mday = None;
                let mut mon = None;
                if let Some(d) = day_reg {
                    mday = Some(r.read(d));
                    if let Some(m) = mon_reg {
                        mon = Some(r.read(m));
                    }
                }
                let ctrl = r.read(regs::RTC_CONTROL);
                (sec, min, hour, mday, mon, ctrl)
            })
            .await?;
        let enc = Encoding::from_control(ctrl, self.cfg.always_bcd);
        if !enc.h24 {
            return Err(Unsupported::Alarm12Hour.into());
        }
        Ok(Alarm {
            time: AlarmTime {
                sec: decode_alarm_field(sec, AlarmKind::Sec, enc),
                min: decode_alarm_field(min, AlarmKind::Min, enc),
                hour: decode_alarm_field(hour, AlarmKind::Hour, enc),
                mday: mday.and_then(|v| decode_alarm_field(v, AlarmKind::Mday, enc)),
                mon: mon.and_then(|v| decode_alarm_field(v, AlarmKind::Mon, enc)),
            },
            enabled: ctrl & RTC_AIE != 0,
        })
    }

    /// `cmos_validate_alarm`: is `alarm` within reach of the alarm
    /// registers, given `now`?
    pub fn validate_alarm(&self, now: &RtcTime, alarm: &RtcTime) -> Result<()> {
        let t_alrm = alarm.to_time64();
        let range = self.cfg.alarm_range();
        let t_max_date = match range {
            AlarmRange::Day => now.to_time64() + 24 * 60 * 60 - 1,
            AlarmRange::Month => {
                let mut max_date = *now;
                if max_date.mon == 11 {
                    max_date.mon = 0;
                    max_date.year += 1;
                } else {
                    max_date.mon += 1;
                }
                let max_mday = month_days(max_date.mon, max_date.full_year());
                if max_date.mday > max_mday {
                    max_date.mday = max_mday;
                }
                max_date.to_time64() - 1
            }
            AlarmRange::Year => {
                let mut max_date = *now;
                max_date.year += 1;
                let max_mday = month_days(max_date.mon, max_date.full_year());
                if max_date.mday > max_mday {
                    max_date.mday = max_mday;
                }
                max_date.to_time64() - 1
            }
        };
        if t_alrm > t_max_date {
            return Err(Invalid::AlarmTooFar { max: range }.into());
        }
        Ok(())
    }

    /// `cmos_set_alarm`: validate against the current time, encode, then
    /// under `mc146818_avoid_UIP` (10 ms): disable `RTC_AIE` ("next rtc
    /// irq must not be from previous alarm setting"), write hours,
    /// minutes, seconds (and the enhanced day/month registers when the
    /// platform has them), and enable `RTC_AIE` if `enabled`. The HPET
    /// alarm glue (`hpet_set_alarm_time`) is the caller's. Records
    /// `alarm_expires`. A chip in 12-hour mode is
    /// [`Unsupported::Alarm12Hour`].
    pub async fn set_alarm<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        alarm: &RtcTime,
        enabled: bool,
    ) -> Result<()> {
        if !alarm.is_valid() {
            return Err(Invalid::Time.into());
        }
        let now = self.read_time(hal).await?;
        self.validate_alarm(&now, alarm)?;
        let enc = Encoding::from_control(self.regs.read(regs::RTC_CONTROL), self.cfg.always_bcd);
        if !enc.h24 {
            return Err(Unsupported::Alarm12Hour.into());
        }
        let mon = encode_alarm_field(alarm.month(), AlarmKind::Mon, enc);
        let mday = encode_alarm_field(alarm.mday, AlarmKind::Mday, enc);
        let hrs = encode_alarm_field(alarm.hour, AlarmKind::Hour, enc);
        let min = encode_alarm_field(alarm.min, AlarmKind::Min, enc);
        let sec = encode_alarm_field(alarm.sec, AlarmKind::Sec, enc);
        let (day_reg, mon_reg) = (self.cfg.day_alarm_reg, self.cfg.mon_alarm_reg);
        self.avoid_uip(hal, self.cfg.timeouts.uip_alarm, |r, _| {
            irq_disable(r, RTC_AIE);
            r.write(regs::RTC_HOURS_ALARM, hrs);
            r.write(regs::RTC_MINUTES_ALARM, min);
            r.write(regs::RTC_SECONDS_ALARM, sec);
            if let Some(d) = day_reg {
                r.write(d, mday);
                if let Some(m) = mon_reg {
                    r.write(m, mon);
                }
            }
            if enabled {
                irq_enable(r, RTC_AIE);
            }
        })
        .await?;
        self.alarm_expires = Some(alarm.to_time64());
        Ok(())
    }

    /// `cmos_alarm_irq_enable`: `RTC_AIE` on or off, returning the flags
    /// `cmos_checkintr` saw.
    #[inline]
    pub fn alarm_irq_enable(&self, enabled: bool) -> IrqStatus {
        self.irq_set(RTC_AIE, enabled)
    }

    /// `RTC_PIE` on or off (the legacy `rtc_ioctl(RTC_PIE_ON/OFF)` path).
    #[inline]
    pub fn periodic_irq_enable(&self, enabled: bool) -> IrqStatus {
        self.irq_set(RTC_PIE, enabled)
    }

    /// `RTC_UIE` on or off (`RTC_UIE_ON/OFF`).
    #[inline]
    pub fn update_irq_enable(&self, enabled: bool) -> IrqStatus {
        self.irq_set(RTC_UIE, enabled)
    }

    #[inline]
    fn irq_set(&self, mask: u8, enabled: bool) -> IrqStatus {
        if enabled {
            irq_enable(&self.regs, mask)
        } else {
            irq_disable(&self.regs, mask)
        }
    }

    /// `cmos_interrupt`: read and clear the flags, mask them with the
    /// enables, and if the alarm fired disable `RTC_AIE` ("All Linux RTC
    /// alarms should be treated as if they were oneshot") and read the
    /// flags once more. Sync; call it from the IRQ 8 handler or a poll
    /// loop.
    #[inline]
    pub fn handle_irq(&mut self) -> IrqStatus {
        let r = &self.regs;
        let irqstat = r.read(regs::RTC_INTR_FLAGS);
        let rtc_control = r.read(regs::RTC_CONTROL);
        let irqstat = irqstat & ((rtc_control & RTC_IRQMASK) | RTC_IRQF);
        if irqstat & RTC_AIE != 0 {
            r.write(regs::RTC_CONTROL, rtc_control & !RTC_AIE);
            r.read(regs::RTC_INTR_FLAGS);
            self.alarm_expires = None;
        }
        IrqStatus::from_masked(irqstat)
    }

    /// `cmos_checkintr` on its own: read `RTC_INTR_FLAGS` (clearing it)
    /// masked by the current enables.
    #[inline]
    pub fn check_intr(&self) -> IrqStatus {
        let ctrl = self.regs.read(regs::RTC_CONTROL);
        checkintr(&self.regs, ctrl)
    }

    /// Program the periodic interrupt / square wave rate: `None` turns it
    /// off (`RTC_RATE_SELECT = 0`), `Some(hz)` must be a power of two in
    /// 2..=8192. Preserves the divider bits. Returns the register A value
    /// written.
    pub fn set_periodic_rate(&self, hz: Option<u32>) -> Result<RegA> {
        let rs = match hz {
            None => 0,
            Some(hz) => rate_select_for_hz(hz).ok_or(Invalid::Rate(hz))?,
        };
        let a = self.regs.reg_a().with(RegA::RATE_SELECT, rs);
        self.regs.write(regs::RTC_FREQ_SELECT, a.raw());
        Ok(a)
    }

    /// The current periodic rate code (`RTC_RATE_SELECT`).
    #[inline]
    pub fn periodic_rate_select(&self) -> u8 {
        self.regs.reg_a().get(RegA::RATE_SELECT)
    }

    /// `cmos_nvram_read` of one byte: `off` counts from the first NVRAM
    /// byte (`NVRAM_OFFSET`); bytes at 128 and above go through bank 2
    /// when the address space has it.
    pub fn nvram_read(&self, off: u16) -> Result<u8> {
        let addr = self.nvram_addr(off)?;
        Ok(if addr < 128 {
            self.regs.read(addr as u8)
        } else {
            self.regs.read_bank2((addr - 128) as u8)
        })
    }

    /// `cmos_nvram_write` of one byte. The FADT's alarm and century
    /// registers are skipped ("don't trash RTC registers").
    pub fn nvram_write(&self, off: u16, val: u8) -> Result<()> {
        let addr = self.nvram_addr(off)?;
        let reserved = [
            self.cfg.day_alarm_reg,
            self.cfg.mon_alarm_reg,
            self.cfg.century_reg,
        ];
        if reserved.contains(&Some(addr as u8)) {
            return Ok(());
        }
        if addr < 128 {
            self.regs.write(addr as u8, val);
        } else {
            self.regs.write_bank2((addr - 128) as u8, val);
        }
        Ok(())
    }

    fn nvram_addr(&self, off: u16) -> Result<u16> {
        let addr = off.saturating_add(u16::from(NVRAM_OFFSET));
        // Bank 2 (128..256) on a chip configured without it is a missing
        // feature; anything else past the address space is a bad offset.
        if (128..256).contains(&addr) && self.cfg.address_space <= 128 {
            return Err(Unsupported::Bank2.into());
        }
        if addr >= self.cfg.address_space {
            return Err(Invalid::NvramOffset(off).into());
        }
        Ok(addr)
    }
}

/// `cmos_checkintr`: "after changing RTC_xIE bits we always read
/// INTR_FLAGS; allegedly some older rtcs need that to handle irqs
/// properly".
#[inline]
fn checkintr<M: Mmio>(r: &Regs<M>, rtc_control: u8) -> IrqStatus {
    let rtc_intr = r.read(regs::RTC_INTR_FLAGS);
    IrqStatus::from_masked(rtc_intr & ((rtc_control & RTC_IRQMASK) | RTC_IRQF))
}

/// `cmos_irq_enable`: "flush any pending IRQ status, notably for update
/// irqs, before we enable new IRQs", set the bits, check again.
#[inline]
fn irq_enable<M: Mmio>(r: &Regs<M>, mask: u8) -> IrqStatus {
    let rtc_control = r.read(regs::RTC_CONTROL);
    checkintr(r, rtc_control);
    let rtc_control = rtc_control | mask;
    r.write(regs::RTC_CONTROL, rtc_control);
    checkintr(r, rtc_control)
}

/// `cmos_irq_disable`.
#[inline]
fn irq_disable<M: Mmio>(r: &Regs<M>, mask: u8) -> IrqStatus {
    let rtc_control = r.read(regs::RTC_CONTROL) & !mask;
    r.write(regs::RTC_CONTROL, rtc_control);
    checkintr(r, rtc_control)
}

impl RegC {
    /// The flags as an [`IrqStatus`] without masking by the enables.
    #[inline]
    #[must_use]
    pub const fn status(self) -> IrqStatus {
        IrqStatus::from_masked(self.0)
    }
}
