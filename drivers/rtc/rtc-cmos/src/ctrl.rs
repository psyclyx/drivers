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
//! | [`IrqHandle::take_irq`], [`Controller::on_irq`] | `cmos_interrupt` |
//! | [`Controller::set_periodic_rate`] | the `RTC_RATE_SELECT` programming of the legacy `rtc_ioctl(RTC_IRQP_SET)` |
//! | [`Controller::nvram_read`], [`Controller::nvram_write`] | `cmos_nvram_read`, `cmos_nvram_write` |
//!
//! Everything that waits is an `async fn` whose only `Pending` comes from
//! `Sleep::sleep`, bounded by [`Timeouts`].

use hw::time::{ms, us};
use hw::{Bound, Diag, Mmio, Sleep, log, wait};

use crate::error::{AlarmRange, Error, Invalid, Result, Unsupported, Wait};
use crate::regs::{
    self, INDEX_NMI_DISABLE, NVRAM_OFFSET, PC_CENTURY_REG, RTC_AIE, RTC_AMD_BANK_SELECT,
    RTC_DIV_RESET2, RTC_IRQF, RTC_IRQMASK, RTC_PIE, RTC_SET, RTC_UIE, RTC_UIP, RegA, RegC, RegD,
    Regs,
};
use crate::wire::{
    AlarmKind, AlarmTime, Encoding, RtcTime, decode_alarm_field, encode_alarm_field,
    rate_select_for_hz, year_from_registers, year_to_registers,
};

/// Every bounded wait the control path performs, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `RTC_UIP` to clear for a time read (`cmos_read_time` passes
    /// `mc146818_get_time(t, 1000)`: 1000 ms), polled every
    /// `UIP_RECHECK_DELAY` (`udelay(100)`).
    pub uip: Bound,
    /// `RTC_UIP` to clear for an alarm read or write (`cmos_read_alarm` /
    /// `cmos_set_alarm` pass 10 ms).
    pub uip_alarm: Bound,
    /// How long `UIP` may stay set before the chip is "apparently broken
    /// or not present" (`mc146818_does_rtc_work`: 1000 ms).
    pub rtc_works: Bound,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        uip: Bound::new(ms(1000), us(100)),
        uip_alarm: Bound::new(ms(10), us(100)),
        rtc_works: Bound::new(ms(1000), us(100)),
    };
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
    pub const fn pc() -> Self {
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
            ..Self::pc()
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

    /// The flags of an `RTC_INTR_FLAGS` value `flags` that `RTC_CONTROL`
    /// `control` enables, plus `RTC_IRQF` (`irqstat &= (rtc_control &
    /// RTC_IRQMASK) | RTC_IRQF`).
    #[inline]
    #[must_use]
    pub const fn masked(flags: u8, control: u8) -> Self {
        Self::from_masked(flags & ((control & RTC_IRQMASK) | RTC_IRQF))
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
            return Err(Error::Gone);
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
    /// progress, within `bound` on the caller's clock.
    ///
    /// The sequence per attempt is Linux's: read `RTC_SECONDS`, bail out
    /// (and sleep `bound.poll`) if `RTC_UIP` is set, revalidate the seconds
    /// ("a long lasting NMI which happens to hit after the UIP check
    /// cannot make an update cycle invisible"), run the callback, check
    /// `UIP` again ("if it is set now then the above values may contain
    /// garbage"), and revalidate the seconds once more. Linux bounds the
    /// loop by iteration count (10 per millisecond of `timeout`); this
    /// bounds it on `Clock::now`, which is the same bound when every
    /// iteration sleeps and a shorter one when the chip keeps changing
    /// seconds without raising `UIP`. "Warning: callback may be executed
    /// more then once."
    async fn avoid_uip<H: Sleep + Diag + ?Sized, R>(
        &self,
        hal: &H,
        bound: Bound,
        mut callback: impl FnMut(&Regs<M>, u8) -> R,
    ) -> Result<R> {
        let regs = &self.regs;
        wait::until(hal, Wait::UipClear, bound, || {
            let seconds = regs.read(regs::RTC_SECONDS);
            let a = regs.read(regs::RTC_FREQ_SELECT);
            // Register A all ones is no chip: `DV = 7` holds the divider
            // in reset, so `UIP` cannot be set with it. Linux would spin
            // out its timeout; report the empty port at once.
            if a == 0xff {
                return Some(Err(Error::Gone));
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
        .await?
    }

    /// `mc146818_does_rtc_work`: "If the UIP (Update-in-progress) bit of
    /// the RTC is set for more then 10ms, the RTC is apparently broken or
    /// not present." Succeeds once a consistent read window is found
    /// within `Timeouts::rtc_works`.
    pub async fn does_rtc_work<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        self.avoid_uip(hal, self.cfg.timeouts.rtc_works, |_, _| ())
            .await
    }

    /// `mc146818_get_time` + `rtc_valid_tm`: the current time.
    pub async fn read_time<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<RtcTime> {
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
        let t = RtcTime::new(
            year_from_registers(year, century, enc),
            enc.decode(mon),
            enc.decode(mday),
            enc.decode_hours(hour),
            enc.decode(min),
            enc.decode(sec),
        );
        if !valid_tm(&t) {
            log!(
                hal,
                Error,
                "invalid date/time read: {t:?} (ctrl {ctrl:#04x})"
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
        if !valid_tm(t) {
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
            enc.encode(t.day),
            enc.encode(t.month),
            enc.encode(yrs),
            enc.encode(century),
        );
        // The second `RTC_CONTROL` read Linux does under the lock.
        let save_control = r.read(regs::RTC_CONTROL);
        r.write(regs::RTC_CONTROL, save_control | RTC_SET);
        let save_freq_select = r.read(regs::RTC_FREQ_SELECT);
        // Register A all ones is no chip (see `avoid_uip`): the writes
        // below would go nowhere and the clock would silently stay unset.
        if save_freq_select == 0xff {
            return Err(Error::Gone);
        }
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
    pub async fn read_alarm<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<Alarm> {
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
                day: mday.and_then(|v| decode_alarm_field(v, AlarmKind::Mday, enc)),
                month: mon.and_then(|v| decode_alarm_field(v, AlarmKind::Mon, enc)),
            },
            enabled: ctrl & RTC_AIE != 0,
        })
    }

    /// `cmos_validate_alarm`: is `alarm` within reach of the alarm
    /// registers, given `now`?
    pub fn validate_alarm(&self, now: &RtcTime, alarm: &RtcTime) -> Result<()> {
        let range = self.cfg.alarm_range();
        if alarm.to_secs() > alarm_limit(now, range) {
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
    pub async fn set_alarm<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        alarm: &RtcTime,
        enabled: bool,
    ) -> Result<()> {
        if !valid_tm(alarm) {
            return Err(Invalid::Time.into());
        }
        let now = self.read_time(hal).await?;
        self.validate_alarm(&now, alarm)?;
        let enc = Encoding::from_control(self.regs.read(regs::RTC_CONTROL), self.cfg.always_bcd);
        if !enc.h24 {
            return Err(Unsupported::Alarm12Hour.into());
        }
        let mon = encode_alarm_field(alarm.month, AlarmKind::Mon, enc);
        let mday = encode_alarm_field(alarm.day, AlarmKind::Mday, enc);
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
        self.alarm_expires = Some(alarm.to_secs());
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

    /// `cmos_interrupt` from the control context (a poll loop, or a
    /// caller with one context): [`take_irq`](IrqHandle::take_irq) then
    /// [`on_irq`](Self::on_irq).
    #[inline]
    pub fn take_irq(&mut self) -> IrqStatus {
        let irq = take_irq(&self.regs);
        self.on_irq(irq);
        irq
    }

    /// Apply what the interrupt context reported: an alarm that fired is
    /// spent (`cmos->alarm_expires = 0` in `cmos_interrupt`'s caller).
    #[inline]
    pub fn on_irq(&mut self, irq: IrqStatus) {
        if irq.alarm {
            self.alarm_expires = None;
        }
    }

    /// A handle for the interrupt context: the register pair over a
    /// second register handle, nothing else. The pair is still one index
    /// register: the caller keeps the IRQ 8 handler and the control path
    /// from interleaving accesses (Linux's `rtc_lock`, taken in both).
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
        }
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
        let a = self.regs.reg_a();
        // All ones is no chip (see `avoid_uip`), not a rate to preserve.
        if a.0 == 0xff {
            return Err(Error::Gone);
        }
        let a = a.with(RegA::RATE_SELECT, rs);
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
    ///
    /// `0xff` is a valid NVRAM byte and what an empty port reads, so a
    /// byte of `0xff` is confirmed against register D, whose bits 0..=6
    /// read zero on a live chip: all ones there is [`Error::Gone`]. Linux
    /// returns the byte unchecked; one extra index/data pair on the rare
    /// `0xff` byte keeps a departed chip from reading as erased NVRAM.
    pub fn nvram_read(&self, off: u16) -> Result<u8> {
        let addr = self.nvram_addr(off)?;
        let b = if addr < 128 {
            self.regs.read(addr as u8)
        } else {
            self.regs.read_bank2((addr - 128) as u8)
        };
        if b == 0xff && self.regs.reg_d().0 == 0xff {
            return Err(Error::Gone);
        }
        Ok(b)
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

/// The interrupt context's value ([`Controller::irq_handle`]): the
/// register pair and nothing else. Its one method takes no environment,
/// so the IRQ path cannot wait or log.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: Regs<M>,
}

impl<M: Mmio> IrqHandle<M> {
    /// `cmos_interrupt`: read and clear the flags, mask them with the
    /// enables, and if the alarm fired disable `RTC_AIE` ("All Linux RTC
    /// alarms should be treated as if they were oneshot") and read the
    /// flags once more. Hand the result to [`Controller::on_irq`].
    #[inline]
    pub fn take_irq(&self) -> IrqStatus {
        take_irq(&self.regs)
    }
}

/// `cmos_interrupt`'s register half.
#[inline]
fn take_irq<M: Mmio>(r: &Regs<M>) -> IrqStatus {
    let rtc_intr = r.read(regs::RTC_INTR_FLAGS);
    let rtc_control = r.read(regs::RTC_CONTROL);
    let irq = IrqStatus::masked(rtc_intr, rtc_control);
    if irq.alarm {
        // `irqstat & RTC_AIE`: the alarm flag and its enable share bit 5.
        r.write(regs::RTC_CONTROL, rtc_control & !RTC_AIE);
        r.read(regs::RTC_INTR_FLAGS);
    }
    irq
}

/// `cmos_checkintr`: "after changing RTC_xIE bits we always read
/// INTR_FLAGS; allegedly some older rtcs need that to handle irqs
/// properly".
#[inline]
fn checkintr<M: Mmio>(r: &Regs<M>, rtc_control: u8) -> IrqStatus {
    let rtc_intr = r.read(regs::RTC_INTR_FLAGS);
    IrqStatus::masked(rtc_intr, rtc_control)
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

/// `rtc_valid_tm`: a real date and time, from 1970 on (`tm_year >= 70`).
#[inline]
const fn valid_tm(t: &RtcTime) -> bool {
    t.year >= 1970 && t.is_valid()
}

/// `cmos_validate_alarm`'s bound: the last second an alarm may be set to,
/// `now` plus one day, one month or one year (a day of month the target
/// month lacks is clamped to its last day), minus one second.
#[must_use]
pub const fn alarm_limit(now: &RtcTime, range: AlarmRange) -> i64 {
    let mut max = *now;
    match range {
        AlarmRange::Day => return now.to_secs() + 24 * 60 * 60 - 1,
        AlarmRange::Month => {
            if max.month == 12 {
                max.month = 1;
                max.year += 1;
            } else {
                max.month += 1;
            }
        }
        AlarmRange::Year => max.year += 1,
    }
    let last = rtc::days_in_month(max.month, max.year);
    if max.day > last {
        max.day = last;
    }
    max.to_secs() - 1
}

#[cfg(test)]
mod tests {
    use super::{AlarmRange, RtcTime, alarm_limit};

    /// The day of a longer month is clamped, also to and from a leap day.
    #[test]
    fn the_alarm_limit_stays_in_a_shorter_month() {
        for (range, from, to) in [
            (AlarmRange::Month, (2023, 1, 31), (2023, 2, 28)),
            (AlarmRange::Month, (2024, 1, 31), (2024, 2, 29)),
            (AlarmRange::Month, (2024, 3, 31), (2024, 4, 30)),
            (AlarmRange::Month, (2023, 12, 31), (2024, 1, 31)),
            (AlarmRange::Year, (2024, 2, 29), (2025, 2, 28)),
        ] {
            let at = |(y, m, d)| RtcTime::new(y, m, d, 10, 20, 30);
            assert_eq!(alarm_limit(&at(from), range), at(to).to_secs() - 1);
        }
    }
}
