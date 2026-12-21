//! Calendar ticks and the two field-selectable alarm comparators.
use crate::Bank;
use hw::{Instant, time::s};
use rtc::RtcTime;
use s2mpg14::{
    bank::{PM, RTC},
    calendar,
};

/// The first matching second strictly after the observation. An alarm
/// with no compare enables does not assert. Skip entire dates instead of
/// running the simulation one tick at a time through long sleeps.
fn next_match(raw: &[u8], after: i64) -> Option<i64> {
    let data: [u8; 7] = raw.try_into().ok()?;
    let selected = |i: usize| data[i] & 128 != 0;
    if data.iter().all(|v| v & 128 == 0) {
        return None;
    }
    let alarm = calendar::decode(data)?;
    if data.iter().all(|v| v & 128 != 0) {
        let at = alarm.to_secs();
        return (at > after).then_some(at);
    }
    let mut day = (after + 1).div_euclid(86_400) * 86_400;
    if selected(6) {
        day = day.max(RtcTime::new(alarm.year, 1, 1, 0, 0, 0).to_secs());
    }
    let limit = RtcTime::new(
        if selected(6) { alarm.year + 1 } else { 2128 },
        1,
        1,
        0,
        0,
        0,
    )
    .to_secs();
    while day < limit {
        let date = RtcTime::from_secs(day);
        if (!selected(5) || date.month == alarm.month)
            && (!selected(4) || date.day == alarm.day)
            && (!selected(3) || date.weekday() == alarm.weekday())
        {
            let first = (after + 1 - day).max(0);
            for h in first / 3600..24 {
                if selected(2) && h != i64::from(alarm.hour) {
                    continue;
                }
                let hour = h * 3600;
                for m in (first - hour).max(0) / 60..60 {
                    if selected(1) && m != i64::from(alarm.min) {
                        continue;
                    }
                    let base = hour + m * 60;
                    let sec = if selected(0) {
                        i64::from(alarm.sec)
                    } else {
                        (first - base).max(0)
                    };
                    if base + sec >= first {
                        return Some(day + base + sec);
                    }
                }
            }
        }
        day += 86_400;
    }
    None
}

impl Bank {
    pub(super) fn rtc_irqs(&self) -> u8 {
        if self.addr != PM.addr {
            return 0;
        }
        self.lines.as_ref().map_or(0, |l| l.get())
    }

    pub(super) fn rearm(&mut self) {
        if let Some((t, start)) = self.clock {
            let at = t.to_secs() + self.now.since(start).as_secs().cast_signed();
            self.matches = [
                next_match(&self.alarm[..7], at),
                next_match(&self.alarm[7..], at),
            ];
        }
    }

    pub(super) fn tick_clock(&mut self, now: Instant) -> Option<Instant> {
        if self.addr != RTC.addr {
            return None;
        }
        let (t, start) = self.clock?;
        let signals = self.lines.as_ref()?;
        let mut status = signals.get();
        let base = t.to_secs();
        let current = base + now.since(start).as_secs().cast_signed();
        let previous = base + self.now.since(start).as_secs().cast_signed();
        if current > previous {
            status |= 8;
        }
        if current / 60 > previous / 60 {
            status |= 1;
        }
        let mut next = None;
        let mut schedule = |at: i64| {
            let instant = start + s((at - base).cast_unsigned());
            if instant > now && next.is_none_or(|old| instant < old) {
                next = Some(instant);
            }
        };
        // A latched source cannot signal twice before PM_INT2 is read.
        if status & 8 == 0 {
            schedule(current + 1);
        }
        if status & 1 == 0 {
            schedule((current / 60 + 1) * 60);
        }
        for (i, slot) in self.matches.iter_mut().enumerate() {
            let bit = 4 >> i;
            if slot.is_some_and(|at| at <= current) {
                status |= bit;
                *slot = next_match(&self.alarm[i * 7..i * 7 + 7], current);
            }
            if status & bit == 0
                && let Some(at) = *slot
            {
                schedule(at);
            }
        }
        signals.set(status);
        next
    }
}
