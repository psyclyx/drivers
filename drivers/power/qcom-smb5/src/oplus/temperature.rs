//! Direction-dependent thresholds. Linux changes the edge a sample
//! just crossed, never the next one when travelling in the same direction.
//! linux: oplus_chg_battery_temp_anti_shake_handle,
//! oplus_chg_battery_temp_normal_anti_shake_handle, oplus_chg_check_tled_status.
use super::{Display, Profile, Stop, Zone};
use core::cmp::Ordering;

// Region indices increase with temperature. Each trip separates index
// i from i + 1. Record the direction at entry until the next change.
#[derive(Clone, Copy)]
struct Entry {
    index: usize,
    at: i32,
    direction: Ordering,
}
impl Entry {
    const NEW: Self = Self {
        index: usize::MAX,
        at: 0,
        direction: Ordering::Equal,
    };
    fn enter(&mut self, index: usize, temp: i32) -> bool {
        if index == self.index {
            return false;
        }
        self.direction = if self.index == usize::MAX {
            Ordering::Equal
        } else {
            temp.cmp(&self.at)
        };
        self.index = index;
        self.at = temp;
        true
    }
    fn edge(self, trip: i32, i: usize, margin: i32) -> i32 {
        if self.index == i + 1 && self.direction == Ordering::Greater {
            trip.saturating_sub(margin)
        } else if self.index == i && self.direction == Ordering::Less {
            trip.saturating_add(margin)
        } else {
            trip
        }
    }
}

pub(super) struct Temperature {
    pack: Entry,
    phase: Entry,
    screen: Entry,
    observations: [u8; 3],
}

impl Temperature {
    pub(super) const NEW: Self = Self {
        pack: Entry::NEW,
        // Linux starts in phase one with an above-range previous
        // temperature, applying the cooling margin on the first change.
        phase: Entry {
            index: 0,
            at: i32::MAX,
            ..Entry::NEW
        },
        screen: Entry {
            index: 0,
            ..Entry::NEW
        },
        observations: [0; 3],
    };

    pub(super) fn clear_counts(&mut self) {
        self.observations = [0; 3];
    }

    // Never widen the chargeable range while debouncing an edge.
    fn bounds(&self, cold: i32, hot: i32) -> (i32, i32) {
        (
            cold.max(self.pack.edge(cold, 0, 2000)),
            hot.min(self.pack.edge(hot, 6, 2000)),
        )
    }

    fn band(&mut self, p: &Profile, t: i32) -> Result<Zone, Stop> {
        if t <= p.removed_mc {
            self.pack = Entry::NEW;
            return Err(Stop::Removed);
        }
        let (lower, upper) = self.bounds(p.bands[0].start_mc, p.hot_mc);
        if t < lower {
            self.pack.enter(0, t);
            return Err(Stop::Cold);
        }
        if t > upper {
            self.pack.enter(7, t);
            return Err(Stop::Hot);
        }
        let mut zone = Zone::Cold;
        for z in Zone::ALL.into_iter().skip(1) {
            let i = z as usize;
            let margin = if self.pack.index == Zone::Normal as usize + 1 {
                0
            } else if z == Zone::LittleCold {
                500
            } else {
                2000
            };
            if t >= self.pack.edge(p.bands[i].start_mc, i, margin) {
                zone = z;
            }
        }
        self.pack.enter(zone as usize + 1, t);
        Ok(zone)
    }

    pub(super) fn sample(&mut self, p: &Profile, t: i32) -> Result<(Zone, Option<usize>), Stop> {
        let zone = self.band(p, t);
        let phase = if let Some(phases) = &p.phases
            && zone == Ok(Zone::Normal)
        {
            let mut index = 0;
            for (i, phase) in phases.iter().enumerate().skip(1) {
                if t >= self.phase.edge(phase.start_mc, i - 1, 2000) {
                    index = i;
                }
            }
            self.phase.enter(index, t);
            Some(index)
        } else {
            // Preserve the previous normal phase until we re-enter.
            None
        };
        Ok((zone?, phase))
    }

    pub(super) fn last_phase_hot(&self) -> bool {
        self.phase.index == 5
    }

    pub(super) fn display(&mut self, d: Display, t: i32) -> u16 {
        let next = if t > self.screen.edge(d.trips_mc[1], 1, 1000) {
            2
        } else {
            usize::from(t > self.screen.edge(d.trips_mc[0], 0, 1000))
        };
        self.observations[next] += 1;
        if self.observations[next] >= 4 {
            self.clear_counts();
            let prior = self.screen.index;
            if self.screen.enter(next, t) {
                // The display compares confirmed bands, even on a jump.
                self.screen.direction = next.cmp(&prior);
            }
        }
        d.input_ma[self.screen.index]
    }
}

#[cfg(kani)]
#[kani::proof]
fn thermal_cutoffs() {
    let mut t = Temperature::NEW;
    t.pack.index = kani::any();
    t.pack.at = kani::any();
    t.pack.direction = if kani::any() {
        Ordering::Greater
    } else {
        Ordering::Less
    };
    let index: usize = kani::any();
    kani::assume(index <= 7);
    t.pack.enter(index, kani::any());
    let cold = kani::any();
    let hot = kani::any();
    let (min, max) = t.bounds(cold, hot);
    assert!(cold <= min && min <= cold.saturating_add(2000));
    assert!(hot >= max && max >= hot.saturating_sub(2000));
    if index != 0 {
        assert_eq!(cold, min);
    }
    if index != 7 {
        assert_eq!(hot, max);
    }
}
