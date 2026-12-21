//! ISP cooling. Linux isp_cooling.c, isp_cooling_table_init,
//! get_property and isp_apply_cooling.
use crate::{Fault, Invalid, Result};

/// Unique frame rates in cooling order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Table<'a>(&'a [u32]);
impl<'a> Table<'a> {
    /// Parse a named ECT thermal function into caller storage, packing
    /// consecutive identical limits. Accept both ascending and descending
    /// order. Zero is a valid request to suspend streaming.
    pub fn new(image: ect::Ect<'_>, name: &str, out: &'a mut [u32]) -> Result<Self> {
        let mut n = 0;
        let mut last = None;
        let mut direction = None;
        for range in image.thermal(name).map_err(Fault::Table)? {
            let fps = range.maximum;
            if fps >= u32::MAX - 1 {
                return Err(Invalid::Table.into());
            }
            if let Some(prev) = last {
                if fps == prev {
                    continue;
                }
                let descending = prev > fps;
                if direction.is_some_and(|dir| dir != descending) {
                    return Err(Invalid::Table.into());
                }
                direction = Some(descending);
            }
            *out.get_mut(n).ok_or(Invalid::Capacity)? = fps;
            last = Some(fps);
            n += 1;
        }
        if n == 0 {
            return Err(Invalid::Table.into());
        }
        let out = &mut out[..n];
        if direction == Some(false) {
            out.reverse();
        }
        Ok(Self(out))
    }
    /// Highest cooling state, corresponding to the lowest frame rate.
    #[must_use]
    pub const fn maximum(self) -> u32 {
        self.0.len() as u32 - 1
    }
    /// Maximum frames per second for a state.
    #[inline]
    pub fn fps(self, state: u32) -> Result<u32> {
        Ok(*self.0.get(state as usize).ok_or(Invalid::Level)?)
    }
    /// Exact lookup for a requested frame rate.
    #[inline]
    pub fn level(self, fps: u32) -> Result<u32> {
        self.0
            .binary_search_by(|x| fps.cmp(x))
            .map(|i| i as u32)
            .map_err(|_| Invalid::Level.into())
    }
    /// Upper bound for one trip, conservatively falling back to the
    /// highest state for an unrecognized rate.
    #[must_use]
    pub fn limit(self, range: ect::Range) -> u32 {
        self.level(range.maximum).unwrap_or_else(|_| self.maximum())
    }
}
/// A new limit for the camera pipeline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Notice {
    /// Cooling state.
    pub state: u32,
    /// Maximum number of frames per second.
    pub fps: u32,
}

/// Apply a limit using [Self::apply] or route it to a work queue via
/// the [thermal::Cooling] interface. A callback runs only on changes.
pub struct Isp<'a> {
    table: Table<'a>,
    current: u32,
}
impl<'a> Isp<'a> {
    /// Start at the highest supported frame rate.
    #[must_use]
    pub const fn new(table: Table<'a>) -> Self {
        Self { table, current: 0 }
    }
    /// Validate a new level and produce any notification.
    #[inline]
    pub fn apply(&mut self, state: u32) -> Result<Option<Notice>> {
        if self.current == state {
            return Ok(None);
        }
        let fps = self.table.fps(state)?;
        self.current = state;
        Ok(Some(Notice { state, fps }))
    }
}
impl<F: FnMut(Notice) + ?Sized> thermal::Cooling<F> for Isp<'_> {
    type Error = crate::Error;
    fn maximum(&self) -> u32 {
        self.table.maximum()
    }
    fn current(&self) -> u32 {
        self.current
    }
    fn cool<H: hw::Sleep + hw::Diag + ?Sized>(
        &mut self,
        notify: &mut F,
        _: &H,
        state: u32,
    ) -> impl core::future::Future<Output = Result<()>> {
        core::future::ready(self.apply(state).map(|change| {
            if let Some(n) = change {
                notify(n);
            }
        }))
    }
}
