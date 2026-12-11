//! Clip rectangles: `struct drm_rect` and the helpers of
//! `drivers/gpu/drm/drm_rect.c` / `include/drm/drm_rect.h` a damage-driven
//! driver needs.
//!
//! A [`Rect`] is half-open, `x1..x2` by `y1..y2`, in signed pixels so that
//! a rectangle hanging off the top-left edge clips correctly. Every
//! operation saturates instead of overflowing.

/// `struct drm_rect`: the pixels `x1 <= x < x2`, `y1 <= y < y2`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Rect {
    /// Left edge (inclusive).
    pub x1: i32,
    /// Top edge (inclusive).
    pub y1: i32,
    /// Right edge (exclusive).
    pub x2: i32,
    /// Bottom edge (exclusive).
    pub y2: i32,
}

impl Rect {
    /// `DRM_RECT_INIT(x, y, w, h)`; saturates at `i32::MAX`.
    #[must_use]
    pub const fn new(x: i32, y: i32, w: u32, h: u32) -> Self {
        Self {
            x1: x,
            y1: y,
            x2: x.saturating_add_unsigned(w),
            y2: y.saturating_add_unsigned(h),
        }
    }

    /// The rectangle `0..w` by `0..h`.
    #[must_use]
    pub const fn from_size(w: u32, h: u32) -> Self {
        Self::new(0, 0, w, h)
    }

    /// `drm_rect_width()`, clamped at zero.
    #[must_use]
    pub const fn width(&self) -> u32 {
        if self.x2 > self.x1 {
            self.x2.abs_diff(self.x1)
        } else {
            0
        }
    }

    /// `drm_rect_height()`, clamped at zero.
    #[must_use]
    pub const fn height(&self) -> u32 {
        if self.y2 > self.y1 {
            self.y2.abs_diff(self.y1)
        } else {
            0
        }
    }

    /// `drm_rect_visible()`: has a nonzero area.
    #[must_use]
    pub const fn is_visible(&self) -> bool {
        self.x2 > self.x1 && self.y2 > self.y1
    }

    /// `drm_rect_intersect()`: the overlap, `None` if it is empty.
    #[must_use]
    pub const fn intersect(&self, other: &Rect) -> Option<Rect> {
        let r = Rect {
            x1: max(self.x1, other.x1),
            y1: max(self.y1, other.y1),
            x2: min(self.x2, other.x2),
            y2: min(self.y2, other.y2),
        };
        if r.is_visible() { Some(r) } else { None }
    }

    /// `drm_rect_translate()`, saturating.
    #[must_use]
    pub const fn translate(&self, dx: i32, dy: i32) -> Rect {
        Rect {
            x1: self.x1.saturating_add(dx),
            y1: self.y1.saturating_add(dy),
            x2: self.x2.saturating_add(dx),
            y2: self.y2.saturating_add(dy),
        }
    }

    /// The smallest rectangle holding both (the merge
    /// `drm_atomic_helper_damage_merged()` performs). An empty side is
    /// ignored.
    #[must_use]
    pub const fn union(&self, other: &Rect) -> Rect {
        if !self.is_visible() {
            return *other;
        }
        if !other.is_visible() {
            return *self;
        }
        Rect {
            x1: min(self.x1, other.x1),
            y1: min(self.y1, other.y1),
            x2: max(self.x2, other.x2),
            y2: max(self.y2, other.y2),
        }
    }

    /// Does the rectangle hold the pixel?
    #[must_use]
    pub const fn contains(&self, x: i32, y: i32) -> bool {
        x >= self.x1 && x < self.x2 && y >= self.y1 && y < self.y2
    }
}

const fn max(a: i32, b: i32) -> i32 {
    if a > b { a } else { b }
}
const fn min(a: i32, b: i32) -> i32 {
    if a < b { a } else { b }
}

/// `drm_atomic_helper_damage_merged()` over a list of damage clips: their
/// union, clipped to `bounds`; `None` when nothing visible is damaged.
#[must_use]
pub fn merge_damage(clips: &[Rect], bounds: &Rect) -> Option<Rect> {
    let mut acc = Rect::default();
    for c in clips {
        if let Some(c) = c.intersect(bounds) {
            acc = acc.union(&c);
        }
    }
    acc.is_visible().then_some(acc)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn intersect_and_union() {
        let a = Rect::new(0, 0, 10, 10);
        let b = Rect::new(5, -3, 10, 5);
        assert_eq!(a.intersect(&b), Some(Rect::new(5, 0, 5, 2)));
        assert_eq!(a.intersect(&Rect::new(10, 0, 4, 4)), None);
        assert_eq!(
            a.union(&b),
            Rect {
                x1: 0,
                y1: -3,
                x2: 15,
                y2: 10
            }
        );
        assert_eq!(Rect::default().union(&b), b);
        assert_eq!(b.width(), 10);
        assert_eq!(
            Rect {
                x1: 3,
                y1: 0,
                x2: 1,
                y2: 1
            }
            .width(),
            0
        );
    }

    #[test]
    fn saturates() {
        let r = Rect::new(i32::MAX - 1, 0, u32::MAX, 1);
        assert_eq!(r.x2, i32::MAX);
        assert_eq!(r.width(), 1);
        let t = Rect::new(0, 0, 1, 1).translate(i32::MIN, i32::MAX);
        assert_eq!(t.x1, i32::MIN);
        assert_eq!(t.y2, i32::MAX);
        assert_eq!(Rect::new(i32::MIN, 0, u32::MAX, 1).width(), u32::MAX);
    }

    #[test]
    fn damage_merge() {
        let bounds = Rect::from_size(100, 50);
        let clips = [
            Rect::new(10, 10, 5, 5),
            Rect::new(200, 0, 5, 5),
            Rect::new(-5, 40, 10, 20),
        ];
        assert_eq!(
            merge_damage(&clips, &bounds),
            Some(Rect {
                x1: 0,
                y1: 10,
                x2: 15,
                y2: 50
            })
        );
        assert_eq!(merge_damage(&clips[1..2], &bounds), None);
        assert_eq!(merge_damage(&[], &bounds), None);
    }
}
