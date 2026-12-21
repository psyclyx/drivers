//! Coordinates and contact hysteresis. linux: qbt_touch_report_event,
//! qbt_touch_filter_aoi_region and qbt_touch_filter_by_radius.
use crate::{Error, Invalid, Phase, Result};
use touch::{Active, Contact, SLOTS, Tool};

/// Absolute position.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Point {
    /// Horizontal coordinate.
    pub x: u16,
    /// Vertical coordinate.
    pub y: u16,
}

/// Maximum ignored displacement on each axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Radius {
    /// Horizontal distance.
    pub x: u16,
    /// Vertical distance.
    pub y: u16,
}

impl Radius {
    /// Motion must exceed at least one threshold. Computing from the last
    /// emitted position is equivalent to summing consecutive signed deltas.
    pub const fn moved(self, from: Point, to: Point) -> bool {
        from.x.abs_diff(to.x) > self.x || from.y.abs_diff(to.y) > self.y
    }
}
/// Inclusive region in display coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Area {
    /// Minimum X.
    pub left: u16,
    /// Minimum Y.
    pub top: u16,
    /// Maximum X.
    pub right: u16,
    /// Maximum Y.
    pub bottom: u16,
}

impl Area {
    /// Check that both axes are ordered.
    pub const fn valid(self) -> bool {
        self.left <= self.right && self.top <= self.bottom
    }
    /// Test both boundaries inclusively.
    pub const fn contains(self, point: Point) -> bool {
        point.x >= self.left
            && point.x <= self.right
            && point.y >= self.top
            && point.y <= self.bottom
    }
    /// Extend each edge by half the original extent. Clamp edges beyond
    /// the supported coordinate domain. linux: QBT_CONFIGURE_TOUCH_FD_V3.
    pub const fn expanded(self) -> Result<Self> {
        if !self.valid() {
            return Err(Error::Invalid(Invalid::Area));
        }
        let x = (self.right - self.left) / 2;
        let y = (self.bottom - self.top) / 2;
        Ok(Self {
            left: self.left.saturating_sub(x),
            right: self.right.saturating_add(x),
            top: self.top.saturating_sub(y),
            bottom: self.bottom.saturating_add(y),
        })
    }
}
/// Common coordinate scale for both axes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Scale {
    source: u16,
    target: u16,
}
impl Scale {
    /// Native display coordinates.
    pub const UNITY: Self = Self {
        source: 1,
        target: 1,
    };
    /// Map a source touch width to the advertised display width.
    pub const fn new(source: u16, target: u16) -> Result<Self> {
        if source == 0 || target == 0 {
            return Err(Error::Invalid(Invalid::Width));
        }
        Ok(Self { source, target })
    }
    /// Centered QBT configuration, where display width is left plus right.
    pub fn centered(source: u16, area: Area) -> Result<Self> {
        if !area.valid() {
            return Err(Error::Invalid(Invalid::Area));
        }
        Self::new(
            source,
            area.left
                .checked_add(area.right)
                .ok_or(Error::Invalid(Invalid::Width))?,
        )
    }
    /// Map an axis using integer truncation.
    pub fn axis(self, v: u16) -> Result<u16> {
        let n = u32::from(v) * u32::from(self.target) / u32::from(self.source);
        u16::try_from(n).map_err(|_| Error::Invalid(Invalid::Coordinate))
    }
    /// Map a native sensor position to display coordinates.
    pub fn point(self, p: Point) -> Result<Point> {
        Ok(Point {
            x: self.axis(p.x)?,
            y: self.axis(p.y)?,
        })
    }
}
/// QBT v3 touch controls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy {
    /// Entry rectangle.
    pub area: Area,
    /// Touch-to-display mapping.
    pub scale: Scale,
    /// Optional movement filter.
    pub radius: Option<Radius>,
    /// Report software finger events.
    pub events: bool,
    /// Drive the optional INTR2 output.
    pub intr2: bool,
}

impl Policy {
    /// Ignore touch snapshots until configured.
    pub const DISABLED: Self = Self {
        area: Area {
            left: 0,
            right: 0,
            top: 0,
            bottom: 0,
        },
        scale: Scale::UNITY,
        radius: None,
        events: false,
        intr2: false,
    };
}
#[derive(Clone, Copy, Debug, Default)]
pub(crate) enum Change {
    #[default]
    Still,
    Release,
    Touch(Contact, Option<u16>),
}

/// One synchronized set of Type B slot updates. Start with an empty set
/// at each report boundary. Omitted slots retain their current contacts.
///
/// Use [`Self::record`] to collect changes from [`touch::Tracker::apply`]
/// or a trusted, sparse event source. Submit the set as a whole with
/// [`crate::Controller::updates`]. Discard an incomplete or invalid set.
#[derive(Clone, Copy, Debug, Default)]
pub struct Updates {
    pub(crate) slots: [Change; SLOTS],
}

impl Updates {
    /// Empty report. No slot will change.
    pub const fn new() -> Self {
        Self {
            slots: [Change::Still; SLOTS],
        }
    }

    /// Record a new or updated contact or a release (`None`). The last
    /// update to a slot wins, including tool replacement within a report.
    pub fn record(&mut self, slot: u8, value: Option<Active>) -> Result<()> {
        let entry = self
            .slots
            .get_mut(usize::from(slot))
            .ok_or(Error::Invalid(Invalid::Slot))?;
        *entry = match value {
            Some(active) => Change::Touch(active.contact, Some(active.tracking_id)),
            None => Change::Release,
        };
        Ok(())
    }
}

/// Per-slot filter state. A retained position lets an absent contact
/// release at its last measured coordinates.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Slot {
    pub(crate) point: Point,
    last: Point,
    identity: Option<(Tool, Option<u16>)>,
}
impl Slot {
    pub(crate) const fn active(self) -> bool {
        self.identity.is_some()
    }
    pub(crate) fn update(
        &mut self,
        policy: Policy,
        exit: Area,
        change: Change,
    ) -> Result<Option<Phase>> {
        let (c, id) = match change {
            Change::Still => return Ok(None),
            Change::Release => return Ok(self.release()),
            Change::Touch(c, id) => (c, id),
        };
        let p = policy.scale.point(Point { x: c.x, y: c.y })?;
        let identity = Some((c.tool, id));
        self.point = p;
        if self.active() {
            if !exit.contains(p) {
                return Ok(self.release());
            }
        } else if !policy.area.contains(p) {
            return Ok(None);
        }
        let phase = if self.identity == identity {
            if policy
                .radius
                .is_some_and(|radius| !radius.moved(self.last, p))
            {
                return Ok(None);
            }
            Phase::Move
        } else {
            Phase::Down
        };
        self.last = p;
        self.identity = identity;
        Ok(Some(phase))
    }
    pub(crate) fn release(&mut self) -> Option<Phase> {
        self.identity.take().map(|_| Phase::Up)
    }
}
