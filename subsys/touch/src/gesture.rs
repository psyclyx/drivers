//! Geometric wake information from a low-power touchscreen.
/// Firmware gesture interpretation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Controller-specific or unrecognized.
    Unknown,
    /// Two taps at the same location.
    DoubleTap,
    /// Bottom to top.
    SwipeUp,
    /// Top to bottom.
    SwipeDown,
    /// Right to left.
    SwipeLeft,
    /// Left to right.
    SwipeRight,
    /// Two simultaneous swipes.
    DoubleSwipe,
    /// Chevron pointing up.
    VeeUp,
    /// Chevron pointing down.
    VeeDown,
    /// Chevron pointing left.
    VeeLeft,
    /// Chevron pointing right.
    VeeRight,
    /// Circular path.
    Circle,
    /// Letter C.
    LetterC,
    /// Letter E.
    LetterE,
    /// Letter M.
    LetterM,
    /// Letter S.
    LetterS,
    /// Letter W.
    LetterW,
    /// Letter Z.
    LetterZ,
}

/// Display coordinates, X then Y.
pub type Point = (u16, u16);

/// One wake report with its original code and control points.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gesture {
    /// Firmware code before normalization.
    pub code: u8,
    /// Normalized gesture.
    pub kind: Kind,
    /// Confidence when reported.
    pub score: Option<u8>,
    /// Beginning of trace.
    pub start: Point,
    /// End of trace.
    pub end: Point,
    /// Intermediate control points in firmware order.
    pub points: [Option<Point>; 4],
    /// Direction for a circle.
    pub clockwise: Option<bool>,
}

impl Gesture {
    /// A straight path without intermediate geometry.
    pub const fn new(code: u8, kind: Kind, start: Point, end: Point) -> Self {
        Self {
            code,
            kind,
            score: None,
            start,
            end,
            points: [None; 4],
            clockwise: None,
        }
    }
}
