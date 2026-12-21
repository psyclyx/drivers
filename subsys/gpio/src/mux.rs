//! Remappable logical signals driving one or more outputs. linux:
//! misc/sbb-mux/sbb-mux.c, sbb_signal_set_value, sbb_gpio_refresh_all.
//!
//! The caller supplies the pin list, signal identities and initial state.
//! Queue changes synchronously, then synchronize from a worker holding
//! exclusive access to the GPIOs. A failed or cancelled update is
//! retried by [`Mux::sync`] without replaying committed lines.
use crate::{Line, Output};
use hw::{Diag, Sleep};

/// Logical input selected by a physical output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Fixed logical level, translated through the line polarity.
    Constant(bool),
    /// Index of a signal in the caller's table.
    Signal(usize),
}
impl Source {
    /// Resolve a logical level. Out-of-range references have no value.
    pub const fn level(self, signals: &[bool]) -> Option<bool> {
        match self {
            Self::Constant(level) => Some(level),
            Self::Signal(i) if i < signals.len() => Some(signals[i]),
            Self::Signal(_) => None,
        }
    }
}
/// Independent selectors on N distinct output pins and S logical signals.
pub struct Mux<P, const N: usize, const S: usize> {
    routes: [(Line<P>, Source); N],
    signals: [bool; S],
    applied: [Option<bool>; N],
}
impl<P: Copy + Eq, const N: usize, const S: usize> Mux<P, N, S> {
    /// Check the mapping before driving any outputs.
    pub fn new(routes: [(Line<P>, Source); N], signals: [bool; S]) -> Option<Self> {
        for (i, (line, source)) in routes.iter().enumerate() {
            source.level(&signals)?;
            if routes[..i].iter().any(|(other, _)| other.pin == line.pin) {
                return None;
            }
        }
        Some(Self {
            routes,
            signals,
            applied: [None; N],
        })
    }
    /// Current value of a logical signal, including unassigned signals.
    pub fn signal(&self, index: usize) -> Option<bool> {
        self.signals.get(index).copied()
    }
    /// Change the value observed by every selector bound to this signal.
    /// A missing signal leaves all levels unchanged.
    pub fn set(&mut self, index: usize, value: bool) -> Option<()> {
        *self.signals.get_mut(index)? = value;
        Some(())
    }
    /// Inspect the output at an index in the supplied line array.
    pub fn route(&self, index: usize) -> Option<(Line<P>, Source)> {
        self.routes.get(index).copied()
    }
    /// Move a selector directly to its new signal without an intermediate pulse.
    pub fn select(&mut self, index: usize, new: Source) -> Option<()> {
        new.level(&self.signals)?;
        self.routes.get_mut(index)?.1 = new;
        Some(())
    }
    /// Invalidate cached levels after a GPIO power loss.
    pub fn refresh(&mut self) {
        self.applied.fill(None);
    }
    /// Whether any output needs programming.
    pub fn pending(&self) -> bool {
        self.routes
            .iter()
            .zip(self.applied)
            .any(|((_, src), value)| src.level(&self.signals) != value)
    }
    /// Apply changed outputs in the supplied order. Retry after a failed bus operation.
    pub async fn sync<B: ?Sized, H: Sleep + Diag + ?Sized, G: Output<B, Pin = P> + ?Sized>(
        &mut self,
        g: &mut G,
        b: &mut B,
        h: &H,
    ) -> Result<(), G::Error> {
        for ((line, src), slot) in self.routes.iter().zip(&mut self.applied) {
            // Construction and select validate the index and S is immutable.
            if let Some(level) = src.level(&self.signals)
                && Some(level) != *slot
            {
                *slot = None;
                line.drive(g, b, h, level).await?;
                *slot = Some(level);
            }
        }
        Ok(())
    }
}
