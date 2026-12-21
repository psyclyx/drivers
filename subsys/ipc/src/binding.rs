//! Transport boot identity for stateful IPC clients.

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
enum State {
    #[default]
    Unbound,
    Legacy,
    Generation(u64),
}

/// Guard a client against reusing state from an earlier transport boot.
///
/// The first [bind](Self::bind) records both generation support and
/// the observed generation. Once bound, a change in either requires
/// explicit recovery. For a transport without generation support the
/// caller must signal every restart. Keep one guard per transport.
/// Service withdrawal **within** a boot, replacement controllers and
/// endpoint identity are separate concerns for the protocol driver.
#[derive(Debug, Default, Eq, PartialEq)]
pub struct Binding(State);

impl Binding {
    /// No endpoint has been seen.
    pub const fn new() -> Self {
        Self(State::Unbound)
    }
    /// Includes endpoints without generation support.
    pub const fn bound(&self) -> bool {
        !matches!(self.0, State::Unbound)
    }
    /// Boot generation, when bound to a reporting endpoint.
    pub const fn generation(&self) -> Option<u64> {
        match self.0 {
            State::Generation(n) => Some(n),
            State::Unbound | State::Legacy => None,
        }
    }
    /// Whether an endpoint from this boot can be used.
    pub const fn accepts(&self, generation: Option<u64>) -> bool {
        match (self.0, generation) {
            (State::Unbound, _) | (State::Legacy, None) => true,
            (State::Generation(old), Some(current)) => old == current,
            _ => false,
        }
    }
    /// Bind on first use. A mismatch leaves the previous binding intact.
    pub fn bind(&mut self, generation: Option<u64>) -> bool {
        if !self.accepts(generation) {
            return false;
        }
        self.0 = match generation {
            Some(value) => State::Generation(value),
            None => State::Legacy,
        };
        true
    }
    /// Allow a new endpoint after the client has invalidated old state.
    pub fn reset(&mut self) {
        self.0 = State::Unbound;
    }
}

#[cfg(kani)]
#[kani::proof]
fn generation_cannot_be_replaced_before_reset() {
    let mut binding = Binding::new();
    let old: Option<u64> = kani::any();
    let next: Option<u64> = kani::any();
    assert!(binding.bind(old));
    assert_eq!(binding.bind(next), old == next);
    assert!(binding.bound());
    assert_eq!(binding.generation(), old);
    binding.reset();
    assert!(!binding.bound());
    assert!(binding.bind(next));
    assert_eq!(binding.generation(), next);
}
