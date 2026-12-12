//! Unit-test scaffolding: an `ArrayMmio` large enough to hold BAR0 up to
//! the Tx doorbells, on a thread whose stack holds it.

use hw::ArrayMmio;

/// BAR0 up to `QTX_COMM_DBELL(3)` (the doorbells sit near 2.75 MiB).
pub(crate) type Bar = ArrayMmio<{ 0x002C_0000 / 4 + 4 }>;

/// Run `f` over a zeroed BAR on a thread with a 64 MiB stack.
pub(crate) fn with_bar(f: impl FnOnce(&Bar) + Send + 'static) {
    std::thread::Builder::new()
        .stack_size(64 << 20)
        .spawn(move || f(&Bar::new()))
        .unwrap()
        .join()
        .unwrap();
}
