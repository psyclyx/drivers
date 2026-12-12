//! Unit-test helpers: BAR0 up to the Rx tails is a megabyte of `Cell`s,
//! more than a test thread's stack holds while it is built.

use hw::ArrayMmio;

/// An `ArrayMmio` covering BAR0 through `QRX_TAIL(1535)`.
pub(crate) type Bar = ArrayMmio<0x4_A600>;

/// Run `f` on a thread with a stack large enough to build a [`Bar`].
pub(crate) fn big<R: Send + 'static>(f: impl FnOnce() -> R + Send + 'static) -> R {
    std::thread::Builder::new()
        .stack_size(64 << 20)
        .spawn(f)
        .expect("test thread")
        .join()
        .expect("test thread panicked")
}
