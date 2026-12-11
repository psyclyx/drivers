//! Compile-time checks for tests.

/// Fails to compile unless `T` is `Send`.
///
/// A driver's tests call it on its main control futures, instantiated over
/// [`NopHal`](crate::NopHal), [`ArrayMmio`](crate::ArrayMmio) and
/// [`HostDma`](crate::dma::HostDma), so "driver types are `Send` iff the
/// caller's are" is checked rather than claimed:
///
/// ```
/// use hw::testing::assert_send;
///
/// async fn bring_up() {}
/// let fut = bring_up();
/// assert_send(&fut);
/// ```
#[inline(always)]
pub const fn assert_send<T: Send + ?Sized>(_: &T) {}

/// Fails to compile unless `T` is `Sync`.
#[inline(always)]
pub const fn assert_sync<T: Sync + ?Sized>(_: &T) {}
