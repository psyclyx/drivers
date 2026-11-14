//! Bounded polling with a timeout.
//!
//! [`wait_for`] is the one waiting primitive: every bounded wait in every
//! driver is a `wait_for` with a probe closure. [`wait_field`] and
//! [`wait_bit`] are the probe every driver writes most often, "read this
//! register until that field reads this value", with the all-ones rule the
//! Linux drivers apply to a device that has left the bus.

use core::time::Duration;

use crate::bits::{Bits, Field, Register};
use crate::error::Timeout;
use crate::hal::Hal;
use crate::mmio::{Access, Mmio, Reg};

/// Poll `probe` until it returns `Some`, sleeping `interval` between
/// attempts, for at most `timeout`.
///
/// `probe` is called once before the first sleep and once more after the
/// deadline passes, so a condition that becomes true at the last moment is
/// still observed. `timeout` and `interval` of zero are allowed.
///
/// The deadline is measured on [`Hal::now`], never on the number of sleeps,
/// so a caller whose sleep is imprecise still gets the requested bound.
pub async fn wait_for<H: Hal + ?Sized, T>(
    hal: &H,
    timeout: Duration,
    interval: Duration,
    mut probe: impl FnMut() -> Option<T>,
) -> Result<T, Timeout> {
    let deadline = hal.now() + timeout;
    loop {
        if let Some(v) = probe() {
            return Ok(v);
        }
        if hal.now() >= deadline {
            return probe().ok_or(Timeout { after: timeout });
        }
        hal.sleep(interval).await;
    }
}

/// Why [`wait_field`] gave up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WaitError {
    /// The bound elapsed with the field never reading the wanted value.
    Timeout(Timeout),
    /// The register read as all ones: the device is no longer answering on
    /// the bus (Linux `xhci_handshake` returns `-ENODEV`, `nvme_wait_ready`
    /// checks `csts == ~0`). Reported at once, not after the timeout.
    Gone,
}

impl core::fmt::Display for WaitError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Timeout(t) => write!(f, "{t}"),
            Self::Gone => f.write_str("device not responding (register reads all ones)"),
        }
    }
}

impl core::error::Error for WaitError {}

/// Poll `reg` on `mmio` every `interval` until `field` reads `want`, for
/// at most `timeout`. Returns the register value that satisfied the wait.
///
/// A read of all ones is reported as [`WaitError::Gone`] immediately: every
/// register a driver polls this way (a status or control register) has
/// reserved bits that read as zero on a live device, so all ones can only
/// mean the device is gone. Linux `xhci_handshake()` / `nvme_wait_ready()`.
pub async fn wait_field<H: Hal + ?Sized, M: Mmio, T: Access + Register>(
    hal: &H,
    mmio: &M,
    reg: Reg<T>,
    field: Field<T::Raw>,
    want: T::Raw,
    timeout: Duration,
    interval: Duration,
) -> Result<T, WaitError> {
    match wait_for(hal, timeout, interval, || {
        let v: T = mmio.read(reg);
        if v.is_all_ones() {
            return Some(Err(WaitError::Gone));
        }
        (v.raw().get(field) == want).then_some(Ok(v))
    })
    .await
    {
        Ok(r) => r,
        Err(t) => Err(WaitError::Timeout(t)),
    }
}

/// [`wait_field`] for a single-bit field: wait until it is set (`want ==
/// true`) or clear.
#[inline]
pub async fn wait_bit<H: Hal + ?Sized, M: Mmio, T: Access + Register>(
    hal: &H,
    mmio: &M,
    reg: Reg<T>,
    bit: Field<T::Raw>,
    want: bool,
    timeout: Duration,
    interval: Duration,
) -> Result<T, WaitError> {
    let want = if want {
        T::Raw::low_mask(1)
    } else {
        T::Raw::ZERO
    };
    wait_field(hal, mmio, reg, bit, want, timeout, interval).await
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::array_mmio::ArrayMmio;
    use crate::dma::HostDma;
    use crate::hal::{NopHal, block_on};
    use std::vec::Vec;

    crate::bitfield! {
        struct Sts(u32) {
            RDY: [0],
            SHST: [2..4],
        }
    }
    const STS: Reg<Sts> = Reg::new(4);

    type H = NopHal<ArrayMmio<4>, HostDma<Vec<u8>>>;

    /// A clock that advances by exactly the requested sleep (`NopHal`'s is
    /// stuck at zero, so a non-zero bound would never elapse against it).
    struct TickHal(core::cell::Cell<u64>);
    impl Hal for TickHal {
        type Mmio = ArrayMmio<4>;
        type Dma = HostDma<Vec<u8>>;
        fn now(&self) -> crate::Instant {
            crate::Instant::from_nanos(self.0.get())
        }
        fn sleep(&self, d: Duration) -> impl core::future::Future<Output = ()> + '_ {
            self.0.set(self.0.get() + d.as_nanos() as u64);
            core::future::ready(())
        }
        fn fence(&self, _: crate::Fence) {}
    }

    #[test]
    fn field_already_there_returns_the_register() {
        let hal = H::new();
        let m = ArrayMmio::<4>::new();
        m.set_word(4, 0b1001);
        let v = block_on(
            wait_bit(
                &hal,
                &m,
                STS,
                Sts::RDY,
                true,
                Duration::ZERO,
                Duration::ZERO,
            ),
            || {},
        )
        .unwrap();
        assert_eq!(v, Sts(0b1001));
        let v = block_on(
            wait_field(&hal, &m, STS, Sts::SHST, 2, Duration::ZERO, Duration::ZERO),
            || {},
        )
        .unwrap();
        assert_eq!(v.get(Sts::SHST), 2);
    }

    #[test]
    fn never_there_times_out_with_the_bound() {
        let hal = TickHal(core::cell::Cell::new(0));
        let m = ArrayMmio::<4>::new();
        let r = block_on(
            wait_bit(
                &hal,
                &m,
                STS,
                Sts::RDY,
                true,
                Duration::from_millis(7),
                Duration::from_millis(1),
            ),
            || {},
        );
        assert_eq!(
            r,
            Err(WaitError::Timeout(Timeout {
                after: Duration::from_millis(7)
            }))
        );
        assert_eq!(hal.now(), crate::Instant::from_nanos(7_000_000));
        let hal = H::new();
        // Waiting for clear on a zero register is immediate.
        assert!(
            block_on(
                wait_bit(
                    &hal,
                    &m,
                    STS,
                    Sts::RDY,
                    false,
                    Duration::ZERO,
                    Duration::ZERO
                ),
                || {}
            )
            .is_ok()
        );
    }

    #[test]
    fn all_ones_is_gone_not_timeout() {
        let hal = H::new();
        let m = ArrayMmio::<4>::new();
        m.set_word(4, u32::MAX);
        let r = block_on(
            wait_bit(
                &hal,
                &m,
                STS,
                Sts::RDY,
                true,
                Duration::from_secs(1),
                Duration::ZERO,
            ),
            || {},
        );
        assert_eq!(r, Err(WaitError::Gone));
        // Raw registers work the same way.
        let r = block_on(
            wait_bit(
                &hal,
                &m,
                Reg::<u32>::new(4),
                Field::bit(5),
                true,
                Duration::ZERO,
                Duration::ZERO,
            ),
            || {},
        );
        assert_eq!(r, Err(WaitError::Gone));
        assert!(std::format!("{}", WaitError::Gone).contains("all ones"));
    }
}
