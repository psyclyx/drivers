//! Protection domain service registry, version one.
//!
//! [`locator`] covers database queries and service advertisements.
//! [`notify`] covers per-instance subscriptions and restarts. Both
//! encode uncounted top-level QMI strings and reject embedded NULs.
//!
//! linux: drivers/soc/qcom/service-{locator,notifier}-private.h,
//! include/soc/qcom/service-{locator,notifier}.h and qmi_encdec.c.
use crate::{ServiceError, ServiceResult};
pub mod locator;
pub mod notify;
/// Maximum domain or service name length in bytes.
pub const NAME: usize = 64;
/// Service major version for locator and notifier.
pub const VERSION: u8 = 1;
/// Check an uncounted service path or name.
pub fn name(bytes: &[u8], tag: u8) -> ServiceResult<&[u8]> {
    if bytes.is_empty() || bytes.len() > NAME || bytes.contains(&0) {
        return Err(ServiceError::Value(tag));
    }
    Ok(bytes)
}
