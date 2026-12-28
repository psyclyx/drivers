//! Port to the algorithms behind a vendor protocol.
use hw::Kind;

/// One algorithm of the platform processor, as Qualcomm's protocol 0x80
/// offers it: parameters to read and write and activities to start and
/// stop, all by number. A driver whose device the firmware owns takes this
/// port. The driver of the channel provides it, bound to the algorithm,
/// and bounds every wait. A failure other than [`Kind::Unsupported`] or
/// [`Kind::Invalid`] may mean that the request still ran.
///
/// Values are bytes in the order of the message. linux: vendor
/// include/linux/qcom_scmi_vendor.h, struct `qcom_scmi_vendor_ops`.
pub trait Firmware {
    /// Read a parameter. `request` goes out first. The reply has to fill
    /// `reply`.
    fn get(
        &mut self,
        param: u32,
        request: &[u8],
        reply: &mut [u8],
    ) -> impl Future<Output = Result<(), Kind>>;
    /// Write a parameter.
    fn set(&mut self, param: u32, value: &[u8]) -> impl Future<Output = Result<(), Kind>>;
    /// Start an activity.
    fn start(&mut self, activity: u32, value: &[u8]) -> impl Future<Output = Result<(), Kind>>;
    /// Stop an activity.
    fn stop(&mut self, activity: u32, value: &[u8]) -> impl Future<Output = Result<(), Kind>>;
}
