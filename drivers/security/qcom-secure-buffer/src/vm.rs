//! linux: include/soc/qcom/secure_buffer.h and msm_secure_get_vmid_perms.
use crate::Config;
use scm::memory::{
    CP_BITSTREAM, CP_NON_PIXEL, CP_PIXEL, Grant, HLOS, MSS_MSA, READ, RW, RWX, WLAN, WLAN_CE,
};
/// Named firmware VM identifiers. The policy for a specific physical
/// allocation is chosen by the trusted caller.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Vm {
    /// Secure world.
    Tz = 0x01,
    /// Host operating system.
    Host = HLOS,
    /// Secure touch.
    Touch = 0x08,
    /// Protected video bitstream.
    Bitstream = CP_BITSTREAM,
    /// Protected video pixels.
    Pixel = CP_PIXEL,
    /// Protected non-pixel buffers.
    NonPixel = CP_NON_PIXEL,
    /// Secure camera.
    Camera = 0x0d,
    /// Reclaimable host memory.
    HostFree = 0x0e,
    /// Modem subsystem.
    Modem = MSS_MSA,
    /// Non-MSA modem subsystem.
    ModemNonMsa = 0x10,
    /// Protected display.
    Display = scm::memory::CP_SEC_DISPLAY,
    /// Protected application.
    Application = 0x12,
    /// Low-power audio subsystem.
    Lpass = 0x16,
    /// Wireless subsystem.
    Wlan = WLAN,
    /// Wireless copy engine.
    WlanCe = WLAN_CE,
    /// Secure processing subsystem.
    Spss = 0x1a,
    /// Protected camera preview.
    CameraPreview = scm::memory::CP_CAMERA_PREVIEW,
    /// Compute DSP.
    ComputeDsp = 0x1e,
    /// Shared secure processor buffers.
    SpssShared = 0x22,
    /// Secure processor and host sharing.
    SpssHost = 0x24,
    /// Audio DSP heap.
    AdspHeap = 0x25,
    /// Protected compute DSP.
    Cdsp = 0x2a,
    /// Navigation subsystem.
    Navigation = scm::memory::NAV,
    /// Trusted virtual machine.
    Trusted = 0x2d,
    /// Virtual machine of the phone maker.
    Oem = 0x31,
    /// SoC control processor.
    Soccp = 0x3c,
}
impl Config {
    /// Linux permission profile for an authorized destination. Platforms
    /// may supply a different [`Grant`] for explicit service requirements.
    pub const fn grant(self, vm: Vm) -> Grant {
        let permissions = match vm {
            Vm::Display => READ,
            Vm::CameraPreview if self.preview_read_only => READ,
            Vm::Cdsp => RWX,
            _ => RW,
        };
        Grant {
            vmid: vm as u8,
            permissions,
        }
    }
}
