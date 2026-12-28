//! linux: drivers/firmware/qcom_scm.h and qcom_scm-smc.c.
//! TSENS uses the zero owner from __qcom_scm_tsens_reinit.
use crate::{
    Arg::{ReadWrite, Value},
    Command, Request,
};
use hw::BusAddr;
/// Service discovery.
pub const INFO_AVAILABLE: Command = Command(0x0200_0601);
/// Feature version.
pub const INFO_VERSION: Command = Command(0x0200_0603);
/// Remote state vote.
pub const SET_REMOTE_STATE: Command = Command(0x0200_010a);
/// QUSB2 level shifter.
pub const QUSB2_LEVEL: Command = Command(0x0200_011b);
/// Submit image metadata.
pub const PAS_INIT_IMAGE: Command = Command(0x0200_0201);
/// Set relocation area.
pub const PAS_MEM_SETUP: Command = Command(0x0200_0202);
/// Authenticate and release reset.
pub const PAS_AUTH_AND_RESET: Command = Command(0x0200_0205);
/// Shut down a peripheral.
pub const PAS_SHUTDOWN: Command = Command(0x0200_0206);
/// Query a peripheral.
pub const PAS_SUPPORTED: Command = Command(0x0200_0207);
/// Modem reset.
pub const PAS_MSS_RESET: Command = Command(0x0200_020a);
/// Read a protected word.
pub const IO_READ: Command = Command(0x0200_0501);
/// Write a protected word.
pub const IO_WRITE: Command = Command(0x0200_0502);
/// Reset the IO service.
pub const IO_RESET: Command = Command(0x0200_0503);
/// Deassert power hold.
pub const PWR_DEASSERT_PS_HOLD: Command = Command(0x0200_0902);
/// Synchronize translation.
pub const PWR_MMU_SYNC: Command = Command(0x0200_0908);
/// Restore secure device state.
pub const RESTORE_SEC_CFG: Command = Command(0x0200_0c02);
/// Secure page table size.
pub const PTBL_SIZE: Command = Command(0x0200_0c03);
/// Initialize secure page tables.
pub const PTBL_INIT: Command = Command(0x0200_0c04);
/// Protect a video region.
pub const VIDEO_PROTECT: Command = Command(0x0200_0c08);
/// Secure map list.
pub const IOMMU_MAP: Command = Command(0x0200_0c12);
/// Secure unmap list.
pub const IOMMU_UNMAP: Command = Command(0x0200_0c13);
/// Transfer VM grant.
pub const ASSIGN: Command = Command(0x0200_0c16);
/// Route a list of display streams to a protection domain.
pub const SD_CTRL: Command = Command(0x0200_0c18);
/// Route a context bank to the GPU command processor.
pub const CP_SMMU_APERTURE: Command = Command(0x0200_0c1b);
/// Enable shared memory bridge.
pub const BRIDGE_ENABLE: Command = Command(0x0200_0c1c);
/// Delete a shared memory bridge.
pub const BRIDGE_DELETE: Command = Command(0x0200_0c1d);
/// Create a shared memory bridge.
pub const BRIDGE_CREATE: Command = Command(0x0200_0c1e);
/// Prepare address translation.
pub const PREPARE_ATOS: Command = Command(0x0200_0c21);
/// Set an inline encryption context.
pub const ICE_CONFIG: Command = Command(0x0200_1005);
/// Remove an inline encryption context.
pub const ICE_CLEAR: Command = Command(0x0200_1006);
/// `QCOM_SCM_ES_DERIVE_RAW_SECRET`.
pub const ICE_DERIVE_RAW_SECRET: Command = Command(0x0200_1007);
/// Secure display register update.
pub const HDCP: Command = Command(0x0200_1101);
/// Set a hardware power limit.
pub const LMH_LIMIT: Command = Command(0x0200_1310);
/// Select the page table format.
pub const SMMU_FORMAT: Command = Command(0x0200_1501);
/// Notify the secure lookup table.
pub const SMMU_LUT: Command = Command(0x0200_1503);
/// Protect camera resources.
pub const CAMERA_PROTECT: Command = Command(0x0200_1806);
/// Protect camera PHY lanes.
pub const CAMERA_PHY: Command = Command(0x0200_1807);
/// Put a CPU into a class of the interrupt controller.
pub const GIC_CPU_CLASS: Command = Command(0x0200_1d02);
/// Reinitialize temperature controllers.
pub const TSENS_REINIT: Command = Command(0x0000_1e05);
/// OEM reboot.
pub const OEM_REBOOT: Command = Command(0x0300_0922);
/// Restore inline encryption contexts.
pub const ICE_RESTORE: Command = Command(0x3200_0506);
/// Legacy object call.
pub const INVOKE_LEGACY: Command = Command(0x3200_0600);
/// Send callback response.
pub const INVOKE_CALLBACK: Command = Command(0x3200_0601);
/// Object call.
pub const INVOKE: Command = Command(0x3200_0602);
/// linux: __qcom_scm_is_call_available.
pub const fn available(command: Command) -> Request {
    Request::new(INFO_AVAILABLE, [Value(command.id() as u64)])
}
/// Query feature revision.
pub const fn feature(id: u64) -> Request {
    Request::new(INFO_VERSION, [Value(id)])
}
/// Protect or release a CSI PHY lane mask.
pub const fn camera_phy(protect: bool, mask: u64) -> Request {
    Request::new(CAMERA_PHY, [Value(protect as u64), Value(mask)])
}
/// Put the CPU with this MPIDR into class 0 or 1 of the GIC, which decides
/// the shared interrupts it may take. `mpidr` is the low word, as in the
/// device tree. A fast call without a result.
/// linux: vendor qcom_scm_set_gic_cpuclass, gic_intr_routing.c.
pub const fn gic_cpu_class(mpidr: u32, class: u32) -> Request {
    Request::new(GIC_CPU_CLASS, [Value(mpidr as u64), Value(class as u64)])
        .with_mode(crate::Mode::Fast)
}
/// linux: vendor __qcom_scm_config_set_ice_key uses
/// qcom_scm_call_noretry. Keep the secure mapping live across any
/// interrupted-call continuations. The engine is selected by the caller.
pub const fn ice_config(
    index: u32,
    addr: BusAddr,
    len: u32,
    cipher: u32,
    unit: u32,
    engine: u32,
) -> Request {
    Request::new(
        ICE_CONFIG,
        [
            Value(index as u64),
            ReadWrite(addr),
            Value(len as u64),
            Value(cipher as u64),
            Value(unit as u64),
            Value(engine as u64),
        ],
    )
    .with_mode(crate::Mode::Once)
}
/// Release an ICE slot. linux: __qcom_scm_clear_ice_key also uses
/// qcom_scm_call_noretry.
pub const fn ice_clear(index: u32, engine: u32) -> Request {
    Request::new(ICE_CLEAR, [Value(index as u64), Value(engine as u64)])
        .with_mode(crate::Mode::Once)
}
/// Derive the software secret of a hardware-wrapped storage key, for
/// file names and metadata. Both buffers must stay mapped for firmware
/// until the call returns.
/// linux: vendor `qcom_scm_derive_sw_secret()`.
pub const fn ice_secret(
    key: BusAddr,
    key_bytes: u32,
    secret: BusAddr,
    secret_bytes: u32,
) -> Request {
    Request::new(
        ICE_DERIVE_RAW_SECRET,
        [
            ReadWrite(key),
            Value(key_bytes as u64),
            ReadWrite(secret),
            Value(secret_bytes as u64),
        ],
    )
    .with_mode(crate::Mode::Once)
}
/// Peripheral Authentication Service identifier.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pas(pub u32);
impl Pas {
    const fn id(self) -> crate::Arg {
        Value(self.0 as u64)
    }
    /// Ask whether firmware knows this peripheral.
    pub const fn supported(self) -> Request {
        Request::new(PAS_SUPPORTED, [self.id()])
    }
    /// Submit a buffer containing the complete metadata.
    pub const fn init(self, metadata: BusAddr) -> Request {
        Request::new(PAS_INIT_IMAGE, [self.id(), ReadWrite(metadata)])
    }
    /// Provide the image relocation window.
    pub const fn memory(self, addr: BusAddr, size: u64) -> Request {
        Request::new(PAS_MEM_SETUP, [self.id(), Value(addr.0), Value(size)])
    }
    /// Authenticate and release reset.
    pub const fn start(self) -> Request {
        Request::new(PAS_AUTH_AND_RESET, [self.id()])
    }
    /// Stop the peripheral.
    pub const fn shutdown(self) -> Request {
        Request::new(PAS_SHUTDOWN, [self.id()])
    }
}
