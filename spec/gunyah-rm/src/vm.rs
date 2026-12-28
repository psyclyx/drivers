//! Start, stop and look up machines.
use crate::{Vmid, Writer, half, word};

/// `VM_ALLOCATE`. The reply is a machine number, or empty.
pub const ALLOCATE: u32 = 0x5600_0001;
/// `VM_DEALLOCATE`.
pub const DEALLOCATE: u32 = 0x5600_0002;
/// `VM_START`.
pub const START: u32 = 0x5600_0004;
/// `VM_STOP`.
pub const STOP: u32 = 0x5600_0005;
/// `VM_RESET`.
pub const RESET: u32 = 0x5600_0006;
/// `VM_CONFIG_IMAGE`.
pub const CONFIG_IMAGE: u32 = 0x5600_0009;
/// `VM_AUTH_IMAGE`.
pub const AUTH_IMAGE: u32 = 0x5600_000a;
/// `VM_INIT`.
pub const INIT: u32 = 0x5600_000b;
/// `VM_GET_STATE`.
pub const GET_STATE: u32 = 0x5600_0017;
/// `VM_GET_HYP_RESOURCES`.
pub const GET_RESOURCES: u32 = 0x5600_0020;
/// `VM_GET_VMID`, of the caller.
pub const GET_VMID: u32 = 0x5600_0024;
/// `VM_SET_STATUS`, of the caller.
pub const SET_STATUS: u32 = 0x5600_0080;

/// The request with nothing but a machine, zero for the caller.
pub fn only(w: &mut Writer<'_>, vmid: Vmid) {
    w.half(vmid).half(0);
}
/// How the image of a machine is checked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Check {
    /// Not at all.
    None,
    /// By the secure world, as a peripheral image.
    Peripheral,
    /// As a protected Android machine.
    Android,
}
/// Where the image is in a lent parcel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Image {
    /// How it is checked.
    pub check: Check,
    /// The memory of the machine.
    pub parcel: u32,
    /// Offset and bytes of the image.
    pub image: (u64, u64),
    /// Offset and bytes of the device tree.
    pub tree: (u64, u64),
}
/// The request of [`CONFIG_IMAGE`].
pub fn config_image(w: &mut Writer<'_>, vmid: Vmid, i: &Image) {
    w.half(vmid).half(i.check as u16).word(i.parcel);
    w.long(i.image.0)
        .long(i.image.1)
        .long(i.tree.0)
        .long(i.tree.1);
}
/// The request of [`AUTH_IMAGE`] for a peripheral image with this id.
pub fn auth_image(w: &mut Writer<'_>, vmid: Vmid, peripheral: u32) {
    // Parameter type 0, GH_VM_AUTH_PARAM_PAS_ID.
    w.half(vmid).half(1).word(0).word(peripheral);
}
/// Why a machine stops.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum StopReason {
    /// Turn off.
    Shutdown,
    /// Start again.
    Restart,
    /// It has crashed.
    Crash,
    /// End it now.
    Force,
}
/// The request of [`STOP`]. `force` does not ask the machine.
pub fn stop(w: &mut Writer<'_>, vmid: Vmid, why: StopReason, force: bool) {
    w.half(vmid).bytes(&[u8::from(force), 0]).word(why as u32);
}
/// State of a machine for the resource manager. linux:
/// `GH_RM_VM_STATUS_*`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stage {
    /// None.
    None,
    /// Has a configuration.
    Init,
    /// Can start.
    Ready,
    /// Runs.
    Running,
    /// Paused.
    Paused,
    /// The image is loaded.
    Load,
    /// The image is checked.
    Auth,
    /// The configuration is bad.
    InitFailed,
    /// Ended.
    Exited,
    /// Gives its resources back.
    Resetting,
    /// Has no resources any more.
    Reset,
    /// Did not give its resources back.
    ResetFailed,
    /// Another value.
    Unknown(u8),
}
impl Stage {
    /// Decode it.
    pub const fn from_raw(v: u8) -> Self {
        match v {
            0 => Self::None,
            1 => Self::Init,
            2 => Self::Ready,
            3 => Self::Running,
            4 => Self::Paused,
            5 => Self::Load,
            6 => Self::Auth,
            8 => Self::InitFailed,
            9 => Self::Exited,
            10 => Self::Resetting,
            11 => Self::Reset,
            12 => Self::ResetFailed,
            v => Self::Unknown(v),
        }
    }
}
/// State of a machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// For the resource manager.
    pub stage: Stage,
    /// How far its kernel is, 0 nothing to 4 running.
    pub system: u8,
    /// Whatever its programs set.
    pub application: u16,
}
impl Status {
    /// Decode a reply to [`GET_STATE`].
    pub fn parse(b: &[u8]) -> Option<Self> {
        let b: [u8; 4] = b.try_into().ok()?;
        Some(Self {
            stage: Stage::from_raw(b[0]),
            system: b[1],
            application: u16::from_le_bytes([b[2], b[3]]),
        })
    }
}
/// What a hypervisor object is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResourceKind {
    /// The side of a doorbell that rings.
    BellSend,
    /// The side that hears it.
    BellReceive,
    /// The side of a message queue that sends.
    QueueSend,
    /// The side that receives.
    QueueReceive,
    /// A virtual CPU.
    Cpu,
    /// A group of virtual CPUs for power management.
    PowerGroup,
    /// A virtio device.
    Virtio,
    /// A watchdog.
    Watchdog,
    /// Memory of the resource manager.
    Heap,
    /// Another value.
    Unknown(u8),
}
/// A hypervisor object between two machines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Resource {
    /// What it is.
    pub kind: ResourceKind,
    /// The other machine.
    pub partner: Vmid,
    /// Handle of the resource manager.
    pub handle: u32,
    /// Name that both machines agree on.
    pub label: u32,
    /// The number for hypervisor calls.
    pub capability: u64,
    /// Its interrupt, as a GIC number.
    pub virq: Option<u32>,
    /// Address and bytes, for a virtio device.
    pub memory: (u64, u64),
}
/// Entries of a reply to [`GET_RESOURCES`].
#[derive(Clone, Copy, Debug)]
pub struct Resources<'a>(&'a [[u8; 44]]);
impl<'a> Resources<'a> {
    /// Decode a reply. `None` if its length does not match its count.
    pub fn parse(reply: &'a [u8]) -> Option<Self> {
        let (n, rest) = reply.split_first_chunk::<4>()?;
        let (list, tail) = rest.as_chunks::<44>();
        let n = usize::try_from(u32::from_le_bytes(*n)).ok()?;
        (tail.is_empty() && list.len() == n).then_some(Self(list))
    }
    /// All objects.
    pub fn iter(&self) -> impl Iterator<Item = Resource> + use<'a> {
        self.0.iter().map(|e| {
            let w = |i: usize| word(e, i).unwrap_or(0);
            let long = |i: usize| u64::from(w(i)) | u64::from(w(i + 4)) << 32;
            let (irq, virq) = (w(20), w(24));
            Resource {
                kind: match e[0] {
                    0 => ResourceKind::BellSend,
                    1 => ResourceKind::BellReceive,
                    2 => ResourceKind::QueueSend,
                    3 => ResourceKind::QueueReceive,
                    4 => ResourceKind::Cpu,
                    5 => ResourceKind::PowerGroup,
                    6 => ResourceKind::Virtio,
                    8 => ResourceKind::Watchdog,
                    11 => ResourceKind::Heap,
                    v => ResourceKind::Unknown(v),
                },
                partner: half(e, 2).unwrap_or(0),
                handle: w(4),
                label: w(8),
                capability: long(12),
                // linux: gh_rm_get_irq().
                virq: (virq != u32::MAX && (irq != 0 || virq != 0)).then_some(virq),
                memory: (long(28), long(36)),
            }
        })
    }
}
