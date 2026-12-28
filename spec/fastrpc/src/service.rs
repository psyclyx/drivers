//! Static process-group and DSP utilities protocol.
//!
//! linux: fastrpc_init_attach_process, fastrpc_init_create_dynamic_process,
//! fastrpc_init_create_static_process, fastrpc_mem_map_to_dsp,
//! fastrpc_mmap_on_dsp and fastrpc_get_info_from_dsp. All layouts here
//! describe 64-bit hosts. No kernel pointers enter the encoded payload.
use crate::{Error, Page, Protocol, Result, Scalars};
/// Reserved object for process creation, release and memory mapping.
pub const PROCESS: u32 = 1;
/// Reserved object for DSP capability and CPU information.
pub const UTILITIES: u32 = 2;
/// Listener object.
pub const LISTENER: u32 = 3;
/// Maximum dynamic process image accepted by the Linux clients.
pub const IMAGE_LIMIT: u32 = 2 * 1024 * 1024;
/// Number of DSP attribute slots including reserved attribute zero.
pub const ATTRIBUTES: u16 = 256;
hw::flags! {
    /// Process attributes interpreted by the DSP.
    pub struct Attributes(u32) {
        /// Debug process.
        DEBUG = 0, "FASTRPC_MODE_DEBUG";
        /// Process tracing.
        TRACE = 1, "FASTRPC_MODE_PTRACE";
        /// Argument checksums.
        CRC = 2, "FASTRPC_MODE_CRC";
        /// Unsigned user process.
        UNSIGNED = 3, "FASTRPC_MODE_UNSIGNED_MODULE";
        /// Adaptive quality of service.
        ADAPTIVE_QOS = 4, "FASTRPC_MODE_ADAPTIVE_QOS";
        /// System process.
        SYSTEM = 5, "FASTRPC_MODE_SYSTEM_PROCESS";
        /// Privileged process.
        PRIVILEGED = 6, "FASTRPC_MODE_PRIVILEGED";
        /// Unsigned process of a trusted caller, for [`Protocol::Modern`].
        SYSTEM_UNSIGNED = 17, "FASTRPC_MODE_SYSTEM_UNSIGNED_PD";
    }
}

impl Attributes {
    /// Check all wire bits. The host must also authorize every requested attribute.
    pub const fn valid(self) -> bool {
        self.0 & !0x2_007f == 0
    }
    /// As [`valid`](Self::valid), for one wire profile.
    pub const fn supported(self, protocol: Protocol) -> bool {
        self.valid()
            && (matches!(protocol, Protocol::Modern) || !self.contains(Self::SYSTEM_UNSIGNED))
    }
}
/// Process image limit of [`Protocol::Modern`]. linux: `INIT_FILELEN_MAX`
pub const MODERN_IMAGE_LIMIT: u32 = 5 * 1024 * 1024;
const MIB: u32 = 1024 * 1024;
/// Linux allocation size for the initial user process heap.
pub fn initial_bytes(protocol: Protocol, image_bytes: u32, attrs: Attributes) -> Result<u32> {
    let limit = match protocol {
        Protocol::Modern => MODERN_IMAGE_LIMIT,
        _ => IMAGE_LIMIT,
    };
    if image_bytes > limit || !attrs.supported(protocol) {
        return Err(Error::Field);
    }
    let base = match protocol {
        Protocol::Mainline => 2,
        Protocol::Modern => 5,
        Protocol::Downstream if attrs.contains(Attributes::UNSIGNED) => 5,
        Protocol::Downstream => 3,
    };
    Ok((image_bytes * 4).max(base * MIB).next_multiple_of(MIB))
}
/// Descriptor mapping mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Mode {
    /// Stable DSP virtual mapping.
    Static = 0,
    /// Mapping managed using the file descriptor.
    Descriptor = 2,
    /// Delayed mapping by the DSP client.
    Deferred = 3,
}

/// Legacy mapping type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Pages {
    /// Conventional shared pages.
    Shared = 0,
    /// Heap protected by the remote processor.
    Heap = 4,
    /// Remote heap with VM ownership managed by the host.
    RemoteHeap = 8,
    /// Additional pages for a remote allocation.
    Add = 0x1000,
    /// Additional pages with last-level cache.
    Cached = 0x3000,
    /// Persistent metadata pages.
    Persistent = 0x4000,
}

/// Mapping protocol. `Legacy` uses a page count and methods two and
/// three. `Compat` uses a byte count and methods four and five.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mapping {
    /// Ordinary page mapping by count.
    Legacy(Pages),
    /// Page mapping by descriptor bytes.
    Compat(Pages),
    /// Descriptor-backed map and unmap.
    Memory {
        /// File descriptor known within this process.
        fd: i32,
        /// Byte offset within the file.
        offset: u32,
        /// Mapping behavior.
        mode: Mode,
    },
}
impl Mapping {
    /// A map operation and its corresponding unmap.
    pub const fn methods(self) -> (u8, u8) {
        match self {
            Self::Legacy(_) => (2, 3),
            Self::Compat(_) => (4, 5),
            Self::Memory { .. } => (10, 11),
        }
    }
}
/// Dynamic process parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Create {
    /// Name bytes including its final NUL.
    pub name: u32,
    /// Process file bytes.
    pub image: u32,
    /// Dedicated initial memory.
    pub heap: Page,
    /// Authorized process flags.
    pub attributes: Attributes,
    /// Signature bytes in the process file.
    pub signature: u32,
}

/// Host service operation. A new image and name are supplied by the
/// transport for their corresponding [`Input`] placeholders.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request {
    /// Attach this client to an existing protection domain.
    Attach,
    /// Release its process.
    Release,
    /// Create a dynamic process.
    Create(Create),
    /// Start a static process. Only the first start supplies its persistent heap.
    Static {
        /// Number of name bytes as supplied.
        name: u32,
        /// Shared remote heap for first initialization.
        heap: Option<Page>,
    },
    /// Map pages into this DSP process.
    Map {
        /// Mapping protocol and flags.
        mapping: Mapping,
        /// Requested alias, zero when assigned by the remote.
        alias: u64,
        /// Dedicated memory.
        pages: Page,
    },
    /// Retire a previous mapping.
    Unmap {
        /// Original mapping protocol.
        mapping: Mapping,
        /// DSP-supplied address or descriptor token.
        alias: u64,
        /// Original length in bytes.
        bytes: u64,
    },
    /// Release a protected heap. Returns a single status byte.
    ReleaseHeap,
    /// Read DSP capabilities, starting at attribute one.
    Capabilities(u16),
    /// Advertise CPU information to DSP utilities.
    CpuInfo(u64),
}
/// One input to a service method.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Input<'a> {
    /// Packed little-endian value bytes.
    Bytes(&'a [u8]),
    /// Name of the given exact length.
    Name(u32),
    /// Process image of the given exact length.
    Image(u32),
}
/// Prepared service call with storage for the first input and page descriptor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Call {
    request: Request,
    handle: u32,
    client: u32,
    scalars: Scalars,
    first: [u8; 32],
    len: u8,
    page: [u8; 16],
    output: usize,
}
fn words(dst: &mut [u8; 32], values: &[u32]) {
    for (out, v) in dst.as_chunks_mut::<4>().0.iter_mut().zip(values) {
        out.copy_from_slice(&v.to_le_bytes());
    }
}
impl Call {
    /// Construct one validated service call for a nonzero process identity.
    pub fn new(protocol: Protocol, client: u32, request: Request) -> Result<Self> {
        if client == 0 {
            return Err(Error::Field);
        }
        let mut first = [0; 32];
        let mut page = [0; 16];
        let utilities = matches!(request, Request::Capabilities(_) | Request::CpuInfo(_));
        let handle = if utilities { UTILITIES } else { PROCESS };
        let (method, count, len, output) = match request {
            // Gone from the method list.
            Request::ReleaseHeap if protocol == Protocol::Modern => return Err(Error::Service),
            Request::Attach | Request::Release | Request::ReleaseHeap => {
                words(&mut first, &[client]);
                if request == Request::ReleaseHeap {
                    (9, 1, 4, 1)
                } else {
                    (u8::from(request == Request::Release), 1, 4, 0)
                }
            }
            Request::Create(create) => {
                let need = initial_bytes(protocol, create.image, create.attributes)?;
                if create.name == 0
                    || create.signature > create.image
                    || create.heap.size() < u64::from(need)
                {
                    return Err(Error::Length);
                }
                words(
                    &mut first,
                    &[
                        client,
                        create.name,
                        create.image,
                        1,
                        create.attributes.0,
                        create.signature,
                    ],
                );
                page = create.heap.bytes();
                match (create.attributes.is_empty(), protocol) {
                    (true, _) => (6, 4, 24, 0),
                    (false, Protocol::Downstream) => (7, 6, 24, 0),
                    (false, Protocol::Mainline | Protocol::Modern) => (7, 4, 24, 0),
                }
            }
            Request::Static { name, heap } => {
                if name == 0 {
                    return Err(Error::Length);
                }
                words(&mut first, &[client, name, u32::from(heap.is_some())]);
                if let Some(p) = heap {
                    page = p.bytes();
                }
                (8, 3, 12, 0)
            }
            Request::Map {
                mapping,
                alias,
                pages,
            } => {
                page = pages.bytes();
                let method = mapping.methods().0;
                match mapping {
                    Mapping::Legacy(flags) | Mapping::Compat(flags) => {
                        words(&mut first, &[client, flags as u32]);
                        first[8..16].copy_from_slice(&alias.to_le_bytes());
                        first[16] = if method == 2 { 1 } else { 16 };
                        (method, 2, 24, 8)
                    }
                    Mapping::Memory { fd, offset, mode } => {
                        if fd < 0 || offset > i32::MAX as u32 {
                            return Err(Error::Field);
                        }
                        words(
                            &mut first,
                            &[client, fd.cast_unsigned(), offset, mode as u32],
                        );
                        first[16..24].copy_from_slice(&alias.to_le_bytes());
                        first[24] = 16;
                        (method, 3, 32, 8)
                    }
                }
            }
            Request::Unmap {
                mapping,
                alias,
                bytes,
            } => {
                if bytes == 0 {
                    return Err(Error::Length);
                }
                let fd = match mapping {
                    Mapping::Memory { fd, .. } => u32::try_from(fd).map_err(|_| Error::Field)?,
                    _ => 0,
                };
                words(&mut first, &[client, fd]);
                first[8..16].copy_from_slice(&alias.to_le_bytes());
                first[16..24].copy_from_slice(&bytes.to_le_bytes());
                (mapping.methods().1, 1, 24, 0)
            }
            Request::Capabilities(n) => {
                if n == 0 || n >= ATTRIBUTES {
                    return Err(Error::Length);
                }
                words(&mut first, &[u32::from(n)]);
                (0, 1, 4, usize::from(n) * 4)
            }
            Request::CpuInfo(value) => {
                first[..8].copy_from_slice(&value.to_le_bytes());
                (1, 1, 8, 0)
            }
        };
        let scalars = Scalars::new(0, method, count, u8::from(output != 0), 0, 0)?;
        let sender = if protocol != Protocol::Mainline && request == Request::Release {
            client
        } else {
            0
        };
        Ok(Self {
            request,
            handle,
            client: sender,
            scalars,
            first,
            len,
            page,
            output,
        })
    }
    /// Static object handle.
    pub const fn handle(&self) -> u32 {
        self.handle
    }
    /// Sender ID for the outer invocation.
    pub const fn client(&self) -> u32 {
        self.client
    }
    /// Method and ordered argument counts.
    pub const fn scalars(&self) -> Scalars {
        self.scalars
    }
    /// Input record by index, in call order.
    pub fn input(&self, index: usize) -> Option<Input<'_>> {
        if index >= self.scalars.get(Scalars::INPUTS) as usize {
            return None;
        }
        if index == 0 {
            return Some(Input::Bytes(&self.first[..usize::from(self.len)]));
        }
        let input = match (self.request, index) {
            (Request::Create(c), 1) => Input::Name(c.name),
            (Request::Create(c), 2) => Input::Image(c.image),
            (Request::Static { name, .. }, 1) => Input::Name(name),
            (Request::Create(_), 3) | (Request::Static { .. }, 2) | (Request::Map { .. }, 1) => {
                Input::Bytes(&self.page)
            }
            (Request::Create(_), 4) => Input::Bytes(&self.first[16..20]),
            (Request::Create(_), 5) => Input::Bytes(&self.first[20..24]),
            (Request::Map { .. }, 2) => Input::Bytes(&[]),
            _ => return None,
        };
        Some(input)
    }
    /// Size of the single output buffer, or zero when absent.
    pub const fn output_bytes(&self) -> usize {
        self.output
    }
}
