//! Host-authorized sessions and requests.
//!
//! linux: fastrpc_internal_invoke, fastrpc_init_process,
//! fastrpc_internal_mem_map, fastrpc_internal_mmap.
use crate::{
    Attributes, Domain, Error, Invalid, Mapping, Protocol, Result, Space, Unsupported,
    error::{ARG, AUTHORITY, BUSY, FD, MEMORY, SESSION, STATE, command},
    job::Work,
    memory::{Lease, Region},
};
use fastrpc::{
    Scalars,
    service::{self, Call, Request},
};
use hw::DmaBuffer;
/// Authority supplied by the trusted host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Access {
    /// Permit root and sensor domain attachment.
    pub attach: bool,
    /// Permit static process initialization.
    pub static_process: bool,
    /// Allowed dynamic process attributes or None to deny creation.
    pub dynamic: Option<Attributes>,
    /// Permit remote heap and persistent page operations.
    pub heap: bool,
}

impl Access {
    /// Restrict the session to dynamic process creation with specified flags.
    pub const fn dynamic(attributes: Attributes) -> Self {
        Self {
            attach: false,
            static_process: false,
            dynamic: Some(attributes),
            heap: false,
        }
    }
}
/// One host-authenticated process and its DMA address space.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Identity {
    /// Nonzero process identifier.
    pub client: u32,
    /// Set the downstream secondary-session bit on thread IDs.
    pub secondary: bool,
    /// Peer-visible address format.
    pub space: Space,
    /// Authorized service requests.
    pub access: Access,
}

/// Remote process lifetime owned by a host session.
#[derive(Debug)]
pub struct Session {
    pub(crate) identity: Identity,
    pub(crate) domain: Option<Domain>,
    pub(crate) service: Option<crate::pdr::Service>,
}
impl Session {
    /// Register one host process. Initial state is detached.
    pub const fn new(identity: Identity) -> Self {
        Self {
            identity,
            domain: None,
            service: None,
        }
    }
    /// Registration information.
    pub const fn identity(&self) -> Identity {
        self.identity
    }
    /// Last confirmed remote protection domain.
    pub const fn domain(&self) -> Option<Domain> {
        self.domain
    }
    pub(crate) fn validate(&self, profile: Protocol) -> Result<()> {
        let cfg = self.identity;
        if cfg.client == 0
            || self.domain.is_some()
            || cfg.secondary && profile != Protocol::Downstream
            || cfg.access.dynamic.is_some_and(|a| !a.supported(profile))
        {
            return Err(SESSION);
        }
        Ok(())
    }
}
/// A nonempty subrange of a registered DMA region.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Span {
    /// Registered region index.
    pub region: usize,
    /// Byte offset from the region base.
    pub offset: usize,
    /// Number of bytes.
    pub bytes: usize,
}

/// Input buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Input<'a> {
    /// Copy these bytes into aligned inline storage.
    Copy(&'a [u8]),
    /// Refer to a pinned DMA region.
    Shared(Span),
}

/// Output buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Output {
    /// Reserve this many inline bytes for retrieval.
    Copy(usize),
    /// Write into a registered region.
    Shared(Span),
}

/// Public method on a remote object. The two kernel service handles
/// require the typed operations in [`Operation`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Method<'a> {
    /// Remote handle supplied by the client.
    pub handle: u32,
    /// Five-bit method number.
    pub method: u8,
    /// Three-bit method attributes.
    pub attributes: u8,
    /// Ordinary input buffers.
    pub inputs: &'a [Input<'a>],
    /// Ordinary output buffers.
    pub outputs: &'a [Output],
    /// DMA input handles. Each region requires a registered descriptor.
    pub input_handles: &'a [Span],
    /// DMA output handles.
    pub output_handles: &'a [Span],
    /// Mark an asynchronous job in the downstream context.
    pub asynchronous: bool,
}
impl<'a> Method<'a> {
    /// Synchronous request without DMA handles.
    pub const fn new(
        handle: u32,
        method: u8,
        inputs: &'a [Input<'a>],
        outputs: &'a [Output],
    ) -> Self {
        Self {
            handle,
            method,
            attributes: 0,
            inputs,
            outputs,
            input_handles: &[],
            output_handles: &[],
            asynchronous: false,
        }
    }
    pub(crate) fn scalars(self) -> Result<Scalars> {
        if matches!(self.handle, service::PROCESS | service::UTILITIES) {
            return Err(AUTHORITY);
        }
        let count = |n| u8::try_from(n).map_err(|_| ARG);
        Scalars::new(
            self.attributes,
            self.method,
            count(self.inputs.len())?,
            count(self.outputs.len())?,
            count(self.input_handles.len())?,
            count(self.output_handles.len())?,
        )
        .map_err(command)
    }
}
/// Dynamic process creation. Supply a dedicated initial heap without
/// any client-visible file descriptor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Create<'a> {
    /// Process name including a single trailing NUL.
    pub name: &'a [u8],
    /// Process file or empty input for a resident module.
    pub image: Input<'a>,
    /// Initial memory region index.
    pub heap: usize,
    /// Requested process attributes.
    pub attributes: Attributes,
    /// Signature bytes included in the image.
    pub signature: u32,
}
/// One queued operation. All borrowed data is consumed by
/// [`crate::Controller::begin`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation<'a> {
    /// Query attributes one through the given inclusive last index.
    Capabilities(u16),
    /// Advertise CPU information.
    CpuInfo(u64),
    /// Join an existing root or sensor process.
    Attach(Domain),
    /// Create a dynamic user process.
    Create(Create<'a>),
    /// Start a static process. Pass a heap on its first initialization.
    Static {
        /// Exact process name bytes.
        name: &'a [u8],
        /// Dedicated persistent heap region, if needed.
        heap: Option<usize>,
    },
    /// Invoke an object within an established process.
    Invoke(Method<'a>),
    /// Establish a remote mapping.
    Map {
        /// Region to map.
        region: usize,
        /// Mapping API and flags.
        mapping: Mapping,
        /// Requested alias, zero when chosen by the peer.
        alias: u64,
    },
    /// Remove a mapping by local region identity.
    Unmap(usize),
    /// Complete the protected heap release handshake.
    ReleaseHeap(usize),
    /// Drop the current process after all calls and mappings are retired.
    Release,
}
#[derive(Clone, Copy)]
pub(crate) enum Transfer<'a> {
    Copy(&'a [u8]),
    Output(usize),
    Shared(Span),
    Handle(Span),
}
impl<'a> From<Input<'a>> for Transfer<'a> {
    fn from(value: Input<'a>) -> Self {
        match value {
            Input::Copy(b) => Self::Copy(b),
            Input::Shared(span) => Self::Shared(span),
        }
    }
}
pub(crate) struct Prepared<'a> {
    pub(crate) work: Work,
    pub(crate) client: u32,
    pub(crate) domain: Domain,
    pub(crate) handle: u32,
    pub(crate) scalars: Scalars,
    pub(crate) asynchronous: bool,
    operation: Operation<'a>,
    service: Option<Call>,
}
impl Prepared<'_> {
    pub(crate) fn transfer(&self, i: usize) -> Result<Transfer<'_>> {
        let inputs = self.scalars.get(Scalars::INPUTS) as usize;
        if let Operation::Invoke(method) = self.operation {
            if let Some(&input) = method.inputs.get(i) {
                return Ok(input.into());
            }
            if let Some(&out) = method.outputs.get(i - inputs) {
                return Ok(match out {
                    Output::Copy(n) => Transfer::Output(n),
                    Output::Shared(span) => Transfer::Shared(span),
                });
            }
            let index = i - self.scalars.buffers();
            return method
                .input_handles
                .iter()
                .chain(method.output_handles)
                .nth(index)
                .copied()
                .map(Transfer::Handle)
                .ok_or(ARG);
        }
        let call = self.service.as_ref().ok_or(ARG)?;
        if i == inputs && call.output_bytes() != 0 {
            return Ok(Transfer::Output(call.output_bytes()));
        }
        match (call.input(i), self.operation) {
            (Some(service::Input::Bytes(b)), _) => Ok(Transfer::Copy(b)),
            (Some(service::Input::Name(_)), Operation::Create(c)) => Ok(Transfer::Copy(c.name)),
            (Some(service::Input::Image(_)), Operation::Create(c)) => Ok(c.image.into()),
            (Some(service::Input::Name(_)), Operation::Static { name, .. }) => {
                Ok(Transfer::Copy(name))
            }
            _ => Err(ARG),
        }
    }
}
pub(crate) fn name_len(name: &[u8], terminated: bool) -> Result<u32> {
    let bad = Error::Invalid(Invalid::Name);
    let bare = if let Some(bytes) = name.strip_suffix(&[0]) {
        bytes
    } else if terminated {
        return Err(bad);
    } else {
        name
    };
    if bare.is_empty() || bare.contains(&0) {
        return Err(bad);
    }
    u32::try_from(name.len()).map_err(|_| bad)
}
pub(crate) struct Origin<'a, D> {
    pub(crate) protocol: Protocol,
    pub(crate) id: usize,
    pub(crate) session: &'a Session,
    pub(crate) regions: &'a [Region<D>],
}
impl<D: DmaBuffer> Origin<'_, D> {
    fn region(&self, index: usize) -> Result<&Region<D>> {
        self.regions
            .get(index)
            .filter(|m| m.owner == self.id)
            .ok_or(MEMORY)
    }
    fn heap(&self, index: usize, persistent: bool) -> Result<fastrpc::Page> {
        let memory = self.region(index)?;
        if memory.fd.is_some() || !memory.available() {
            return Err(MEMORY);
        }
        if let Some(page) = memory.physical_heap() {
            if !persistent || !self.session.identity.access.heap {
                return Err(AUTHORITY);
            }
            return Ok(page);
        }
        memory.page(self.session.identity.space)
    }
    fn new_process(&self) -> Result<()> {
        if self.session.domain.is_some() {
            Err(STATE)
        } else {
            Ok(())
        }
    }
    fn dynamic(&self, create: Create<'_>) -> Result<Request> {
        self.new_process()?;
        let allowed = self.session.identity.access.dynamic.ok_or(AUTHORITY)?;
        if !allowed.contains(create.attributes) {
            return Err(AUTHORITY);
        }
        let image = match create.image {
            Input::Copy(b) => b.len(),
            Input::Shared(s) if s.region != create.heap => s.bytes,
            Input::Shared(_) => return Err(MEMORY),
        };
        Ok(Request::Create(service::Create {
            name: name_len(create.name, true)?,
            image: u32::try_from(image).map_err(|_| ARG)?,
            heap: self.heap(create.heap, false)?,
            attributes: create.attributes,
            signature: create.signature,
        }))
    }
    fn map(&self, index: usize, mapping: Mapping, alias: u64) -> Result<Request> {
        let m = self.region(index)?;
        if !m.available() {
            return Err(BUSY);
        }
        let cfg = self.session.identity;
        match mapping {
            Mapping::Memory { fd, .. } if m.fd != Some(fd) => return Err(FD),
            Mapping::Legacy(_) if self.protocol != Protocol::Downstream => {
                return Err(Error::Unsupported(Unsupported::Protocol));
            }
            Mapping::Compat(flags) | Mapping::Legacy(flags)
                if flags != service::Pages::Shared && !cfg.access.heap =>
            {
                return Err(AUTHORITY);
            }
            _ => (),
        }
        Ok(Request::Map {
            mapping,
            alias,
            pages: match mapping {
                Mapping::Legacy(service::Pages::RemoteHeap)
                | Mapping::Compat(service::Pages::RemoteHeap) => m.extent(cfg.space)?,
                _ => m.page(cfg.space)?,
            },
        })
    }
    fn unmap(&self, index: usize) -> Result<(Request, Mapping)> {
        let m = self.region(index)?;
        let Lease::Mapped { mapping, alias } = m.lease else {
            return Err(STATE);
        };
        if m.busy() {
            return Err(BUSY);
        }
        Ok((
            Request::Unmap {
                mapping,
                alias,
                bytes: m.bytes(),
            },
            mapping,
        ))
    }
    pub(crate) fn prepare<'a>(&self, operation: Operation<'a>) -> Result<Prepared<'a>> {
        let cfg = self.session.identity;
        let current = || self.session.domain.ok_or(STATE);
        let (domain, work, request) = match operation {
            Operation::Invoke(method) => {
                return Ok(Prepared {
                    work: Work::Invoke,
                    client: cfg.client,
                    domain: current()?,
                    handle: method.handle,
                    scalars: method.scalars()?,
                    asynchronous: method.asynchronous,
                    operation,
                    service: None,
                });
            }
            Operation::Capabilities(n) => (
                Domain::User,
                Work::Capabilities(n),
                Request::Capabilities(n),
            ),
            Operation::CpuInfo(cpu) => (Domain::User, Work::CpuInfo, Request::CpuInfo(cpu)),
            Operation::Attach(domain) => {
                self.new_process()?;
                if !cfg.access.attach || domain == Domain::User {
                    return Err(AUTHORITY);
                }
                (domain, Work::Open(domain, None), Request::Attach)
            }
            Operation::Create(c) => (
                Domain::User,
                Work::Open(Domain::User, Some((c.heap, false))),
                self.dynamic(c)?,
            ),
            Operation::Static { name, heap } => {
                self.new_process()?;
                if !cfg.access.static_process {
                    return Err(AUTHORITY);
                }
                let request = Request::Static {
                    name: name_len(name, false)?,
                    heap: heap.map(|i| self.heap(i, true)).transpose()?,
                };
                (
                    Domain::User,
                    Work::Open(Domain::User, heap.map(|i| (i, true))),
                    request,
                )
            }
            Operation::Map {
                region,
                mapping,
                alias,
            } => (
                current()?,
                Work::Map(region, mapping),
                self.map(region, mapping, alias)?,
            ),
            Operation::Unmap(i) => {
                let (request, mapping) = self.unmap(i)?;
                (current()?, Work::Unmap(i, mapping), request)
            }
            Operation::ReleaseHeap(i) => {
                let m = self.region(i)?;
                if !cfg.access.heap || m.lease != Lease::Protected {
                    return Err(STATE);
                }
                (current()?, Work::ReleaseHeap(i), Request::ReleaseHeap)
            }
            Operation::Release => {
                if self.regions.iter().any(|m| {
                    m.owner == self.id && matches!(m.lease, Lease::Mapped { .. } | Lease::Protected)
                }) {
                    return Err(BUSY);
                }
                (current()?, Work::Release, Request::Release)
            }
        };
        let service = Call::new(self.protocol, cfg.client, request).map_err(command)?;
        Ok(Prepared {
            work,
            client: service.client(),
            domain,
            handle: service.handle(),
            scalars: service.scalars(),
            asynchronous: false,
            operation,
            service: Some(service),
        })
    }
}
