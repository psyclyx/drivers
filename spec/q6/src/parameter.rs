//! Audio service parameter headers. linux: q6common_pack_pp_params,
//! q6afe_set_params, q6afe_svc_set_params, adm_set_params and
//! q6asm_set_pp_params. All reserved words are explicitly zeroed.
use crate::{
    Command, Encoded, Error, Reply, Result, Service,
    asm::Stream,
    memory::External,
    wire::{Writer, get16, get32, length16, length32},
};
/// Negotiated parameter header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// Module and parameter IDs with a 16-bit length.
    Legacy,
    /// Module, instance and parameter IDs with a 32-bit length.
    Instances,
}

impl Layout {
    /// Size of the parameter header.
    pub const fn bytes(self) -> usize {
        match self {
            Self::Legacy => 12,
            Self::Instances => 16,
        }
    }
    fn opcode(self, legacy: u32, instances: u32) -> u32 {
        if self == Self::Legacy {
            legacy
        } else {
            instances
        }
    }
}
/// Address of one audio module parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Id {
    /// Module identifier.
    pub module: u32,
    /// Instance identifier, zero for legacy.
    pub instance: u16,
    /// Parameter identifier.
    pub parameter: u32,
}

impl Id {
    /// Default instance of a module.
    pub const fn new(module: u32, parameter: u32) -> Self {
        Self {
            module,
            instance: 0,
            parameter,
        }
    }
    pub(crate) fn prefix(self, layout: Layout, w: &mut Writer<'_>) -> Result<usize> {
        w.u32(self.module)?;
        if layout == Layout::Instances {
            w.u16(self.instance)?;
            w.u16(0)?;
        } else if self.instance != 0 {
            return Err(Error::Version);
        }
        w.u32(self.parameter)?;
        let pos = w.len();
        w.u32(0)?;
        Ok(pos)
    }
    pub(crate) fn record(
        self,
        layout: Layout,
        w: &mut Writer<'_>,
        write: impl FnOnce(&mut Writer<'_>) -> Result<()>,
    ) -> Result<()> {
        let pos = self.prefix(layout, w)?;
        let start = w.len();
        write(w)?;
        size(layout, w, pos, length32(w.len() - start)?)
    }
}
fn size(layout: Layout, w: &mut Writer<'_>, pos: usize, n: u32) -> Result<()> {
    if layout == Layout::Legacy && n > u32::from(u16::MAX) {
        return Err(Error::Length);
    }
    w.put32(pos, n)
}
/// One in-band parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Parameter<'a> {
    /// Module and parameter selection.
    pub id: Id,
    /// Exact value bytes.
    pub data: &'a [u8],
}

impl<'a> Parameter<'a> {
    pub(crate) fn write(self, layout: Layout, w: &mut Writer<'_>) -> Result<()> {
        let pos = self.id.prefix(layout, w)?;
        size(layout, w, pos, length32(self.data.len())?)?;
        w.bytes(self.data)
    }
    /// Encode a parameter record without an outer command.
    pub fn encode(self, layout: Layout, dst: &mut [u8]) -> Result<usize> {
        let mut w = Writer::new(dst);
        self.write(layout, &mut w)?;
        Ok(w.len())
    }
    /// Decode one parameter and return the unconsumed tail.
    pub fn parse(layout: Layout, bytes: &'a [u8]) -> Result<(Self, &'a [u8])> {
        Self::read(layout, bytes, layout == Layout::Legacy)
    }
    // LSM v2 keeps the original header offsets but widens the length.
    pub(crate) fn read(layout: Layout, bytes: &'a [u8], short: bool) -> Result<(Self, &'a [u8])> {
        let module = get32(bytes, 0)?;
        let instance = match layout {
            Layout::Legacy => 0,
            Layout::Instances => {
                if get16(bytes, 6)? != 0 {
                    return Err(Error::Field);
                }
                get16(bytes, 4)?
            }
        };
        let header = layout.bytes();
        let parameter = get32(bytes, header - 8)?;
        let n = get32(bytes, header - 4)?;
        if short && n > u32::from(u16::MAX) {
            return Err(Error::Field);
        }
        let (data, tail) = bytes[header..]
            .split_at_checked(n as usize)
            .ok_or(Error::Length)?;
        Ok((
            Self {
                id: Id {
                    module,
                    instance,
                    parameter,
                },
                data,
            },
            tail,
        ))
    }
}
/// Sequence of parameter records. Fused after the first decode error.
pub struct Parameters<'a> {
    layout: Layout,
    tail: &'a [u8],
}
impl<'a> Parameters<'a> {
    /// Iterate packed parameter data.
    pub const fn new(layout: Layout, bytes: &'a [u8]) -> Self {
        Self {
            layout,
            tail: bytes,
        }
    }
}
impl<'a> Iterator for Parameters<'a> {
    type Item = Result<Parameter<'a>>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.tail.is_empty() {
            return None;
        }
        let input = core::mem::take(&mut self.tail);
        Some(Parameter::parse(self.layout, input).map(|(p, tail)| {
            self.tail = tail;
            p
        }))
    }
}
impl core::iter::FusedIterator for Parameters<'_> {}
/// Audio module owner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    /// Front end service.
    Afe,
    /// Physical AFE port.
    Port(u16),
    /// Device post-processor, addressed from its AFE endpoint.
    Device {
        /// AFE endpoint.
        port: u16,
        /// Allocated COPP.
        copp: u16,
    },
    /// Stream post-processor.
    Stream(Stream),
}

impl Target {
    /// Handle namespace used for external parameter buffers.
    pub const fn service(self) -> Service {
        match self {
            Self::Afe | Self::Port(_) => Service::Afe,
            Self::Device { .. } => Service::Adm,
            Self::Stream(_) => Service::Asm,
        }
    }
    fn route(self, op: u32, reply: Reply, n: usize) -> Encoded {
        let base = Encoded::new(self.service(), op, reply, n);
        match self {
            Self::Device { port, copp } => base.ports(port, copp),
            Self::Stream(id) => base.ports(id.port(), id.port()),
            Self::Afe | Self::Port(_) => base,
        }
    }
    fn opcode(self, layout: Layout) -> u32 {
        match self {
            Self::Afe => layout.opcode(0x0001_00f3, 0x0001_00fc),
            Self::Port(_) => layout.opcode(0x0001_00ef, 0x0001_00fa),
            Self::Device { .. } => layout.opcode(0x0001_0328, 0x0001_035d),
            Self::Stream(_) => layout.opcode(0x0001_0da1, 0x0001_320d),
        }
    }
    fn set(
        self,
        layout: Layout,
        dst: &mut [u8],
        external: Option<External>,
        write: impl FnOnce(&mut Writer<'_>) -> Result<()>,
    ) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        let short = matches!(self, Self::Port(_)) && layout == Layout::Legacy;
        if let Self::Port(port) = self {
            w.u16(port)?;
            w.u16(0)?;
        }
        let first = self == Self::Afe && layout == Layout::Legacy;
        if first {
            w.u32(0)?;
        }
        if let Some(buf) = external {
            buf.write(self.service(), &mut w)?;
        } else {
            w.zero(12)?;
        }
        let pos = if first {
            0
        } else if short {
            2
        } else {
            let pos = w.len();
            w.u32(0)?;
            pos
        };
        let start = w.len();
        let bytes = if let Some(buf) = external {
            buf.data.bytes
        } else {
            write(&mut w)?;
            length32(w.len() - start)?
        };
        if bytes == 0 {
            return Err(Error::Length);
        }
        if short {
            w.put16(pos, length16(bytes as usize)?)?;
        } else {
            w.put32(pos, bytes)?;
        }
        Ok(self.route(self.opcode(layout), Reply::Basic, w.len()))
    }
    pub(crate) fn inline(
        self,
        layout: Layout,
        dst: &mut [u8],
        write: impl FnOnce(&mut Writer<'_>) -> Result<()>,
    ) -> Result<Encoded> {
        self.set(layout, dst, None, write)
    }
    pub(crate) fn one(
        self,
        layout: Layout,
        dst: &mut [u8],
        id: Id,
        write: impl FnOnce(&mut Writer<'_>) -> Result<()>,
    ) -> Result<Encoded> {
        self.inline(layout, dst, |w| id.record(layout, w, write))
    }
    pub(crate) fn many<T>(
        self,
        layout: Layout,
        dst: &mut [u8],
        id: Id,
        values: &[T],
        write: impl Fn(&T, &mut Writer<'_>) -> Result<()>,
    ) -> Result<Encoded> {
        self.inline(layout, dst, |w| {
            for value in values {
                id.record(layout, w, |w| write(value, w))?;
            }
            Ok(())
        })
    }
}
/// Parameter batch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Values<'a> {
    /// Records to pack into the command.
    Inline(&'a [Parameter<'a>]),
    /// Already packed records with the specified layout.
    Packed(&'a [u8]),
    /// Packed records in mapped memory.
    External(External),
}

/// Set a batch of parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Set<'a> {
    /// Parameter owner.
    pub target: Target,
    /// Parameter header layout.
    pub layout: Layout,
    /// In-band or mapped values.
    pub values: Values<'a>,
}

impl Command for Set<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let layout = self.layout;
        match self.values {
            Values::External(buf) => self.target.set(layout, dst, Some(buf), |_| Ok(())),
            Values::Inline(values) => self.target.set(layout, dst, None, |w| {
                for &p in values {
                    p.write(layout, w)?;
                }
                Ok(())
            }),
            Values::Packed(bytes) => self.target.set(layout, dst, None, |w| {
                for record in Parameters::new(layout, bytes) {
                    record?;
                }
                w.bytes(bytes)
            }),
        }
    }
}
/// Read one in-band module parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Get {
    /// Port, device or stream.
    pub target: Target,
    /// Parameter header layout.
    pub layout: Layout,
    /// Parameter address.
    pub id: Id,
    /// Maximum value bytes excluding the parameter header.
    pub max_bytes: u32,
}

impl Command for Get {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(dst);
        let legacy = self.layout == Layout::Legacy;
        let (op, response) = match self.target {
            Target::Afe => return Err(Error::Opcode),
            Target::Port(port) => {
                w.u16(port)?;
                w.u16(if legacy {
                    length16(self.max_bytes as usize)?
                        .checked_add(12)
                        .ok_or(Error::Length)?
                } else {
                    0
                })?;
                if legacy {
                    (0x0001_00f0, 0x0001_0106)
                } else {
                    (0x0001_00fb, 0x0001_0108)
                }
            }
            Target::Device { .. } => {
                if legacy {
                    (0x0001_032a, 0x0001_032b)
                } else {
                    (0x0001_035e, 0x0001_035f)
                }
            }
            Target::Stream(_) => {
                if legacy {
                    (0x0001_0da2, 0x0001_0da4)
                } else {
                    (0x0001_320e, 0x0001_320f)
                }
            }
        };
        w.zero(12)?;
        // linux: afe_port_cmd_get_param_v2 carries two copies of the IDs.
        if legacy && matches!(self.target, Target::Port(_)) {
            w.u32(self.id.module)?;
            w.u32(self.id.parameter)?;
        }
        let pos = self.id.prefix(self.layout, &mut w)?;
        size(self.layout, &mut w, pos, self.max_bytes)?;
        // ADM allocates the full param_hdrs union in either layout.
        if legacy && matches!(self.target, Target::Device { .. }) {
            w.u32(0)?;
        }
        Ok(self.target.route(op, Reply::Service(response), w.len()))
    }
}
impl Get {
    /// Decode the service status and, on success, validate the returned
    /// address and length against the request.
    pub fn response(self, payload: &[u8]) -> Result<core::result::Result<&[u8], u32>> {
        let status = get32(payload, 0)?;
        if status != 0 {
            return Ok(Err(status));
        }
        let (p, _) = Parameter::parse(self.layout, &payload[4..])?;
        if p.id != self.id {
            return Err(Error::Field);
        }
        if p.data.len() > self.max_bytes as usize {
            return Err(Error::Length);
        }
        Ok(Ok(p.data))
    }
}
