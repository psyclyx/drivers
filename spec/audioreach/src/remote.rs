//! Commands whose parameters stay in shared memory, for what has no room
//! in a message: graphs, calibration and libraries of an audio data base.
//!
//! linux: `struct apm_cmd_header`. The order of the commands is that of the
//! vendor's user space, audioreach-graphservices `gsl/src/{gsl_graph.c,
//! gsl_dynamic_module_mgr.c}`.
use crate::{
    Command, Encoded, Error, Reply, Result,
    apm::{APM_CMD_GRAPH_OPEN, APM_CMD_SET_CFG, Handle},
    module,
    param::Setting,
    wire::Writer,
};
/// Set parameters that the DSP keeps a pointer to.
pub const APM_CMD_REGISTER_CFG: u32 = 0x0100_1008;
/// Withdraw them.
pub const APM_CMD_DEREGISTER_CFG: u32 = 0x0100_1009;
/// Name libraries that a graph may need.
pub const AMDB_CMD_REGISTER_MODULES: u32 = 0x0100_101e;
/// Forget them.
pub const AMDB_CMD_DEREGISTER_MODULES: u32 = 0x0100_101f;

/// Parameters in mapped memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Place {
    /// Start, as the DSP sees it.
    pub address: u64,
    /// Mapping that holds it.
    pub map: Handle,
    /// Length in bytes.
    pub bytes: u32,
}
/// What to do with them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Order {
    /// Open sub-graphs. The memory is free after the answer.
    Open = APM_CMD_GRAPH_OPEN,
    /// Set parameters. The memory is free after the answer.
    Set = APM_CMD_SET_CFG,
    /// Set persistent parameters. The DSP reads the memory until
    /// [`Self::Withdraw`] or the close of their sub-graph.
    Register = APM_CMD_REGISTER_CFG,
    /// Take the memory of persistent parameters back.
    Withdraw = APM_CMD_DEREGISTER_CFG,
    /// Register libraries. The DSP writes a status into each entry.
    Libraries = AMDB_CMD_REGISTER_MODULES,
    /// Forget libraries.
    ForgetLibraries = AMDB_CMD_DEREGISTER_MODULES,
}
/// One such command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Remote {
    /// What to do.
    pub order: Order,
    /// Its parameters.
    pub place: Place,
}
impl Command for Remote {
    fn encode(&self, out: &mut [u8]) -> Result<Encoded> {
        let Place {
            address,
            map,
            bytes,
        } = self.place;
        if bytes == 0 || !address.is_multiple_of(8) {
            return Err(Error::Range);
        }
        let mut w = Writer::new(out);
        w.address(address)?;
        w.words(&[map.get(), bytes])?;
        let destination = match self.order {
            Order::Libraries | Order::ForgetLibraries => module::AMDB,
            _ => module::APM,
        };
        Ok(Encoded {
            destination,
            opcode: self.order as u32,
            len: w.len(),
            reply: Reply::Basic,
        })
    }
}
/// Writes parameters as every command but those for libraries takes them.
pub struct Parameters<'a>(Writer<'a>);
impl<'a> Parameters<'a> {
    /// An empty list. Its memory has to start on 8 bytes at the DSP.
    pub fn new(out: &'a mut [u8]) -> Self {
        Self(Writer::new(out))
    }
    /// Add a parameter from an audio data base with its exact size.
    pub fn raw(&mut self, instance: u32, id: u32, data: &[u8]) -> Result<()> {
        if instance == 0 || id == 0 {
            return Err(Error::Identifier);
        }
        let mark = self.0.begin(instance, id)?;
        self.0.bytes(data)?;
        self.0.patch(mark + 8, data.len())?;
        self.0.align(8)
    }
    /// Add a parameter that this crate knows.
    pub fn set(&mut self, setting: &Setting<'_>) -> Result<()> {
        setting.write(&mut self.0)?;
        self.0.align(8)
    }
    /// Bytes so far, always a multiple of 8.
    pub const fn len(&self) -> usize {
        self.0.len()
    }
    /// Is there nothing yet?
    pub const fn is_empty(&self) -> bool {
        self.0.len() == 0
    }
}
/// Write a list of libraries for a processor and return its size. Each row
/// is an `amdb_module_reg_info_t` with its names, as the data base has it.
pub fn libraries<'a>(
    out: &mut [u8],
    domain: u8,
    version: u32,
    rows: impl Iterator<Item = &'a [u8]>,
) -> Result<usize> {
    let mut w = Writer::new(out);
    w.words(&[u32::from(domain), 0, version])?;
    let mut count = 0;
    for row in rows {
        w.bytes(row)?;
        w.align(4)?;
        count += 1;
    }
    w.patch(4, count)?;
    let len = w.len();
    w.align(8)?;
    Ok(len)
}
