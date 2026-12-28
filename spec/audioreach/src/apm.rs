//! Audio process manager: readiness, sub-graph lifecycle, memory maps
//! and module events.
use crate::module;
use crate::{
    Command, Encoded, Error, Reply, Result,
    param::Setting,
    wire::{Writer, wide, word},
};
/// Open sub-graphs.
pub const APM_CMD_GRAPH_OPEN: u32 = 0x0100_1000;
/// Prepare opened sub-graphs.
pub const APM_CMD_GRAPH_PREPARE: u32 = 0x0100_1001;
/// Start processing.
pub const APM_CMD_GRAPH_START: u32 = 0x0100_1002;
/// Stop processing.
pub const APM_CMD_GRAPH_STOP: u32 = 0x0100_1003;
/// Close and free sub-graphs.
pub const APM_CMD_GRAPH_CLOSE: u32 = 0x0100_1004;
/// Drop queued data.
pub const APM_CMD_GRAPH_FLUSH: u32 = 0x0100_1005;
/// Set module parameters.
pub const APM_CMD_SET_CFG: u32 = 0x0100_1006;
/// Map shared memory.
pub const APM_CMD_SHARED_MEM_MAP_REGIONS: u32 = 0x0100_100c;
/// Unmap shared memory.
pub const APM_CMD_SHARED_MEM_UNMAP_REGIONS: u32 = 0x0100_100d;
/// Subscribe to module events.
pub const APM_CMD_REGISTER_MODULE_EVENTS: u32 = 0x0100_100e;
/// Close every graph of the host.
pub const APM_CMD_CLOSE_ALL: u32 = 0x0100_1013;
/// Query the framework state.
pub const APM_CMD_GET_SPF_STATE: u32 = 0x0100_1021;
/// Share a mapping of the audio DSP with another DSP.
pub const APM_CMD_SHARED_SATELLITE_MEM_MAP_REGIONS: u32 = 0x0100_1026;
/// Handle of a new mapping.
pub const APM_CMD_RSP_SHARED_MEM_MAP_REGIONS: u32 = 0x0200_1001;
/// Framework state.
pub const APM_CMD_RSP_GET_SPF_STATE: u32 = 0x0200_1007;
/// Event of a module.
pub const APM_EVENT_MODULE_TO_CLIENT: u32 = 0x0300_1000;
/// Watermark of a pull or push mode endpoint.
pub const EVENT_ID_SH_MEM_PULL_PUSH_MODE_WATERMARK: u32 = 0x0800_101c;
/// Sub-graph list parameter of the lifecycle commands.
pub const APM_PARAM_ID_SUB_GRAPH_LIST: u32 = 0x0800_1005;
/// Page size the DSP expects for a region.
pub const PAGE: u32 = 4096;
/// Memory pool of 8-byte shared memory with 4 KiB pages.
pub const SHMEM8_4K: u16 = 3;
/// Bits in the property flag that mark a region address as physical. The
/// vendor packet service translates a buffer handle only when all are
/// clear. linux: APM_MEMORY_MAP_BIT_MASK_PHYS_ADDRESS, audio-pkt.c.
pub const PHYSICAL: u32 = 0x1c1;
/// Property flag mainline uses for a position buffer.
pub const POSITION: u32 = 0x2;

/// Is the framework ready for graphs? linux: __spf_core_is_apm_ready.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct State;
impl Command for State {
    fn encode(&self, _: &mut [u8]) -> Result<Encoded> {
        Ok(Encoded {
            destination: module::APM,
            opcode: APM_CMD_GET_SPF_STATE,
            len: 0,
            reply: Reply::Specific(APM_CMD_RSP_GET_SPF_STATE),
        })
    }
}
impl State {
    /// Decode the response. True means ready.
    pub fn parse(b: &[u8]) -> Result<bool> {
        word(b, 0).map(|v| v != 0)
    }
}
/// Close all graphs of a dead client. linux: spf_core_apm_close_all.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CloseAll;
impl Command for CloseAll {
    fn encode(&self, _: &mut [u8]) -> Result<Encoded> {
        Ok(Encoded {
            destination: module::APM,
            opcode: APM_CMD_CLOSE_ALL,
            len: 0,
            reply: Reply::Basic,
        })
    }
}
/// Transition of open sub-graphs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Operation {
    /// Allocate resources and propagate media formats.
    Prepare = APM_CMD_GRAPH_PREPARE,
    /// Run.
    Start = APM_CMD_GRAPH_START,
    /// Stop.
    Stop = APM_CMD_GRAPH_STOP,
    /// Free.
    Close = APM_CMD_GRAPH_CLOSE,
    /// Drop queued data.
    Flush = APM_CMD_GRAPH_FLUSH,
}
/// Lifecycle command for a list of sub-graphs.
/// linux: audioreach_graph_mgmt_cmd.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Manage<'a> {
    /// Transition.
    pub operation: Operation,
    /// Sub-graph identifiers.
    pub sub_graphs: &'a [u32],
}
impl Command for Manage<'_> {
    fn encode(&self, out: &mut [u8]) -> Result<Encoded> {
        if self.sub_graphs.is_empty() || self.sub_graphs.contains(&0) {
            return Err(Error::Identifier);
        }
        let mut w = Writer::new(out);
        let cmd = w.command()?;
        let p = w.begin(module::APM, APM_PARAM_ID_SUB_GRAPH_LIST)?;
        w.count(self.sub_graphs.len())?;
        w.words(self.sub_graphs)?;
        w.end(p, 8)?;
        w.finish(cmd)?;
        Ok(Encoded {
            destination: module::APM,
            opcode: self.operation as u32,
            len: w.len(),
            reply: Reply::Basic,
        })
    }
}
/// Set parameters of one or more modules in one command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Configure<'a> {
    /// Port that receives the command: the APM for a graph, or the
    /// instance itself for a shared memory endpoint.
    pub destination: u32,
    /// Parameters in order.
    pub settings: &'a [Setting<'a>],
}
impl Command for Configure<'_> {
    fn encode(&self, out: &mut [u8]) -> Result<Encoded> {
        if self.destination == 0 {
            return Err(Error::Identifier);
        }
        if self.settings.is_empty() {
            return Err(Error::Range);
        }
        let mut w = Writer::new(out);
        let cmd = w.command()?;
        for s in self.settings {
            s.write(&mut w)?;
        }
        w.finish(cmd)?;
        Ok(Encoded {
            destination: self.destination,
            opcode: APM_CMD_SET_CFG,
            len: w.len(),
            reply: Reply::Basic,
        })
    }
}
/// One contiguous range in the DSP address space.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Region {
    /// Start, as the DSP sees it.
    pub address: u64,
    /// Length in bytes.
    pub bytes: u32,
}
impl Region {
    /// Whole nonempty pages without wrap.
    pub const fn check(self) -> Result<()> {
        if self.bytes == 0
            || !self.bytes.is_multiple_of(PAGE)
            || !self.address.is_multiple_of(PAGE as u64)
            || self.address.checked_add(self.bytes as u64 - 1).is_none()
        {
            return Err(Error::Range);
        }
        Ok(())
    }
    /// Is a nonempty range within this region?
    pub const fn contains(self, address: u64, bytes: u32) -> bool {
        bytes != 0
            && address >= self.address
            && address - self.address < self.bytes as u64
            && bytes as u64 <= self.bytes as u64 - (address - self.address)
    }
}
/// DSP mapping handle. Never zero.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Handle(core::num::NonZeroU32);
impl Handle {
    /// Decode the map response.
    pub fn parse(b: &[u8]) -> Result<Self> {
        Self::new(word(b, 0)?)
    }
    /// Wrap a nonzero handle.
    pub const fn new(raw: u32) -> Result<Self> {
        match core::num::NonZeroU32::new(raw) {
            Some(v) => Ok(Self(v)),
            None => Err(Error::Identifier),
        }
    }
    /// Raw value.
    pub const fn get(self) -> u32 {
        self.0.get()
    }
}
/// Map regions for the audio DSP. linux: __q6apm_map_memory_fixed_region.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Map<'a> {
    /// Property flag, zero for a data buffer.
    pub property: u32,
    /// Ranges behind one handle.
    pub regions: &'a [Region],
}
fn regions(w: &mut Writer<'_>, property: u32, regions: &[Region]) -> Result<()> {
    if regions.is_empty() {
        return Err(Error::Range);
    }
    w.half(SHMEM8_4K)?;
    w.half(u16::try_from(regions.len()).map_err(|_| Error::Range)?)?;
    w.word(property)?;
    for r in regions {
        r.check()?;
        w.address(r.address)?;
        w.word(r.bytes)?;
    }
    Ok(())
}
impl Command for Map<'_> {
    fn encode(&self, out: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(out);
        regions(&mut w, self.property, self.regions)?;
        Ok(Encoded {
            destination: module::APM,
            opcode: APM_CMD_SHARED_MEM_MAP_REGIONS,
            len: w.len(),
            reply: Reply::Specific(APM_CMD_RSP_SHARED_MEM_MAP_REGIONS),
        })
    }
}
/// Map regions for a satellite DSP, tied to a mapping of the audio DSP.
/// linux: audio_pkt_apm_cmd_shared_satellite_mem_map_regions_t.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Satellite<'a> {
    /// Mapping of the audio DSP.
    pub master: Handle,
    /// GPR domain of the satellite.
    pub domain: u8,
    /// Region list.
    pub map: Map<'a>,
}
impl Command for Satellite<'_> {
    fn encode(&self, out: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(out);
        w.word(self.master.get())?;
        w.word(u32::from(self.domain))?;
        regions(&mut w, self.map.property, self.map.regions)?;
        Ok(Encoded {
            destination: module::APM,
            opcode: APM_CMD_SHARED_SATELLITE_MEM_MAP_REGIONS,
            len: w.len(),
            reply: Reply::Specific(APM_CMD_RSP_SHARED_MEM_MAP_REGIONS),
        })
    }
}
/// Drop a mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Unmap(pub Handle);
impl Command for Unmap {
    fn encode(&self, out: &mut [u8]) -> Result<Encoded> {
        let mut w = Writer::new(out);
        w.word(self.0.get())?;
        Ok(Encoded {
            destination: module::APM,
            opcode: APM_CMD_SHARED_MEM_UNMAP_REGIONS,
            len: w.len(),
            reply: Reply::Basic,
        })
    }
}
/// Subscribe the source port to an event of a module.
/// linux: audioreach_shmem_register_event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Subscribe<'a> {
    /// Module instance, which is also the destination.
    pub instance: u32,
    /// Event GUID.
    pub event: u32,
    /// Subscribe or cancel.
    pub enable: bool,
    /// Event configuration words.
    pub config: &'a [u32],
}
impl Command for Subscribe<'_> {
    fn encode(&self, out: &mut [u8]) -> Result<Encoded> {
        if self.instance == 0 || self.event == 0 {
            return Err(Error::Identifier);
        }
        let mut w = Writer::new(out);
        let cmd = w.command()?;
        w.words(&[self.instance, self.event, u32::from(self.enable), 0])?;
        w.count(self.config.len() * 4)?;
        w.word(0)?;
        w.words(self.config)?;
        w.finish(cmd)?;
        Ok(Encoded {
            destination: self.instance,
            opcode: APM_CMD_REGISTER_MODULE_EVENTS,
            len: w.len(),
            reply: Reply::Basic,
        })
    }
}
/// Watermark events of a pull or push mode endpoint. The DSP signals each
/// time its position passes one of the levels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Watermarks {
    /// Endpoint instance.
    pub instance: u32,
    /// Bytes between two levels.
    pub step: u32,
    /// Number of levels.
    pub levels: u32,
}
impl Command for Watermarks {
    fn encode(&self, out: &mut [u8]) -> Result<Encoded> {
        if self.instance == 0 {
            return Err(Error::Identifier);
        }
        if self.step == 0 || self.levels == 0 || self.step.checked_mul(self.levels).is_none() {
            return Err(Error::Range);
        }
        let mut w = Writer::new(out);
        let cmd = w.command()?;
        w.words(&[
            self.instance,
            EVENT_ID_SH_MEM_PULL_PUSH_MODE_WATERMARK,
            1,
            0,
        ])?;
        let bytes = u64::from(self.levels) * 4 + 4;
        w.word(u32::try_from(bytes).map_err(|_| Error::Range)?)?;
        w.word(0)?;
        w.word(self.levels)?;
        for i in 1..=self.levels {
            w.word(i * self.step)?;
        }
        w.finish(cmd)?;
        Ok(Encoded {
            destination: self.instance,
            opcode: APM_CMD_REGISTER_MODULE_EVENTS,
            len: w.len(),
            reply: Reply::Basic,
        })
    }
}
/// Event from a module instance. The source port names the instance.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Event<'a> {
    /// Event GUID.
    pub id: u32,
    /// Event body.
    pub payload: &'a [u8],
}
impl<'a> Event<'a> {
    /// Decode the body of [`APM_EVENT_MODULE_TO_CLIENT`].
    pub fn parse(b: &'a [u8]) -> Result<Self> {
        let n = word(b, 4)? as usize;
        Ok(Self {
            id: word(b, 0)?,
            payload: b[8..].get(..n).ok_or(Error::Short)?,
        })
    }
}
/// A mapping request inside a packet of the audio packet service.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Translation {
    /// Payload offset of the region address.
    pub offset: usize,
    /// Address or buffer handle in the packet.
    pub address: u64,
    /// Region size in the packet.
    pub bytes: u32,
}
/// Find the region address that the packet service must translate from a
/// buffer handle. The vendor service handles the first region only, and
/// leaves an address alone if the property flag marks it as physical.
/// Other messages need nothing.
/// linux: audpkt_chk_and_update_physical_addr,
/// audpkt_chk_and_update_satellite_physical_addr.
pub fn translation(opcode: u32, payload: &[u8]) -> Result<Option<Translation>> {
    let head = match opcode {
        APM_CMD_SHARED_MEM_MAP_REGIONS => 0,
        APM_CMD_SHARED_SATELLITE_MEM_MAP_REGIONS => 8,
        _ => return Ok(None),
    };
    let offset = head + 8;
    let t = Translation {
        offset,
        address: wide(payload, offset)?,
        bytes: word(payload, offset + 8)?,
    };
    Ok((word(payload, head + 4)? & PHYSICAL == 0).then_some(t))
}
