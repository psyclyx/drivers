//! Graph description and the open command.
//! linux: audioreach_alloc_graph_pkt, audioreach_populate_graph.
use crate::module;
use crate::{Command, Encoded, Error, Reply, Result, apm::APM_CMD_GRAPH_OPEN, wire::Writer};
/// Container list parameter.
pub const APM_PARAM_ID_CONTAINER_CONFIG: u32 = 0x0800_1000;
/// Sub-graph list parameter.
pub const APM_PARAM_ID_SUB_GRAPH_CONFIG: u32 = 0x0800_1001;
/// Module list parameter.
pub const APM_PARAM_ID_MODULE_LIST: u32 = 0x0800_1002;
/// Module property parameter.
pub const APM_PARAM_ID_MODULE_PROP: u32 = 0x0800_1003;
/// Connection list parameter.
pub const APM_PARAM_ID_MODULE_CONN: u32 = 0x0800_1004;
const PERF_MODE: u32 = 0x0800_100e;
const DIRECTION: u32 = 0x0800_100f;
const SCENARIO: u32 = 0x0800_1010;
const CAPABILITY: u32 = 0x0800_1011;
const GRAPH_POS: u32 = 0x0800_1012;
const STACK: u32 = 0x0800_1013;
const PROC_DOMAIN: u32 = 0x0800_1014;
const PORT_INFO: u32 = 0x0800_1015;
/// Scheduling profile.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Performance {
    /// Large frames.
    LowPower = 1,
    /// Small frames.
    LowLatency = 2,
}
/// Direction as the DSP names it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Direction {
    /// Capture.
    Tx = 1,
    /// Playback.
    Rx = 2,
}
/// Use case class.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Scenario {
    /// Playback.
    Playback = 1,
    /// Recording.
    Record = 2,
    /// Voice call.
    VoiceCall = 3,
}
/// Container capability.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Capability {
    /// Processing.
    Processing = 1,
    /// Compression.
    Codec = 2,
    /// Hardware endpoint.
    Endpoint = 3,
    /// Offload.
    Offload = 4,
}
/// Position of a container in a use case.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Position {
    /// Stream.
    Stream = 1,
    /// One per stream and device.
    StreamPerDevice = 2,
    /// Stream and device.
    StreamDevice = 3,
    /// Shared device.
    GlobalDevice = 4,
}
/// One module instance.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Module {
    /// Module GUID, see [`crate::param::id`].
    pub module: u32,
    /// Instance, unique over all open graphs.
    pub instance: u32,
    /// Maximum input ports.
    pub inputs: u32,
    /// Maximum output ports.
    pub outputs: u32,
}
/// A thread that runs modules.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Container<'a> {
    /// Identifier.
    pub id: u32,
    /// Capability.
    pub capability: Capability,
    /// Position.
    pub position: Position,
    /// Stack bytes.
    pub stack: u32,
    /// GPR domain that runs the container.
    pub domain: u8,
    /// Modules in processing order.
    pub modules: &'a [Module],
}
/// Unit of the lifecycle commands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SubGraph<'a> {
    /// Identifier.
    pub id: u32,
    /// Scheduling profile.
    pub performance: Performance,
    /// Direction.
    pub direction: Direction,
    /// Use case class.
    pub scenario: Scenario,
    /// Containers.
    pub containers: &'a [Container<'a>],
}
/// Data link between two ports. The first output port of a module is 1 and
/// its first input port is 2. linux: PORT_ID_I2S_OUPUT, PORT_ID_I2S_INPUT.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Connection {
    /// Source instance and output port.
    pub from: (u32, u32),
    /// Destination instance and input port.
    pub to: (u32, u32),
}
/// Open one or more sub-graphs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Open<'a> {
    /// Sub-graphs to create.
    pub sub_graphs: &'a [SubGraph<'a>],
    /// Links between their modules and to modules of open sub-graphs.
    pub connections: &'a [Connection],
}
impl<'a> Open<'a> {
    /// All containers with their sub-graph.
    pub fn containers(&self) -> impl Iterator<Item = (u32, &'a Container<'a>)> + Clone {
        self.sub_graphs
            .iter()
            .flat_map(|g| g.containers.iter().map(move |c| (g.id, c)))
    }
    /// All modules in order.
    pub fn modules(&self) -> impl Iterator<Item = &'a Module> + Clone {
        self.containers().flat_map(|(_, c)| c.modules)
    }
    /// First instance of a module.
    pub fn find(&self, module: u32) -> Option<&'a Module> {
        self.modules().find(|m| m.module == module)
    }
    /// Reject zero or repeated identifiers, empty containers and links
    /// that touch none of the new modules. A link may end at an instance
    /// that is already open, such as the device half of a playback path.
    pub fn check(&self) -> Result<()> {
        fn unique(mut ids: impl Iterator<Item = u32> + Clone) -> Result<()> {
            while let Some(id) = ids.next() {
                if id == 0 || ids.clone().any(|other| other == id) {
                    return Err(Error::Identifier);
                }
            }
            Ok(())
        }
        if self.sub_graphs.is_empty()
            || self.sub_graphs.iter().any(|g| g.containers.is_empty())
            || self.containers().any(|(_, c)| c.modules.is_empty())
        {
            return Err(Error::Range);
        }
        unique(self.sub_graphs.iter().map(|g| g.id))?;
        unique(self.modules().map(|m| m.instance))?;
        unique(self.containers().map(|(_, c)| c.id))?;
        if self.modules().any(|m| m.module == 0) {
            return Err(Error::Identifier);
        }
        for c in self.connections {
            let has = |i: u32| self.modules().any(|m| m.instance == i);
            if c.from.0 == 0
                || c.to.0 == 0
                || c.from.1 == 0
                || c.to.1 == 0
                || !(has(c.from.0) || has(c.to.0))
            {
                return Err(Error::Connection);
            }
        }
        Ok(())
    }
}
impl Command for Open<'_> {
    fn encode(&self, out: &mut [u8]) -> Result<Encoded> {
        self.check()?;
        let mut w = Writer::new(out);
        let cmd = w.command()?;
        let p = w.begin(module::APM, APM_PARAM_ID_SUB_GRAPH_CONFIG)?;
        w.count(self.sub_graphs.len())?;
        for g in self.sub_graphs {
            w.words(&[g.id, 3])?;
            w.words(&[PERF_MODE, 4, g.performance as u32])?;
            w.words(&[DIRECTION, 4, g.direction as u32])?;
            w.words(&[SCENARIO, 4, g.scenario as u32])?;
        }
        w.end(p, 8)?;
        let p = w.begin(module::APM, APM_PARAM_ID_CONTAINER_CONFIG)?;
        w.count(self.containers().count())?;
        for (_, c) in self.containers() {
            w.words(&[c.id, 4])?;
            w.words(&[CAPABILITY, 8, 1, c.capability as u32])?;
            w.words(&[GRAPH_POS, 4, c.position as u32])?;
            w.words(&[STACK, 4, c.stack])?;
            w.words(&[PROC_DOMAIN, 4, u32::from(c.domain)])?;
        }
        w.end(p, 8)?;
        let p = w.begin(module::APM, APM_PARAM_ID_MODULE_LIST)?;
        w.count(self.containers().count())?;
        for (graph, c) in self.containers() {
            w.words(&[graph, c.id])?;
            w.count(c.modules.len())?;
            for m in c.modules {
                w.words(&[m.module, m.instance])?;
            }
        }
        w.end(p, 8)?;
        let p = w.begin(module::APM, APM_PARAM_ID_MODULE_PROP)?;
        w.count(self.modules().count())?;
        for m in self.modules() {
            w.words(&[m.instance, 1, PORT_INFO, 8, m.inputs, m.outputs])?;
        }
        w.end(p, 8)?;
        let p = w.begin(module::APM, APM_PARAM_ID_MODULE_CONN)?;
        w.count(self.connections.len())?;
        for c in self.connections {
            w.words(&[c.from.0, c.from.1, c.to.0, c.to.1])?;
        }
        w.end(p, 8)?;
        w.finish(cmd)?;
        Ok(Encoded {
            destination: module::APM,
            opcode: APM_CMD_GRAPH_OPEN,
            len: w.len(),
            reply: Reply::Basic,
        })
    }
}
