//! Directed paths across Holi fabric bridges.
use crate::{
    Error, Invalid, Result,
    holi::{NODES, RESOURCES},
    qos::Port,
};
use rpm::Resource;
/// Interconnect provider.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Fabric {
    /// Bus interface memory controller.
    Bimc,
    /// QUP virtual clock fabric.
    Qup,
    /// Configuration NoC.
    Config,
    /// Real-time media.
    Realtime,
    /// Non-real-time media.
    NonRealtime,
    /// System NoC.
    System,
}

impl Fabric {
    /// All providers in controller table order.
    pub const ALL: [Self; 6] = [
        Self::Bimc,
        Self::Qup,
        Self::Config,
        Self::Realtime,
        Self::NonRealtime,
        Self::System,
    ];
}
/// Validated endpoint, stored as a dense table index.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Id(pub(crate) u8);
impl Id {
    /// Translate the sparse one-cell binding.
    pub const fn from_binding(id: u16) -> Result<Self> {
        match id {
            0..=38 => Ok(Self(id as u8)),
            512..=576 => Ok(Self((id - 512 + 39) as u8)),
            _ => Err(Error::Invalid(Invalid::Binding(id))),
        }
    }
    /// Binding value.
    pub const fn binding(self) -> u16 {
        if self.0 < 39 {
            self.0 as u16
        } else {
            self.0 as u16 + 512 - 39
        }
    }
    /// Hardware descriptor.
    pub const fn node(self) -> &'static Node {
        &NODES[self.0 as usize]
    }
}
/// Static hardware information for a master, slave or bridge.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Node {
    /// Dense index.
    pub id: Id,
    /// Binding symbol.
    pub name: &'static str,
    /// Network carrying this port.
    pub fabric: Fabric,
    /// Interleaved channels.
    pub channels: u8,
    /// Datapath width in bytes.
    pub width: u16,
    /// QoS registers, when locally managed.
    pub qos: Option<Port>,
    /// Downstream ports.
    pub links: &'static [Id],
    pub(crate) remote: Option<u8>,
}
impl Node {
    /// Optional RPM bandwidth resource.
    pub fn resource(&self) -> Option<Resource> {
        self.remote.map(|idx| RESOURCES[usize::from(idx)])
    }
}
/// Longest shortest path in the hardware graph, verified over all pairs.
pub const MAX_PATH: usize = 8;
/// A shortest route in source-to-destination order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Path {
    ids: [Id; MAX_PATH],
    len: u8,
}
impl Path {
    /// Find a shortest route. Resolve equal-cost paths in binding link order.
    /// Each endpoint enters the worklist at most once, even in cyclic graphs.
    pub fn new(source: Id, destination: Id) -> Result<Self> {
        let mut work = [source; NODES.len()];
        let mut from = [None; NODES.len()];
        from[usize::from(source.0)] = Some(source);
        let mut next = 0;
        let mut end = 1;
        while next < end {
            let current = work[next];
            next += 1;
            if current == destination {
                let mut ids = [source; MAX_PATH];
                let mut at = destination;
                for i in 0..MAX_PATH {
                    ids[i] = at;
                    if at == source {
                        ids[..=i].reverse();
                        return Ok(Self {
                            ids,
                            len: (i + 1) as u8,
                        });
                    }
                    at = from[usize::from(at.0)].ok_or(Error::Invalid(Invalid::NoRoute))?;
                }
                return Err(Error::Invalid(Invalid::NoRoute));
            }
            for &child in current.node().links {
                let edge = &mut from[usize::from(child.0)];
                if edge.is_none() {
                    *edge = Some(current);
                    work[end] = child;
                    end += 1;
                }
            }
        }
        Err(Error::Invalid(Invalid::NoRoute))
    }
    /// Includes both endpoints.
    pub fn nodes(&self) -> &[Id] {
        &self.ids[..usize::from(self.len)]
    }
}
