//! Publish CPAS plans through bound clocks and interconnect paths.
//!
//! linux: cam_cpas_util_apply_client_ahb_vote,
//! cam_cpas_util_apply_client_axi_vote and
//! cam_cpas_camnoc_set_vote_axi_clk_rate in cam_cpas_hw.c.
//!
//! One manager owns a complete traffic tree and exclusive consumer
//! slots. A caller may share a provider through its own voting adapter.
//! Quiesce clients before reducing requirements. Keep provider bindings
//! and all backing supplies live across retries.
use crate::{Error, Fault, Invalid, Node, Path, Plan, Policy, Result, Votes};
use clock::{Demand, Provider};
use hw::{Diag, Kind, Sleep, error::BusError};
use interconnect::Bandwidth;
mod levels;
pub use levels::Dynamic;

/// One nonzero operating point, selected by the greatest requested
/// AHB level. The owner chooses the clock table and interconnect units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Level {
    /// Exact AHB level. Zero is reserved for shutdown.
    pub id: u8,
    /// Minimum top AHB clock rate in Hz.
    pub ahb_hz: u32,
    /// Configuration bus request in bytes per second.
    pub bandwidth: Bandwidth,
}

/// One binding in the order expected by the interconnect provider.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Route {
    /// Configuration bus, according to the maximum active level.
    Ahb,
    /// MNOC average and optional peak from the indexed root node.
    Memory(u8),
    /// Independent CAMNOC peak from this root in external vote mode.
    Camera(u8),
}

/// Provider bindings. There must be one configuration bus, one memory
/// route per root and either one direct camera clock or a camera route
/// for each root. Clock requests use minimum frequencies.
#[derive(Debug, Clone, Copy)]
pub struct Bindings<'a, I, const P: usize> {
    /// Top AHB output.
    pub ahb: I,
    /// Direct CAMNOC AXI output where [Policy::clock] is set.
    pub camera: Option<I>,
    /// Unique nonzero AHB levels.
    pub levels: &'a [Level],
    /// One role per external interconnect slot.
    pub routes: [Route; P],
}

/// Provider values for a complete plan. A zero frequency means release.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Allocation<const P: usize> {
    /// AHB minimum Hz.
    pub ahb_hz: u32,
    /// CAMNOC minimum Hz, zero when using a separate interconnect route.
    pub camera_hz: u64,
    /// Consumer bandwidth in [Bindings::routes] order.
    pub paths: [Bandwidth; P],
}
impl<const P: usize> Allocation<P> {
    /// Every client stopped.
    pub const OFF: Self = Self {
        ahb_hz: 0,
        camera_hz: 0,
        paths: [Bandwidth::ZERO; P],
    };
}

impl<I: Copy + Eq, const P: usize> Bindings<'_, I, P> {
    fn validate<const N: usize>(&self, plan: &Plan<N>) -> Result<()> {
        if self.camera.is_some() != plan.clock().is_some() || self.camera == Some(self.ahb) {
            return Err(Invalid::Port.into());
        }
        if self.levels.is_empty() {
            return Err(Invalid::Level(0).into());
        }
        for (i, l) in self.levels.iter().enumerate() {
            if l.id == 0 || l.ahb_hz == 0 || self.levels[..i].iter().any(|a| a.id == l.id) {
                return Err(Invalid::Level(l.id).into());
            }
        }
        let mut memory = plan.ports().fold(0u64, |bits, (i, _)| bits | (1 << i));
        let mut camera = if self.camera.is_none() { memory } else { 0 };
        let mut ahb = false;
        for route in self.routes {
            let (index, remaining) = match route {
                Route::Ahb if !ahb => {
                    ahb = true;
                    continue;
                }
                Route::Ahb => return Err(Invalid::Port.into()),
                Route::Memory(i) => (i, &mut memory),
                Route::Camera(i) => (i, &mut camera),
            };
            if index >= 64 || *remaining & (1 << index) == 0 {
                return Err(Invalid::Port.into());
            }
            *remaining &= !(1 << index);
        }
        if !ahb || memory != 0 || camera != 0 {
            return Err(Invalid::Port.into());
        }
        Ok(())
    }

    fn level(&self, level: u8) -> Result<Level> {
        self.levels
            .iter()
            .find(|l| l.id == level)
            .copied()
            .ok_or_else(|| Invalid::Level(level).into())
    }

    fn allocate<const N: usize>(&self, plan: &Plan<N>) -> Result<Allocation<P>> {
        if plan.clients() == 0 {
            return Ok(Allocation::OFF);
        }
        let l = self.level(plan.level())?;
        let camera_hz = plan.clock().unwrap_or(0);
        if self.camera.is_some() && camera_hz == 0 {
            return Err(Invalid::Width.into());
        }
        let mut paths = [Bandwidth::ZERO; P];
        for (slot, route) in paths.iter_mut().zip(self.routes) {
            let port = |index| {
                plan.ports()
                    .find(|(i, _)| *i == usize::from(index))
                    .map(|(_, v)| v)
                    .ok_or(Invalid::Port)
            };
            *slot = match route {
                Route::Ahb => l.bandwidth,
                Route::Memory(i) => {
                    let v = port(i)?;
                    Bandwidth {
                        average: v.average,
                        peak: v.peak,
                    }
                }
                Route::Camera(i) => Bandwidth {
                    average: 0,
                    peak: port(i)?.camera,
                },
            };
        }
        Ok(Allocation {
            ahb_hz: l.ahb_hz,
            camera_hz,
            paths,
        })
    }
}

/// Bound provider endpoints and their respective transports.
pub struct Ports<'a, C: ?Sized, F: ?Sized, B: ?Sized = (), R: ?Sized = ()> {
    /// Clock provider for both outputs.
    pub clocks: &'a mut C,
    /// Transport used for voltage and clock changes.
    pub power: &'a mut B,
    /// Group of configuration and AXI paths.
    pub fabric: &'a mut F,
    /// Interconnect transport.
    pub bus: &'a mut R,
}

/// Next step to be completed. A failed or cancelled request retains
/// its step until confirmed or explicitly rolled back.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// Cover both sets of traffic requirements.
    Reserve,
    /// Raise AHB if needed.
    Raise,
    /// Update direct CAMNOC if selected.
    Camera,
    /// Lower AHB after the camera rate changes.
    Lower,
    /// Retire any excess interconnect bandwidth.
    Reduce,
}

struct Pending<const N: usize, const P: usize> {
    plan: Plan<N>,
    allocation: Allocation<P>,
    reserved: [Bandwidth; P],
    undo: bool,
    step: Step,
}

/// One traffic tree, its committed votes and one in-flight publication.
/// Keep this owner through cancellation. Reuse the same provider slots.
pub struct Manager<'a, I, const N: usize, const P: usize> {
    bindings: Bindings<'a, I, P>,
    votes: Votes<N>,
    current: Allocation<P>,
    pending: Option<Pending<N, P>>,
}

pub(crate) fn reserve(old: Bandwidth, new: Bandwidth) -> Bandwidth {
    Bandwidth {
        average: old.average.max(new.average),
        peak: old.peak.max(new.peak),
    }
}

fn failure(e: impl BusError, fault: fn(Kind) -> Fault) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => fault(k).into(),
    }
}

fn demand(hz: u64) -> Demand {
    if hz == 0 {
        Demand::Off
    } else {
        Demand::Rate(hz)
    }
}

impl<'a, I: Copy + Eq, const N: usize, const P: usize> Manager<'a, I, N, P> {
    /// Bind an idle tree after reserving all provider slots at zero.
    pub fn new(nodes: [Node; N], policy: Policy, bindings: Bindings<'a, I, P>) -> Result<Self> {
        let votes = Votes::new(nodes, policy)?;
        bindings.validate(votes.plan())?;
        Ok(Self {
            bindings,
            votes,
            current: Allocation::OFF,
            pending: None,
        })
    }

    /// Last committed traffic tree.
    #[must_use]
    pub const fn plan(&self) -> &Plan<N> {
        self.votes.plan()
    }
    /// Last complete provider requests. Hardware can be partially updated
    /// whenever [Self::pending] returns a step.
    #[must_use]
    pub const fn current(&self) -> &Allocation<P> {
        &self.current
    }
    /// Target allocation and next unconfirmed operation, if any.
    #[must_use]
    pub fn pending(&self) -> Option<(&Allocation<P>, Step)> {
        self.pending
            .as_ref()
            .map(|p| (if p.undo { &self.current } else { &p.allocation }, p.step))
    }
    /// True while restoring the last committed allocation.
    #[must_use]
    pub fn rolling_back(&self) -> bool {
        self.pending.as_ref().is_some_and(|p| p.undo)
    }
    /// Validate a complete replacement request for one client without
    /// provider effects. Use `None` and no paths to release a client.
    pub fn prepare(&mut self, client: u8, level: Option<u8>, paths: &[Path]) -> Result<()> {
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        // Validate even a lower level currently masked by another client.
        if let Some(key) = level {
            self.bindings.level(key)?;
        }
        let plan = *self.votes.change(client, level, paths)?.after();
        let allocation = self.bindings.allocate(&plan)?;
        let reserved =
            core::array::from_fn(|i| reserve(self.current.paths[i], allocation.paths[i]));
        self.pending = Some(Pending {
            plan,
            allocation,
            reserved,
            undo: false,
            step: Step::Reserve,
        });
        Ok(())
    }
    /// Select restoration instead of forward completion. This has no
    /// hardware effects until [Self::publish] is called. Restoring starts
    /// by requesting enough bandwidth for either clock state.
    pub fn rollback(&mut self) -> Result<()> {
        let pending = self.pending.as_mut().ok_or(Invalid::State)?;
        if !pending.undo {
            // A rejected first reservation may itself be unrepresentable.
            // No clock changes were attempted. After provider recovery
            // only the current vector needs confirmation.
            if pending.step == Step::Reserve {
                pending.allocation = self.current;
                pending.reserved = self.current.paths;
            }
            pending.undo = true;
            pending.step = Step::Reserve;
        }
        Ok(())
    }
    /// Drive the selected change to completion. Before retrying a failed
    /// or interrupted step, recover the affected provider to its previous
    /// acknowledged request. Do not independently replay the new vector.
    /// No other client change can pass an outstanding transition.
    pub async fn publish<
        C: Provider<B, Id = I> + ?Sized,
        F: interconnect::Path<R, [Bandwidth; P]> + ?Sized,
        B: ?Sized,
        R: ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        h: &H,
        ports: &mut Ports<'_, C, F, B, R>,
    ) -> Result<()> {
        let p = self.pending.as_mut().ok_or(Invalid::State)?;
        let (from, to) = if p.undo {
            (&p.allocation, &self.current)
        } else {
            (&self.current, &p.allocation)
        };
        loop {
            p.step = match p.step {
                Step::Reserve => {
                    if p.undo || p.reserved != from.paths {
                        ports
                            .fabric
                            .request(ports.bus, h, p.reserved)
                            .await
                            .map_err(|e| failure(e, Fault::Fabric))?;
                    }
                    Step::Raise
                }
                Step::Raise => {
                    if to.ahb_hz > from.ahb_hz {
                        ports
                            .clocks
                            .request(
                                ports.power,
                                h,
                                self.bindings.ahb,
                                demand(u64::from(to.ahb_hz)),
                            )
                            .await
                            .map_err(|e| failure(e, Fault::Clock))?;
                    }
                    Step::Camera
                }
                Step::Camera => {
                    if let Some(id) = self.bindings.camera
                        && to.camera_hz != from.camera_hz
                    {
                        ports
                            .clocks
                            .request(ports.power, h, id, demand(to.camera_hz))
                            .await
                            .map_err(|e| failure(e, Fault::Clock))?;
                    }
                    Step::Lower
                }
                Step::Lower => {
                    if to.ahb_hz < from.ahb_hz {
                        ports
                            .clocks
                            .request(
                                ports.power,
                                h,
                                self.bindings.ahb,
                                demand(u64::from(to.ahb_hz)),
                            )
                            .await
                            .map_err(|e| failure(e, Fault::Clock))?;
                    }
                    Step::Reduce
                }
                Step::Reduce => {
                    if to.paths != p.reserved {
                        ports
                            .fabric
                            .request(ports.bus, h, to.paths)
                            .await
                            .map_err(|e| failure(e, Fault::Fabric))?;
                    }
                    break;
                }
            };
        }
        if !p.undo {
            self.votes.install(p.plan);
            self.current = p.allocation;
        }
        self.pending = None;
        Ok(())
    }
}
