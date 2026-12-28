//! Find a monitor, load its registers and have the firmware run it.
use crate::{
    Error, Invalid, Kind, Program, Result, Unit, Unsupported,
    error::firmware,
    regs::IMAGE,
    wire::{self, GET_COUNT, GET_RECORD, RECORD, SET_CONFIG, TRACE},
};
use coresight::TraceId;
use hw::{Barrier, ByteSource, Diag, Fence, Mmio, lifecycle::enter};

/// The vendor protocol of the power firmware, bound to
/// [`wire::ALGORITHM`]. The provider bounds every wait. A failure other
/// than [`hw::Kind::Unsupported`] may mean that the request still ran.
/// linux: struct qcom_scmi_vendor_ops.
pub trait Firmware {
    /// Read a parameter. `request` goes out first.
    fn get(
        &mut self,
        param: u32,
        request: &[u8],
        reply: &mut [u8],
    ) -> impl Future<Output = core::result::Result<(), hw::Kind>> + Send;
    /// Write a parameter.
    fn set(
        &mut self,
        param: u32,
        value: &[u8],
    ) -> impl Future<Output = core::result::Result<(), hw::Kind>> + Send;
    /// Start an activity.
    fn start(
        &mut self,
        activity: u32,
        value: &[u8],
    ) -> impl Future<Output = core::result::Result<(), hw::Kind>> + Send;
    /// Stop an activity.
    fn stop(
        &mut self,
        activity: u32,
        value: &[u8],
    ) -> impl Future<Output = core::result::Result<(), hw::Kind>> + Send;
}

/// A device tree node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Place {
    /// `cluster` and `core`.
    Core {
        /// Cluster.
        cluster: u8,
        /// Core in the cluster.
        core: u8,
    },
    /// `cluster` with `qcom,uncore_uetm`.
    Uncore(u8),
    /// `cluster` with `qcom,qmx_uetm`.
    Matrix(u8),
}

/// Ask the firmware for the monitor of a node, whose window the caller then
/// maps. A record that cannot be read is skipped.
/// linux: uetm_scmi_get_uetm_config.
pub async fn find<F: Firmware + ?Sized>(fw: &mut F, place: Place) -> Result<Unit> {
    let mut count = [0; 4];
    fw.get(GET_COUNT, &[], &mut count).await.map_err(firmware)?;
    for index in 0..count.u32_at(0) {
        let mut raw = [0; RECORD];
        match fw.get(GET_RECORD, &index.to_le_bytes(), &mut raw).await {
            Ok(()) => {}
            Err(hw::Kind::Gone) => return Err(Error::Gone),
            Err(_) => continue,
        }
        if let Some(unit) = Unit::parse(index, &raw).filter(|u| u.is_at(place)) {
            return unit.check();
        }
    }
    Err(Unsupported::Absent.into())
}

/// Where the monitor is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Off.
    Idle,
    /// Registers written, trace off.
    Loaded,
    /// Running, or it may be: a start or stop that failed.
    Running,
}
hw::staged! {
    State {
        Idle => Attached,
        Loaded => Configured,
        Running => Running,
    }
}

/// One monitor.
pub struct Controller<M> {
    m: M,
    unit: Unit,
    state: State,
}
impl<M: Mmio> Controller<M> {
    /// Bind the window [`Unit::base`] that is `bytes` long. No I/O.
    pub fn new(m: M, bytes: usize, unit: Unit) -> Result<Self> {
        unit.check()?.fits(bytes)?;
        Ok(Self {
            m,
            unit,
            state: State::Idle,
        })
    }
    /// Current state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// What the firmware said about it.
    pub const fn unit(&self) -> Unit {
        self.unit
    }
    /// Write the whole register image. The core or cluster must be on. The
    /// caller reserves the trace ID and makes the sink accept it before
    /// [`Self::start`]. linux: uetm_store_config.
    pub fn load(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        id: TraceId,
        program: &Program,
    ) -> Result<()> {
        if self.state == State::Running {
            return Err(Invalid::State.into());
        }
        let kind: Kind = self.unit.kind;
        for (i, word) in program.words(kind, id).enumerate() {
            self.m.write(IMAGE.at(i, 8), word);
        }
        // The firmware reads the registers next.
        h.fence(Fence::Full);
        enter(h, &mut self.state, State::Loaded);
        Ok(())
    }
    /// Have the firmware take the registers over and start the trace. If
    /// starting fails or the future is dropped the monitor counts as
    /// running until [`Self::stop`] succeeds. linux: uetm_enable.
    pub async fn start<F: Firmware + ?Sized>(
        &mut self,
        h: &(impl Diag + ?Sized),
        fw: &mut F,
    ) -> Result<()> {
        if self.state != State::Loaded {
            return Err(Invalid::State.into());
        }
        let index = self.unit.index.to_le_bytes();
        fw.set(SET_CONFIG, &index).await.map_err(firmware)?;
        enter(h, &mut self.state, State::Running);
        fw.start(TRACE, &index).await.map_err(firmware)
    }
    /// Stop the trace. Only success ends the use of the trace ID, once the
    /// sink has drained. The registers must be loaded again afterwards.
    /// linux: uetm_disable.
    pub async fn stop<F: Firmware + ?Sized>(
        &mut self,
        h: &(impl Diag + ?Sized),
        fw: &mut F,
    ) -> Result<()> {
        if self.state == State::Running {
            let index = self.unit.index.to_le_bytes();
            fw.stop(wire::TRACE, &index).await.map_err(firmware)?;
        }
        enter(h, &mut self.state, State::Idle);
        Ok(())
    }
    /// The core or cluster lost power, or the firmware restarted, so
    /// nothing runs any more.
    pub fn reset(&mut self, h: &(impl Diag + ?Sized)) {
        enter(h, &mut self.state, State::Idle);
    }
}
