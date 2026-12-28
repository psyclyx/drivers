//! Lifecycle of one graph description. linux: q6apm_graph_open,
//! q6apm_graph_prepare, q6apm_graph_start, q6apm_graph_stop,
//! q6apm_graph_flush and audioreach_graph_mgmt_cmd.
use crate::{
    Client, Controller, Error, Invalid, Result, State,
    error::{BUSY, ENDPOINT, PEER, STATE},
};
use audioreach::{
    apm::{Configure, Manage, Operation, Watermarks},
    data::Reformat,
    graph::Open,
    media::Format,
    module,
    param::Setting,
};
use hw::{Diag, Sleep, lifecycle};
use ipc::Packet;
/// Graph lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum GraphState {
    /// Not on the DSP.
    Idle,
    /// Modules exist. Parameters may be set.
    Open,
    /// Buffers may be queued.
    Prepared,
    /// Processing.
    Started,
    /// Halted. Prepare again before the next start.
    Stopped,
    /// Closed.
    Closed,
}
hw::staged! {
    GraphState {
        Idle => Attached,
        Open => Handoff,
        Prepared => Configured,
        Started => Running,
        Stopped => Configured,
        Closed => Stopped,
    }
}
/// One use case of `N` sub-graphs that change state together. The caller
/// owns the description: modules, instances and calibration come from the
/// machine's audio data base.
#[must_use]
pub struct Graph<'a, const N: usize> {
    open: Open<'a>,
    ids: [u32; N],
    state: GraphState,
    generation: u64,
}
impl<'a, const N: usize> Graph<'a, N> {
    /// Check the description.
    pub fn new(open: Open<'a>) -> Result<Self> {
        open.check().map_err(crate::error::request)?;
        if open.sub_graphs.len() != N {
            return Err(Error::Invalid(Invalid::Graph));
        }
        Ok(Self {
            open,
            ids: core::array::from_fn(|i| open.sub_graphs[i].id),
            state: GraphState::Idle,
            generation: 0,
        })
    }
    /// Current state.
    pub const fn state(&self) -> GraphState {
        self.state
    }
    /// The checked description.
    pub const fn description(&self) -> &Open<'a> {
        &self.open
    }
    /// May modules of this graph still use memory?
    pub const fn active(&self) -> bool {
        self.generation != 0
    }
    /// Is this module instance part of the graph?
    pub fn owns(&self, instance: u32) -> bool {
        self.open.modules().any(|m| m.instance == instance)
    }
    pub(crate) fn current(&self, c: &Controller<'_>) -> Result<()> {
        if self.generation != c.generation() {
            return Err(PEER);
        }
        if c.state() != State::Running {
            return Err(STATE);
        }
        Ok(())
    }
    pub(crate) fn transfers(&self, instance: u32, c: &Controller<'_>) -> Result<()> {
        if !self.owns(instance) {
            return Err(ENDPOINT);
        }
        if !matches!(self.state, GraphState::Prepared | GraphState::Started) {
            return Err(STATE);
        }
        self.current(c)
    }
    fn configurable<P: Packet + ?Sized>(&self, c: &Client<'_, '_, P>, instance: u32) -> Result<()> {
        if !self.active() {
            return Err(STATE);
        }
        c.belongs(self.generation)?;
        if self.owns(instance) {
            Ok(())
        } else {
            Err(ENDPOINT)
        }
    }
    async fn manage<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        operation: Operation,
        from: &[GraphState],
        next: GraphState,
    ) -> Result<()> {
        if !from.contains(&self.state) {
            return Err(STATE);
        }
        c.belongs(self.generation)?;
        c.command(
            h,
            &Manage {
                operation,
                sub_graphs: &self.ids,
            },
        )
        .await?;
        lifecycle::enter(h, &mut self.state, next);
        Ok(())
    }
    /// Create the modules. A rejected open leaves nothing behind. Without
    /// an answer the graph stays assigned until a DSP reset.
    pub async fn open<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.active() {
            return Err(BUSY);
        }
        c.checked(h)?;
        c.available()?;
        c.validate(&self.open)?;
        self.generation = c.generation();
        if let Err(e) = c.command(h, &self.open).await {
            if c.channel().state() == State::Running {
                self.generation = 0;
            }
            return Err(e);
        }
        self.generation = c.claim();
        lifecycle::enter(h, &mut self.state, GraphState::Open);
        Ok(())
    }
    /// Set parameters of modules in this graph with one command.
    pub async fn set<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        settings: &[Setting<'_>],
    ) -> Result<()> {
        for s in settings {
            self.configurable(c, s.instance)?;
        }
        c.command(
            h,
            &Configure {
                destination: module::APM,
                settings,
            },
        )
        .await?;
        Ok(())
    }
    /// Announce a compressed format to a write endpoint. A PCM format is
    /// a parameter ([`audioreach::param::Parameter::Media`]).
    pub async fn format<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        instance: u32,
        format: Format,
    ) -> Result<()> {
        self.configurable(c, instance)?;
        c.command(h, &Reformat { instance, format }).await?;
        Ok(())
    }
    /// Ask a ring endpoint for an event after every `step` bytes.
    pub async fn watermarks<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        watermarks: Watermarks,
    ) -> Result<()> {
        self.configurable(c, watermarks.instance)?;
        c.command(h, &watermarks).await?;
        Ok(())
    }
    /// Allocate buffers and enable the hardware interfaces of the graph.
    pub async fn prepare<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        self.manage(
            h,
            c,
            Operation::Prepare,
            &[GraphState::Open, GraphState::Stopped],
            GraphState::Prepared,
        )
        .await
    }
    /// Process data.
    pub async fn start<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        self.manage(
            h,
            c,
            Operation::Start,
            &[GraphState::Prepared],
            GraphState::Started,
        )
        .await
    }
    /// Halt. Queued buffers stay with the DSP until a flush or a close.
    pub async fn stop<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        self.manage(
            h,
            c,
            Operation::Stop,
            &[GraphState::Started],
            GraphState::Stopped,
        )
        .await
    }
    /// Drop queued data. Streams reclaim their periods through
    /// [`Stream::flush`](crate::Stream::flush).
    pub(crate) async fn flush<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        let state = self.state;
        self.manage(
            h,
            c,
            Operation::Flush,
            &[GraphState::Prepared, GraphState::Stopped],
            state,
        )
        .await
    }
    /// Send end of stream to a write endpoint and wait until the DSP has
    /// rendered it. The graph keeps running.
    pub async fn drain<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        instance: u32,
    ) -> Result<()> {
        if self.state != GraphState::Started {
            return Err(STATE);
        }
        self.configurable(c, instance)?;
        c.render(h, instance).await
    }
    /// Remove the modules. The DSP then no longer uses the memory of any
    /// stream of this graph. Stop a started graph first.
    pub async fn close<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        self.manage(
            h,
            c,
            Operation::Close,
            &[GraphState::Open, GraphState::Prepared, GraphState::Stopped],
            GraphState::Closed,
        )
        .await?;
        c.release()?;
        self.generation = 0;
        Ok(())
    }
    /// Forget the graph after a confirmed DSP reset, or after cancellation
    /// before publication while a healthy channel has no pending command.
    pub fn recover<H: Diag + ?Sized>(&mut self, h: &H, c: &Controller<'_>) -> Result<()> {
        if self.generation == c.generation()
            && (self.state != GraphState::Idle && self.state != GraphState::Closed
                || c.state() != State::Running
                || c.pending().is_some())
        {
            return Err(PEER);
        }
        self.generation = 0;
        lifecycle::enter(h, &mut self.state, GraphState::Idle);
        Ok(())
    }
}
