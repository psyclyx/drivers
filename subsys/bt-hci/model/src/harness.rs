//! [`Harness`]: what an embedder writes around `bt_hci`'s split values,
//! for tests and demos. It owns one [`Control`], one [`Data`] and the
//! transport, and hands the control path a [`Link`] whose `deliver`
//! queues every packet a wait did not consume, as an L2CAP layer would
//! take it; [`Harness::poll`] returns those first, then pumps the
//! transport through [`Demux`].
//!
//! The library has no such owner on purpose: the three values may live in
//! different contexts. This one keeps the tests short.

use std::collections::VecDeque;
use std::vec::Vec;

use bt_hci::wire::BdAddr;
use bt_hci::wire::PacketType;
use bt_hci::wire::event::{ConnComplete, Event, InquiryResponse, LeConnComplete};
use bt_hci::{
    AdvSummary, CmdFlow, Config, Control, ControllerInfo, Data, DataFlow, DataStats, Demux,
    Inbound, Link, Opcode, Packet, Quirks, Reply, Result, State, Stats, Transport, TxError,
    XportError,
};
use core::time::Duration;
use hw::{Hal, Segment};

/// Connections a [`Harness`] tracks.
pub const CONNECTIONS: usize = 8;

/// A copy of a delivered packet.
type Owned = (PacketType, Vec<u8>);

/// One controller's [`Control`], [`Data`] and transport `X`, with a queue
/// for the packets control-path waits passed on.
#[derive(Debug)]
pub struct Harness<X> {
    /// The control side.
    pub ctl: Control,
    /// The data side.
    pub data: Data<CONNECTIONS>,
    /// The transport.
    pub x: X,
    inbox: VecDeque<Owned>,
    current: Vec<u8>,
    /// Packets `deliver` queued (every one a wait passed on).
    pub delivered: usize,
}

/// Run `$call` on `$h.ctl` with a [`Link`] over `$h`'s transport and data
/// that queues into `$h.inbox`.
macro_rules! linked {
    ($h:ident, |$c:ident, $l:ident| $body:expr) => {{
        let Harness {
            ctl: $c,
            data,
            x,
            inbox,
            delivered,
            ..
        } = $h;
        #[allow(unused_mut)]
        let mut $l = Link::new(x, data, |p: Packet<'_>, _: Inbound<'_>| {
            *delivered += 1;
            inbox.push_back((p.kind, p.bytes.to_vec()));
        });
        $body
    }};
}

impl<X: Transport> Harness<X> {
    /// Attach over `x` with `cfg`.
    pub fn new(x: X, cfg: Config) -> Self {
        Self {
            ctl: Control::new(cfg),
            data: Data::new(),
            x,
            inbox: VecDeque::new(),
            current: Vec::new(),
            delivered: 0,
        }
    }

    /// The control side and a [`Link`] over the rest, for calling a
    /// [`Control`] method (or a transport's setup hook) directly.
    pub fn split(
        &mut self,
    ) -> (
        &mut Control,
        Link<'_, X, impl FnMut(Packet<'_>, Inbound<'_>) + '_, CONNECTIONS>,
    ) {
        let h = self;
        linked!(h, |c, l| (c, l))
    }

    /// The transport.
    pub const fn transport(&self) -> &X {
        &self.x
    }
    /// The transport, mutably.
    pub fn transport_mut(&mut self) -> &mut X {
        &mut self.x
    }
    /// The configuration.
    pub const fn config(&self) -> &Config {
        self.ctl.config()
    }
    /// The quirks in force.
    pub const fn quirks(&self) -> Quirks {
        self.ctl.quirks()
    }
    /// What bring-up read.
    pub const fn info(&self) -> &ControllerInfo {
        self.ctl.info()
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.ctl.state()
    }
    /// Command-channel counters.
    pub const fn stats(&self) -> &Stats {
        self.ctl.stats()
    }
    /// Data-path counters.
    pub const fn data_stats(&self) -> &DataStats {
        self.data.stats()
    }
    /// Command credit state.
    pub const fn cmd_flow(&self) -> &CmdFlow {
        self.ctl.cmd_flow()
    }
    /// Data credits and connections.
    pub const fn flow(&self) -> &DataFlow<CONNECTIONS> {
        self.data.flow()
    }
    /// `HCI_LE_ENABLED`.
    pub const fn le_enabled(&self) -> bool {
        self.ctl.le_enabled()
    }
    /// `HCI_BREDR_ENABLED`.
    pub const fn bredr_enabled(&self) -> bool {
        self.ctl.bredr_enabled()
    }

    /// The next packet: one a control-path wait passed on, else the
    /// transport's next through [`Demux::poll`].
    pub fn poll<H: Hal>(&mut self, hal: &H) -> Result<Option<Inbound<'_>>> {
        if let Some((kind, bytes)) = self.inbox.pop_front() {
            self.current = bytes;
            let b = &self.current[..];
            return Ok(Some(match kind {
                PacketType::Event => {
                    Event::parse(b).map_or(Inbound::Malformed { kind, bytes: b }, Inbound::Event)
                }
                _ => Inbound::data(Packet { kind, bytes: b }),
            }));
        }
        Demux::new(&mut self.ctl, &mut self.data).poll(hal, &mut self.x)
    }

    /// [`Data::send`].
    pub fn send_data<H: Hal>(
        &mut self,
        hal: &H,
        kind: PacketType,
        handle: u16,
        packet: Segment,
        token: u32,
    ) -> core::result::Result<(), TxError> {
        self.data
            .send(hal, &mut self.x, kind, handle, packet, token)
    }

    /// [`Transport::take_sent`].
    pub fn take_sent(&mut self) -> Option<(u32, core::result::Result<(), XportError>)> {
        self.x.take_sent()
    }

    /// [`Control::open`].
    pub async fn open<H: Hal>(&mut self, hal: &H) -> Result<()> {
        self.ctl.open(hal, &mut self.x).await
    }
    /// [`Control::init`].
    pub async fn init<H: Hal>(&mut self, hal: &H) -> Result<ControllerInfo> {
        let h = self;
        linked!(h, |c, l| c.init(hal, &mut l).await.cloned())
    }
    /// [`Control::up`].
    pub async fn up<H: Hal>(&mut self, hal: &H) -> Result<ControllerInfo> {
        let h = self;
        linked!(h, |c, l| c.up(hal, &mut l).await.cloned())
    }
    /// [`Control::close`].
    pub async fn close<H: Hal>(&mut self, hal: &H) -> Result<()> {
        let h = self;
        linked!(h, |c, l| c.close(hal, &mut l).await)
    }
    /// [`Control::recover`].
    pub async fn recover<H: Hal>(&mut self, hal: &H) -> Result<ControllerInfo> {
        let h = self;
        linked!(h, |c, l| c.recover(hal, &mut l).await.cloned())
    }
    /// [`Control::command`]; the reply's parameters copied out.
    pub async fn command<H: Hal>(
        &mut self,
        hal: &H,
        op: Opcode,
        params: &[u8],
    ) -> Result<(u8, Vec<u8>)> {
        let h = self;
        linked!(h, |c, l| c
            .command(hal, &mut l, op, params)
            .await
            .map(|r: Reply<'_>| (r.status, r.params.to_vec())))
    }
    /// [`Control::command_bound`] with `HCI_INIT_TIMEOUT`.
    pub async fn command_init<H: Hal>(
        &mut self,
        hal: &H,
        op: Opcode,
        params: &[u8],
    ) -> Result<(u8, Vec<u8>)> {
        let h = self;
        let t = h.ctl.timeouts().init_cmd;
        linked!(h, |c, l| c
            .command_bound(hal, &mut l, op, params, t)
            .await
            .map(|r: Reply<'_>| (r.status, r.params.to_vec())))
    }
    /// [`Control::run`].
    pub async fn run<H: Hal>(&mut self, hal: &H, op: Opcode, params: &[u8]) -> Result<()> {
        let h = self;
        linked!(h, |c, l| c.run(hal, &mut l, op, params).await)
    }
    /// [`Control::inquiry`].
    pub async fn inquiry<H: Hal>(
        &mut self,
        hal: &H,
        length: u8,
        num_rsp: u8,
        out: &mut [InquiryResponse],
    ) -> Result<usize> {
        let h = self;
        linked!(h, |c, l| c.inquiry(hal, &mut l, length, num_rsp, out).await)
    }
    /// [`Control::set_le_enabled`].
    pub async fn set_le_enabled<H: Hal>(&mut self, hal: &H, enable: bool) -> Result<()> {
        let h = self;
        linked!(h, |c, l| c.set_le_enabled(hal, &mut l, enable).await)
    }
    /// [`Control::le_scan`].
    pub async fn le_scan<H: Hal>(
        &mut self,
        hal: &H,
        active: bool,
        duration: Duration,
        out: &mut [AdvSummary],
    ) -> Result<usize> {
        let h = self;
        linked!(h, |c, l| c
            .le_scan(hal, &mut l, active, duration, out)
            .await)
    }
    /// [`Control::create_connection`].
    pub async fn create_connection<H: Hal>(
        &mut self,
        hal: &H,
        bdaddr: BdAddr,
    ) -> Result<ConnComplete> {
        let h = self;
        linked!(h, |c, l| c.create_connection(hal, &mut l, bdaddr).await)
    }
    /// [`Control::le_create_connection`].
    pub async fn le_create_connection<H: Hal>(
        &mut self,
        hal: &H,
        peer_addr_type: u8,
        peer: BdAddr,
    ) -> Result<LeConnComplete> {
        let h = self;
        linked!(h, |c, l| c
            .le_create_connection(hal, &mut l, peer_addr_type, peer)
            .await)
    }
    /// [`Control::disconnect_user`].
    pub async fn disconnect_user<H: Hal>(&mut self, hal: &H, handle: u16) -> Result<u8> {
        let h = self;
        linked!(h, |c, l| c.disconnect_user(hal, &mut l, handle).await)
    }
}
