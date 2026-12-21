//! Serialize QMI requests over a dedicated datagram endpoint. Separate
//! buffers allow indication handling during transmit backpressure.
use crate::{
    Address, Error, Fault, Invalid, Msa, Notice, Result, State, Timeouts, Wait,
    ctrl::Controller,
    error::{STATE, inbound, outbound, transport},
    event::Events,
};
use hw::{Diag, Sleep, lifecycle::enter, wait};
use ipc::Datagram;
use qmi::{
    Header, Kind, Message, ServiceError, Transactions, dms,
    wlfw::{self, Configuration, Indication, Reply, Request, Response},
};

pub(crate) struct Client<'a, const N: usize> {
    tx: &'a mut [u8],
    pub(crate) rx: &'a mut [u8],
    pub(crate) peer: Option<Address>,
    sequence: Transactions,
    transport: ipc::Binding,
    pub(crate) pending: Option<(Address, Header)>,
    pub(crate) events: Events<N>,
    msa: Msa,
}

#[derive(Clone, Copy)]
pub(crate) enum Command<'a> {
    Wlan(&'a Request<'a>),
    Configure(&'a Configuration<'a>),
    Mac(Address),
}
enum Received {
    Reply(usize),
    Event(Notice),
}

impl<'a, const N: usize> Client<'a, N> {
    pub(crate) fn new(tx: &'a mut [u8], rx: &'a mut [u8], msa: Msa) -> Result<Self> {
        // WLFW_WLAN_CFG_REQ_MSG_V01_MAX_MSG_LEN and WLFW_CAP_RESP_MSG_V01_MAX_MSG_LEN.
        if tx.len() < wlfw::MAX_CONFIG || rx.len() < qmi::HEADER + 339 {
            return Err(Invalid::Space.into());
        }
        Ok(Self {
            tx,
            rx,
            peer: None,
            sequence: Transactions::new(),
            transport: ipc::Binding::new(),
            pending: None,
            events: Events::new(),
            msa,
        })
    }
    pub(crate) fn tx_capacity(&self) -> usize {
        self.tx.len()
    }
    pub(crate) fn reset(&mut self) {
        self.transport.reset();
        self.peer = None;
        self.pending = None;
        self.events = Events::new();
        // Keep transaction numbers advancing across firmware restarts.
    }

    fn receive(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
    ) -> Result<Option<Received>> {
        let Some((from, n)) = port.try_recv_from(self.rx).map_err(transport)? else {
            return Ok(None);
        };
        let stale = Ok(Some(Received::Event(Notice::Stale)));
        if Some(from) != self.peer && self.pending.is_none_or(|(p, _)| p != from) {
            return stale;
        }
        let bytes = self.rx.get(..n).ok_or(Fault::Length)?;
        let (header, _) = Header::parse(bytes).map_err(inbound)?;
        if self
            .pending
            .is_some_and(|(peer, req)| peer == from && header.matches(req))
        {
            return Ok(Some(Received::Reply(n)));
        }
        if Some(from) != self.peer || header.kind != Kind::Indication {
            return stale;
        }
        let msg = Message::parse(bytes).map_err(inbound)?;
        let notice = match Indication::parse(msg) {
            Ok(event) => self.events.observe(self.msa, event)?,
            Err(ServiceError::Unexpected(header)) => Notice::Unknown(header.id),
            Err(error) => return Err(inbound(error)),
        };
        Ok(Some(Received::Event(notice)))
    }
    fn next_event(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
    ) -> Result<Option<Notice>> {
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        match self.receive(port)? {
            Some(Received::Event(event)) => Ok(Some(event)),
            Some(Received::Reply(_)) => Err(Fault::Response.into()),
            None => Ok(None),
        }
    }
    fn prepare(&mut self, command: Command<'_>) -> Result<(Address, Header, usize)> {
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        let mut peer = self.peer.ok_or(STATE)?;
        let (header, n) = match command {
            Command::Wlan(req) => {
                let header = self.sequence.request(req.id());
                (header, req.write(self.tx, header.transaction))
            }
            Command::Configure(config) => {
                let header = self.sequence.request(wlfw::id::WLAN_CFG);
                (header, config.write(self.tx, header.transaction))
            }
            Command::Mac(addr) => {
                peer = addr;
                let header = self.sequence.request(dms::GET_MAC_ADDRESS);
                (header, dms::Device::Wlan.write(self.tx, header.transaction))
            }
        };
        Ok((peer, header, n.map_err(outbound)?))
    }
    async fn exchange(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        command: Command<'_>,
        timeouts: &Timeouts,
    ) -> Result<usize> {
        let (peer, header, n) = self.prepare(command)?;
        wait::until(h, Wait::Send, timeouts.send, || {
            match port.try_send_to(peer, &self.tx[..n]).map_err(transport) {
                Ok(true) => Some(Ok(())),
                Ok(false) => match self.next_event(port) {
                    Err(e) => Some(Err(e)),
                    Ok(Some(Notice::Restart)) => Some(Err(Error::Device(Fault::Restart))),
                    Ok(_) => None,
                },
                Err(e) => {
                    // The queue producer can become visible before the
                    // mailbox write fails. Preserve this command through
                    // teardown as for a lost acknowledgement.
                    self.pending = Some((peer, header));
                    Some(Err(e))
                }
            }
        })
        .await??;
        // From this point the remote may execute the command. Clear only
        // after schema validation or an explicit superseding teardown.
        self.pending = Some((peer, header));
        let bound = if header.id == wlfw::id::WLAN_MODE {
            timeouts.mode
        } else {
            timeouts.reply
        };
        wait::until(h, Wait::Reply(header.id), bound, || {
            match self.receive(port) {
                Ok(Some(Received::Reply(n))) => Some(Ok(n)),
                Ok(Some(Received::Event(Notice::Restart))) => {
                    Some(Err(Error::Device(Fault::Restart)))
                }
                Ok(_) => None,
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
}

impl<const N: usize> Controller<'_, N> {
    fn monitor<T>(&mut self, h: &(impl Diag + ?Sized), result: Result<T>) -> Result<T> {
        match &result {
            Err(Error::Gone) => self.removed(h),
            Err(Error::Device(Fault::Restart)) => enter(h, &mut self.state, State::Restart),
            Err(Error::Device(Fault::Overflow)) => enter(h, &mut self.state, State::Failed),
            _ => {}
        }
        result
    }
    /// Boot generation retained from startup, when reported by the
    /// underlying transport. Reset only after remote isolation.
    #[must_use]
    pub const fn generation(&self) -> Option<u64> {
        self.link.transport.generation()
    }
    /// Validate a fresh socket lease before using cached service or
    /// firmware state. A changed generation retires the controller,
    /// preserving resources until [`Self::after_reset`]. Independently
    /// report service withdrawal within a boot via [`Self::removed`].
    pub fn check_transport(
        &mut self,
        port: &(impl Datagram<Address = Address> + ?Sized),
        h: &(impl Diag + ?Sized),
    ) -> Result<()> {
        if self.state == State::Removed {
            return Err(Error::Gone);
        }
        if self.link.peer.is_none() {
            return Err(STATE);
        }
        if !self.link.transport.bind(port.generation()) {
            self.removed(h);
            return Err(Error::Gone);
        }
        Ok(())
    }
    pub(crate) fn require_on(
        &mut self,
        port: &(impl Datagram<Address = Address> + ?Sized),
        h: &(impl Diag + ?Sized),
        states: &[State],
    ) -> Result<()> {
        self.check_transport(port, h)?;
        self.require(states)
    }
    /// Receive one asynchronous notice. Call from serialized work after
    /// a transport notification or between command transactions.
    #[inline]
    pub fn pump(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Diag + ?Sized),
    ) -> Result<Option<Notice>> {
        self.check_transport(port, h)?;
        let result = self.link.next_event(port);
        let event = self.monitor(h, result)?;
        if event == Some(Notice::Restart) {
            enter(h, &mut self.state, State::Restart);
        }
        Ok(event)
    }
    pub(crate) async fn call(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        command: Command<'_>,
    ) -> Result<Reply<'_>> {
        let result = self
            .link
            .exchange(port, h, command, &self.cfg.timeouts)
            .await;
        let n = self.monitor(h, result)?;
        let msg = Message::parse(&self.link.rx[..n]).map_err(inbound)?;
        let response = Response::parse(msg).map_err(inbound)?;
        self.link.pending = None;
        if !response.status.is_ok() {
            return Err(Fault::Rejected(msg.header.id, response.status.error).into());
        }
        Ok(response.reply)
    }
    pub(crate) async fn request(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        req: &Request<'_>,
    ) -> Result<Reply<'_>> {
        self.call(port, h, Command::Wlan(req)).await
    }
    pub(crate) async fn query_mac(
        &mut self,
        port: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        dms: Address,
    ) -> Result<dms::MacAddress<'_>> {
        let result = self
            .link
            .exchange(port, h, Command::Mac(dms), &self.cfg.timeouts)
            .await;
        let n = self.monitor(h, result)?;
        let msg = Message::parse(&self.link.rx[..n]).map_err(inbound)?;
        let address = dms::MacAddress::parse(msg).map_err(inbound)?;
        self.link.pending = None;
        Ok(address)
    }
}
