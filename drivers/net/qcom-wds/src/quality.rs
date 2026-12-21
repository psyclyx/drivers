//! QoS capability and per-flow tracking for a MAP client.
use crate::{
    Event, Map, Result, State,
    controller::private::{Operation, Service},
    error::{CONFIG, STATE},
};
use hw::{Diag, lifecycle::enter};
use qmi::{
    Header, Kind, Message, ServiceResult, qos,
    radio::{Bind, Notice},
};

/// One watched flow ID. Supply a unique ID for each caller-owned slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Flow {
    id: u32,
    status: Option<u8>,
}
impl Flow {
    /// Begin observing one flow.
    pub const fn new(id: u32) -> Self {
        Self { id, status: None }
    }
    /// Quality of service flow identifier.
    pub const fn id(&self) -> u32 {
        self.id
    }
    /// Last report, including suspension and deletion.
    pub const fn status(&self) -> Option<u8> {
        self.status
    }
    /// Whether the last report indicated an active flow.
    pub const fn active(&self) -> bool {
        matches!(self.status, Some(1))
    }
}

/// QoS state for one endpoint. Unwatched notifications are still delivered.
pub struct Quality<'a> {
    state: State,
    map: Map,
    subscription: Option<u32>,
    flows: &'a mut [Flow],
    supported: Option<bool>,
    query: u32,
    changed: bool,
    network_changed: bool,
}
impl<'a> Quality<'a> {
    /// Validate caller-selected flow IDs and clear any stale observations.
    pub fn new(map: Map, subscription: Option<u32>, flows: &'a mut [Flow]) -> Result<Self> {
        map.validate()?;
        for (i, v) in flows.iter().enumerate() {
            if flows[..i].iter().any(|p| p.id == v.id) {
                return Err(CONFIG);
            }
        }
        let mut d = Self {
            state: State::Attached,
            map,
            subscription,
            flows,
            supported: None,
            query: 0,
            changed: false,
            network_changed: false,
        };
        d.forget();
        Ok(d)
    }
    /// Current support reported by the serving network.
    pub const fn supported(&self) -> Option<bool> {
        self.supported
    }
    /// Look up one watched flow.
    pub fn flow(&self, id: u32) -> Option<Flow> {
        self.flows.iter().find(|v| v.id == id).copied()
    }
    fn support(&mut self, value: bool) {
        self.supported = Some(value);
        if !value {
            for f in self.flows.iter_mut() {
                f.status = None;
            }
        }
    }
    fn update(&mut self, id: u32, status: u8) {
        if self.supported != Some(false)
            && let Some(v) = self.flows.iter_mut().find(|f| f.id == id)
        {
            v.status = Some(status);
        }
    }
}
impl Service for Quality<'_> {
    const SERVICE: u32 = qos::SERVICE;
    fn state(&self) -> State {
        self.state
    }
    fn set<H: Diag + ?Sized>(&mut self, h: &H, value: State) {
        enter(h, &mut self.state, value);
    }
    fn forget(&mut self) {
        self.support(false);
        self.supported = None;
        self.published();
    }
    fn published(&mut self) {
        self.changed = false;
        self.network_changed = false;
    }
    fn observe<H: Diag + ?Sized>(
        &mut self,
        _: &H,
        msg: Message<'_>,
        _: Option<Header>,
        notice: &mut impl FnMut(Event<'_>),
    ) -> ServiceResult<()> {
        if msg.header.kind != Kind::Indication {
            notice(Event::Other(msg));
            return Ok(());
        }
        notice(match msg.header.id {
            qos::Changed::ID => {
                let v = qos::Changed.read(msg)?.change;
                self.changed |= v.id == self.query;
                self.update(v.id, v.status);
                Event::Flow(v)
            }
            qos::NetworkChanged::ID => {
                let v = qos::NetworkChanged.read(msg)?.supported;
                self.support(v);
                self.network_changed = true;
                Event::Network(v)
            }
            _ => Event::Other(msg),
        });
        Ok(())
    }
}
impl Operation<Quality<'_>> for qos::BindSubscription {
    fn check(d: &Quality<'_>, input: Bind) -> Result<()> {
        if d.state != State::Attached {
            return Err(STATE);
        }
        if d.subscription != Some(input.subscription) {
            return Err(CONFIG);
        }
        Ok(())
    }
    fn commit<H: Diag + ?Sized>(d: &mut Quality<'_>, h: &H, _: &Self::Output<'_>) -> Result<()> {
        d.set(h, State::Selected);
        Ok(())
    }
}
impl Operation<Quality<'_>> for qos::BindMux {
    fn check(d: &Quality<'_>, input: qos::Mux) -> Result<()> {
        let state = if d.subscription.is_some() {
            State::Selected
        } else {
            State::Attached
        };
        if d.state != state {
            return Err(STATE);
        }
        if input.endpoint != Some(d.map.endpoint) || input.mux != Some(d.map.mux) {
            return Err(CONFIG);
        }
        Ok(())
    }
    fn commit<H: Diag + ?Sized>(d: &mut Quality<'_>, h: &H, _: &Self::Output<'_>) -> Result<()> {
        d.set(h, State::Ready);
        Ok(())
    }
}
impl Operation<Quality<'_>> for qos::GetFlow {
    fn check(d: &Quality<'_>, _: qos::Flow) -> Result<()> {
        if d.state != State::Ready {
            return Err(STATE);
        }
        Ok(())
    }
    fn queued(d: &mut Quality<'_>, input: qos::Flow) {
        d.query = input.id;
    }
    fn commit<H: Diag + ?Sized>(d: &mut Quality<'_>, _: &H, r: &qos::Status) -> Result<()> {
        if !d.changed && !d.network_changed {
            d.update(d.query, r.status);
        }
        Ok(())
    }
}
impl Operation<Quality<'_>> for qos::GetNetwork {
    fn commit<H: Diag + ?Sized>(d: &mut Quality<'_>, _: &H, r: &qos::Network) -> Result<()> {
        if !d.network_changed {
            d.support(r.supported);
        }
        Ok(())
    }
}
impl Operation<Quality<'_>> for qos::Reset {
    fn commit<H: Diag + ?Sized>(d: &mut Quality<'_>, h: &H, _: &Self::Output<'_>) -> Result<()> {
        d.forget();
        d.set(h, State::Attached);
        Ok(())
    }
}
impl Operation<Quality<'_>> for qos::GetSubscription {}
