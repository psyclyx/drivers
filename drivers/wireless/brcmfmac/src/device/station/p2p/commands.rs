//! Discovery and group operations on the normal WLC control ring.
//! linux: `wl_cfgp2p.c` wl_cfgp2p_ifadd, wl_cfgp2p_ifchange,
//! wl_cfgp2p_ifdisable, wl_cfgp2p_ifdel, wl_cfgp2p_ifidx and
//! wl_cfgp2p_del_p2p_disc_if. `wl_cfg80211.c` permits an ADD
//! notification while a role update is outstanding.
use super::{
    Binding, Completion, Fault, Invalid, Mode, Operation, Pending, Port, Request, Result, Role,
    Signal, State, Wlc, code, enter, index, p2p, vif,
};
use hw::{DmaBuffer, Hal, Mmio};

impl Pending {
    pub(super) fn observe(&mut self, signal: Signal) {
        if self.signal.is_some() {
            return;
        }
        let matched = match signal {
            Signal::Delivery(_) | Signal::Incoming(_) => false,
            Signal::Down { interface, bss } => {
                matches!(self.op,Operation::Disable(_,group) if group.interface==interface && group.bss==bss)
            }
            Signal::Interface(notice) => {
                let c = notice.change();
                let same = |g: Binding| {
                    g.address == notice.address() && g.interface == c.interface && g.bss == c.bss
                };
                match self.op {
                    Operation::Add(_, address, role) => {
                        c.operation == 1 && address == notice.address() && c.role == role.event()
                    }
                    Operation::Change(_, group, role) => {
                        matches!(c.operation, 1 | 3) && same(group) && c.role == role.event()
                    }
                    Operation::Delete(_, group) => {
                        c.operation == 2 && same(group) && c.role == group.role.event()
                    }
                    _ => false,
                }
            }
        };
        if matched {
            self.signal = Some(signal);
        }
    }
}
impl Operation {
    fn event(self) -> bool {
        matches!(
            self,
            Self::Add(..) | Self::Change(..) | Self::Disable(..) | Self::Delete(..)
        )
    }
}

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, N: FnMut(Completion) -> Option<Signal>>
    Port<'_, '_, '_, M, B, D, N>
{
    fn no_flows(&self, group: Binding) -> Result<()> {
        if self
            .device
            .flows
            .iter()
            .any(|f| f.key().is_some_and(|k| k.interface == group.interface))
        {
            return Err(Invalid::Busy.into());
        }
        Ok(())
    }
    fn live(&self, index: usize) -> Result<Binding> {
        let g = self.direct.group(index)?;
        if g.disabled {
            return Err(Invalid::State.into());
        }
        Ok(g)
    }
    fn owner(&self, index: usize) -> Result<Binding> {
        let g = self.live(index)?;
        if g.role == Role::Client {
            return Err(Invalid::State.into());
        }
        Ok(g)
    }
    fn submit(
        &mut self,
        h: &(impl Hal + ?Sized),
        interface: u8,
        op: Operation,
        cmd: Wlc<'_>,
    ) -> Result<(u16, Pending)> {
        if op.event() {
            self.device
                .require_event(if matches!(op, Operation::Disable(..)) {
                    0
                } else {
                    5
                })?;
        }
        let mut session = self.control.session(self.device, h, interface, |_| {});
        let bytes = if matches!(op, Operation::Verify(_)) {
            20
        } else {
            0
        };
        let tx = session.begin(cmd, bytes)?;
        Ok((
            tx,
            Pending {
                op,
                interface,
                signal: None,
            },
        ))
    }
    fn prepare(
        &mut self,
        h: &(impl Hal + ?Sized),
        request: Request<'_>,
        scratch: &mut [u8],
    ) -> Result<(u16, Pending)> {
        let bss = u32::from(self.bss()?);
        match request {
            Request::Mode(mode) => self.submit(
                h,
                0,
                Operation::Mode(mode),
                Wlc::set("p2p_state", &mode.encode()?).indexed(bss),
            ),
            Request::Search(search) => {
                if self.direct.mode != Mode::Discovery(search.phase) {
                    return Err(Invalid::State.into());
                }
                let n = search.encode(scratch)?;
                self.submit(
                    h,
                    0,
                    Operation::Search(
                        (search.action != crate::wire::wl::scan::Action::Abort)
                            .then_some(search.sync),
                    ),
                    Wlc::set("p2p_scan", &scratch[..n]).indexed(bss),
                )
            }
            Request::Respond(on) => self.submit(
                h,
                0,
                Operation::Command,
                Wlc::set("p2p_resp_ap_chn", &u32::from(on).to_le_bytes()),
            ),
            Request::Element { slot, element, add } => {
                let (interface, cfg) = if let Some(i) = slot {
                    let g = self.live(i)?;
                    (g.interface, u32::from(g.bss))
                } else {
                    (0, bss)
                };
                let n = element.encode(scratch, add)?;
                self.submit(
                    h,
                    interface,
                    Operation::Command,
                    Wlc::set("vndr_ie", &scratch[..n]).indexed(cfg),
                )
            }
            Request::Add {
                slot,
                address,
                config,
            } => {
                if self.direct.groups.get(slot).is_none_or(|s| s.0.is_some())
                    || address == self.direct.address
                    || self
                        .direct
                        .groups
                        .iter()
                        .any(|s| s.0.is_some_and(|g| g.address == address))
                {
                    return Err(Invalid::State.into());
                }
                self.submit(
                    h,
                    0,
                    Operation::Add(slot, address, config.role),
                    Wlc::set("p2p_ifadd", &config.encode(address, false)?),
                )
            }
            Request::Change(i, config) => {
                let g = self.live(i)?;
                self.no_flows(g)?;
                self.submit(
                    h,
                    g.interface,
                    Operation::Change(i, g, config.role),
                    Wlc::set("p2p_ifupd", &config.encode(g.address, true)?),
                )
            }
            Request::Verify(i) => {
                let g = self.direct.group(i)?;
                self.submit(h, 0, Operation::Verify(g), Wlc::get("p2p_if", &g.address.0))
            }
            Request::Absence(i, schedule) => {
                let g = self.owner(i)?;
                let mut bytes = [0; 20];
                let n = schedule.encode(&mut bytes)?;
                self.submit(
                    h,
                    g.interface,
                    Operation::Command,
                    Wlc::set("p2p_noa", &bytes[..n]),
                )
            }
            Request::Opportunistic(i, window) => {
                let g = self.owner(i)?;
                self.submit(
                    h,
                    g.interface,
                    Operation::Command,
                    Wlc::set("p2p_ops", &p2p::opportunistic(window)?),
                )
            }
            Request::Disable(i) => {
                let g = self.owner(i)?;
                self.no_flows(g)?;
                self.submit(
                    h,
                    0,
                    Operation::Disable(i, g),
                    Wlc::set("p2p_ifdis", &g.address.0),
                )
            }
            Request::Delete(i) => {
                let g = self.direct.group(i)?;
                self.no_flows(g)?;
                self.submit(
                    h,
                    0,
                    Operation::Delete(i, g),
                    Wlc::set("p2p_ifdel", &g.address.0),
                )
            }
        }
    }
    /// Publish a discovery or group request. Supply scratch storage for
    /// [`Request::Search`] and [`Request::Element`] only. It is available
    /// for reuse immediately. Before group changes, stop traffic, remove
    /// existing flow rings and prepost event buffers.
    pub fn begin(
        &mut self,
        h: &(impl Hal + ?Sized),
        request: Request<'_>,
        scratch: &mut [u8],
    ) -> Result<()> {
        self.ready()?;
        if self.direct.air.busy() || self.device.command().is_some() || self.control.pending() {
            return Err(Invalid::Busy.into());
        }
        let (transaction, pending) = self.prepare(h, request, scratch)?;
        self.device.direct = super::Lease::Pending;
        if matches!(pending.op, Operation::Search(_)) {
            // A replacement invalidates prior observations even if
            // firmware subsequently declines the new request.
            self.direct.air.scan = None;
        }
        self.direct.pending = Some(pending);
        self.direct.transaction = Some(transaction);
        enter(h, &mut self.direct.state, State::Changing);
        Ok(())
    }
    fn commit(&mut self) -> Result<()> {
        let p = self.direct.pending.as_ref().ok_or(Invalid::State)?;
        let (i, binding) = match p.op {
            Operation::Add(i, address, role) => {
                let Some(Signal::Interface(notice)) = p.signal else {
                    return Err(Invalid::State.into());
                };
                let change = notice.change();
                self.device.interface(change.interface)?;
                if self.direct.bss == Some(change.bss)
                    || self.direct.groups.iter().any(|s| {
                        s.0.is_some_and(|g| g.bss == change.bss || g.interface == change.interface)
                    })
                {
                    return Err(Invalid::Event.into());
                }
                (
                    i,
                    Some(Binding {
                        address,
                        role,
                        interface: change.interface,
                        bss: change.bss,
                        disabled: false,
                    }),
                )
            }
            Operation::Change(i, g, role) => (i, Some(Binding { role, ..g })),
            Operation::Disable(i, g) => (
                i,
                Some(Binding {
                    disabled: true,
                    ..g
                }),
            ),
            Operation::Delete(i, _) => (i, None),
            Operation::Search(sync) => {
                self.direct.air.scan = sync;
                return Ok(());
            }
            Operation::Mode(mode) => {
                self.direct.mode = mode;
                return Ok(());
            }
            Operation::Command | Operation::Verify(_) => return Ok(()),
        };
        self.direct.groups[i].0 = binding;
        Ok(())
    }
    /// Drain a negotiation and its TX and radio-release notifications,
    /// or drain a group command and wait for the required IF or
    /// link-down event. Events arriving before the reply survive a
    /// timeout or cancellation. A firmware rejection leaves the prior
    /// group intact. An invalid confirmed index requires radio reset.
    pub async fn finish(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.check_owner()?;
        if self.direct.air.busy() {
            return self.finish_action(h).await;
        }
        let p = self.direct.pending.as_ref().ok_or(Invalid::State)?;
        let op = p.op;
        if self.direct.transaction.is_some() {
            let mut out = [0; 20];
            let result = self.reply(h, p.interface, &mut out).await;
            if self.direct.transaction.is_some() {
                return result.map(|_| ());
            }
            if result.is_err() || matches!(op, Operation::Verify(_)) {
                self.device.direct = super::Lease::Active;
                self.direct.pending = None;
                enter(h, &mut self.direct.state, State::Ready);
                let n = result?;
                if let Operation::Verify(g) = op {
                    let idx = index([out[0], out[1], out[2], out[3]], n.min(4))?;
                    if idx != g.bss {
                        return Err(Fault::Response {
                            code: code::GET_VAR,
                        }
                        .into());
                    }
                }
                return Ok(());
            }
        }
        let p = self.direct.pending.as_mut().ok_or(Invalid::State)?;
        if op.event() && p.signal.is_none() {
            vif::wait(self.device, h, self.direct.bound, |c| {
                if let Some(signal) = (self.notify)(c) {
                    p.observe(signal);
                }
                p.signal.is_some()
            })
            .await?;
        }
        self.commit()?;
        self.device.direct = super::Lease::Active;
        self.direct.pending = None;
        enter(h, &mut self.direct.state, State::Ready);
        Ok(())
    }
}
