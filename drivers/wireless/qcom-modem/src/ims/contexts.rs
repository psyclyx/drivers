//! IMS data connection manager. An accepted activation still needs a
//! matching context indication. Close every confirmed context before
//! releasing a live service endpoint.
use crate::{
    Endpoint, Result, Timeouts,
    controller::private::{Operation, Service},
    error::{CONFIG, CONFLICT, MISMATCH, STATE},
};
use hw::Bound;
use qmi::{
    Header, Kind, Message, ServiceError, ServiceResult, imsdcm as dcm,
    radio::{Failure, Method, Notice},
};
/// A confirmed packet context. The address is provided only in the
/// indication. The host manages all routing, naming and network policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Context {
    /// Modem-assigned context identifier.
    pub id: u8,
    /// IMS instance, when supplied.
    pub instance: Option<u32>,
    /// Request number, when supplied.
    pub sequence: Option<u32>,
    /// IP family selector.
    pub family: u32,
}
impl Context {
    /// Release this exact context.
    pub const fn close(self) -> dcm::Close {
        dcm::Close {
            id: self.id,
            instance: self.instance,
        }
    }
    fn matches(self, key: dcm::Close) -> bool {
        self.id == key.id && self.instance == key.instance
    }
}
/// Incomplete context activation. Either half can arrive first.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Activation {
    /// Assigned identifier when reported.
    pub id: Option<u8>,
    /// IMS instance when supplied.
    pub instance: Option<u32>,
    /// Host sequence number when supplied.
    pub sequence: Option<u32>,
    /// Requested IP family.
    pub family: u32,
    /// Successful direct response received.
    pub accepted: bool,
    /// Context indication received.
    pub notified: bool,
}
fn compatible<T: Copy + Eq>(a: Option<T>, b: Option<T>) -> bool {
    a.is_none() || b.is_none() || a == b
}
impl Activation {
    fn merge(&mut self, id: Option<u8>, sequence: Option<u32>, instance: Option<u32>) -> bool {
        if !compatible(self.id, id)
            || !compatible(self.sequence, sequence)
            || !compatible(self.instance, instance)
        {
            return false;
        }
        self.id = self.id.or(id);
        self.sequence = self.sequence.or(sequence);
        self.instance = self.instance.or(instance);
        true
    }
    fn context(self) -> Option<Context> {
        Some(Context {
            id: self.id?,
            instance: self.instance,
            sequence: self.sequence,
            family: self.family,
        })
    }
}
/// Activation notifications.
#[derive(Clone, Copy)]
pub enum ContextEvent<'a> {
    /// Address and identity. An early indication is provisional until
    /// the corresponding command succeeds.
    Activated(dcm::Context<'a>),
    /// Duplicate or unrelated activation.
    Stale(dcm::Context<'a>),
    /// Other notification or stale reply.
    Other(Header),
}
/// IMS data connection manager with room for `N` contexts.
pub struct Contexts<const N: usize = 8> {
    table: [Option<Context>; N],
    pending: Option<Activation>,
    staged: Option<Activation>,
    closing: Option<dcm::Close>,
}
impl<const N: usize> Default for Contexts<N> {
    fn default() -> Self {
        Self {
            table: [None; N],
            pending: None,
            staged: None,
            closing: None,
        }
    }
}
impl<const N: usize> Contexts<N> {
    /// Confirmed contexts, including a pending release until acknowledged.
    pub fn active(&self) -> impl Iterator<Item = Context> + '_ {
        self.table.iter().copied().flatten()
    }
    /// Pending activation, including an early indication or a late response.
    pub const fn pending(&self) -> Option<Activation> {
        self.pending
    }
    fn position(&self, key: dcm::Close) -> Option<usize> {
        self.table
            .iter()
            .position(|slot| slot.is_some_and(|v| v.matches(key)))
    }
    fn advance(&mut self, next: Activation) -> Result<()> {
        if let Some(c) = next.context() {
            if self.position(c.close()).is_some() {
                return Err(CONFLICT);
            }
            if next.notified && next.accepted {
                let slot = self
                    .table
                    .iter_mut()
                    .find(|slot| slot.is_none())
                    .ok_or(CONFLICT)?;
                *slot = Some(c);
                self.pending = None;
                return Ok(());
            }
        }
        self.pending = Some(next);
        Ok(())
    }
}
impl<const N: usize> Endpoint for Contexts<N> {
    const SERVICE: u32 = dcm::SERVICE;
    type Event<'a> = ContextEvent<'a>;
}
impl<const N: usize> Service for Contexts<N> {
    fn reset(&mut self) {
        *self = Self::default();
    }
    fn active(&self) -> bool {
        self.table.iter().any(Option::is_some)
    }
    fn draining(&self, t: Timeouts) -> Option<Bound> {
        self.pending.map(|_| t.control)
    }
    fn allows(&self, _: u16) -> bool {
        self.pending.is_none()
    }
    fn cancelled(&mut self, _: u16) {
        self.staged = None;
        self.closing = None;
    }
    fn sent(&mut self, request: Header) {
        if request.id == dcm::Activate::ID {
            self.pending = self.staged.take();
        }
    }
    fn rejected(&mut self, id: u16, _: Failure<'_>) -> Result<()> {
        self.closing = None;
        if id == dcm::Activate::ID && self.pending.take().is_some_and(|v| v.notified) {
            return Err(CONFLICT);
        }
        Ok(())
    }
    fn observe(
        &mut self,
        msg: Message<'_>,
        _: Option<Header>,
        notify: &mut impl FnMut(ContextEvent<'_>),
    ) -> ServiceResult<()> {
        if msg.header.kind != Kind::Indication || msg.header.id != dcm::Activated::ID {
            notify(ContextEvent::Other(msg.header));
            return Ok(());
        }
        let v = dcm::Activated.read(msg)?;
        let Some(mut next) = self.pending else {
            notify(ContextEvent::Stale(v));
            return Ok(());
        };
        if next.notified || !next.merge(Some(v.id), v.sequence, v.instance) {
            notify(ContextEvent::Stale(v));
            return Ok(());
        }
        if v.address.is_some_and(|a| a.family != next.family) {
            return Err(ServiceError::Value(17));
        }
        next.notified = true;
        self.advance(next).map_err(|_| ServiceError::Value(1))?;
        notify(ContextEvent::Activated(v));
        Ok(())
    }
}
impl<const N: usize> Operation<Contexts<N>> for dcm::Activate {
    fn prepare(d: &mut Contexts<N>, v: dcm::Request<'_>) -> Result<()> {
        if !matches!(v.connection.family, dcm::IPV4 | dcm::IPV6) {
            return Err(CONFIG);
        }
        if d.table.iter().all(Option::is_some) {
            return Err(STATE);
        }
        d.staged = Some(Activation {
            id: None,
            instance: v.instance,
            sequence: v.sequence,
            family: v.connection.family,
            accepted: false,
            notified: false,
        });
        Ok(())
    }
    fn commit(d: &mut Contexts<N>, v: &dcm::Pending) -> Result<()> {
        let mut next = d.pending.ok_or(MISMATCH)?;
        if !next.merge(v.id, v.sequence, v.instance) {
            return Err(CONFLICT);
        }
        next.accepted = true;
        d.advance(next)
    }
}
impl<const N: usize> Operation<Contexts<N>> for dcm::Deactivate {
    fn prepare(d: &mut Contexts<N>, v: dcm::Close) -> Result<()> {
        d.position(v).ok_or(STATE)?;
        d.closing = Some(v);
        Ok(())
    }
    fn commit(d: &mut Contexts<N>, v: &dcm::Closed) -> Result<()> {
        let key = d.closing.take().ok_or(MISMATCH)?;
        if !compatible(Some(key.id), v.id) || !compatible(key.instance, v.instance) {
            return Err(MISMATCH);
        }
        let i = d.position(key).ok_or(CONFLICT)?;
        d.table[i] = None;
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
fn context_correlation_never_replaces_an_observed_field() {
    let initial = Activation {
        id: kani::any(),
        sequence: kani::any(),
        instance: kani::any(),
        family: 0,
        accepted: false,
        notified: false,
    };
    let mut v = initial;
    let id = kani::any();
    let sequence = kani::any();
    let instance = kani::any();
    if v.merge(id, sequence, instance) {
        assert_eq!(v.id, initial.id.or(id));
        assert_eq!(v.id, id.or(initial.id));
        assert_eq!(v.sequence, initial.sequence.or(sequence));
        assert_eq!(v.sequence, sequence.or(initial.sequence));
        assert_eq!(v.instance, initial.instance.or(instance));
        assert_eq!(v.instance, instance.or(initial.instance));
    } else {
        assert_eq!(v, initial);
    }
}
