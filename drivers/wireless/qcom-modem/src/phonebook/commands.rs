//! PBM publication and response validation.
use super::{CONFIG, Empty, Error, Fault, MISMATCH, Operation, Phonebook, Result, pbm, r, width};
impl<const N: usize> Operation<Phonebook<N>> for pbm::Register {
    fn prepare(d: &mut Phonebook<N>, v: pbm::Registration) -> Result<()> {
        d.requested = v.mask;
        Ok(())
    }
    fn commit(d: &mut Phonebook<N>, v: &pbm::Registered) -> Result<()> {
        d.mask = v.mask.unwrap_or(d.requested);
        Ok(())
    }
}
impl<const N: usize> Operation<Phonebook<N>> for r::Bind {
    fn prepare(d: &mut Phonebook<N>, v: r::Subscription) -> Result<()> {
        if v.subscription.is_some_and(|index| index > 2) {
            return Err(CONFIG);
        }
        d.index = v.subscription;
        Ok(())
    }
    fn commit(d: &mut Phonebook<N>, _: &Empty) -> Result<()> {
        *d = Phonebook {
            binding: d.index,
            ..Default::default()
        };
        Ok(())
    }
}
impl<const N: usize> Operation<Phonebook<N>> for r::GetSubscription {
    fn commit(d: &mut Phonebook<N>, v: &r::Subscription) -> Result<()> {
        if d.binding != v.subscription {
            *d = Phonebook {
                binding: v.subscription,
                ..Default::default()
            };
        }
        Ok(())
    }
}
impl<const N: usize> Operation<Phonebook<N>> for r::Read {
    fn prepare(d: &mut Phonebook<N>, v: r::Range) -> Result<()> {
        let span = v.span;
        if span.first > span.last || !span.phonebook.kind.is_power_of_two() {
            return Err(CONFIG);
        }
        if width(span) as usize > N.saturating_mul(8) {
            return Err(crate::Error::Invalid(crate::Invalid::Storage));
        }
        d.staged = Some(span);
        Ok(())
    }
    fn commit(d: &mut Phonebook<N>, v: &r::Count) -> Result<()> {
        d.progress.as_mut().ok_or(MISMATCH)?.count(v.count)
    }
}
impl<const N: usize> Operation<Phonebook<N>> for r::GetState {
    fn prepare(d: &mut Phonebook<N>, v: pbm::Query) -> Result<()> {
        d.query = Some(v.phonebook);
        Ok(())
    }
    fn commit(d: &mut Phonebook<N>, v: &r::State) -> Result<()> {
        let target = d.query.take().ok_or(MISMATCH)?;
        if let Some(s) = v.status {
            if s.phonebook != target {
                return Err(MISMATCH);
            }
            if !d.changed {
                d.status(target, Some(s.value == 0));
            }
        }
        Ok(())
    }
}
impl<const N: usize> Operation<Phonebook<N>> for pbm::GetCapabilities {
    fn prepare(d: &mut Phonebook<N>, v: pbm::Query) -> Result<()> {
        d.query = Some(v.phonebook);
        Ok(())
    }
    fn commit(d: &mut Phonebook<N>, v: &pbm::Capabilities) -> Result<()> {
        let target = d.query.take().ok_or(MISMATCH)?;
        if let Some(b) = v.basic
            && (b.session != target.session
                || b.capacity.kind != target.kind
                || b.capacity.used > b.capacity.max)
        {
            return Err(Error::Device(Fault::Mismatch));
        }
        Ok(())
    }
}
impl<const N: usize> Operation<Phonebook<N>> for r::SetGroup {
    fn prepare(_: &mut Phonebook<N>, v: r::ChangeGroup<'_>) -> Result<()> {
        if !(1..=3).contains(&v.edit.operation) {
            return Err(CONFIG);
        }
        Ok(())
    }
}
impl<const N: usize> Operation<Phonebook<N>> for r::SetLabel {
    fn prepare(_: &mut Phonebook<N>, v: r::ChangeLabel<'_>) -> Result<()> {
        if v.edit.is_none_or(|edit| edit.operation > 2) {
            return Err(CONFIG);
        }
        Ok(())
    }
}
macro_rules! commands {
    ($($m:ty),+ $(,)?) => {
        $(impl<const N:usize> Operation<Phonebook<N>> for $m {})+
    }
}
commands!(
    pbm::GetAll,
    pbm::GetEmergency,
    r::WriteRecord,
    r::Delete,
    r::Find,
    r::Next,
    r::NextFree,
    r::GetGroups,
    r::GetLabels
);
