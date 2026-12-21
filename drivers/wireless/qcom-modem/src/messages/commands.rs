//! Transmission and acknowledgement publication rules.
use super::{Messages, Submission};
use crate::{
    Key, Result,
    controller::private::{Operation, Service},
    error::{CONFIG, CONFLICT, STATE},
};
use qmi::{
    Status,
    radio::{Empty, Method},
    wms::{self, extended as sms},
};
fn pdu(v: wms::Pdu<'_>) -> Result<()> {
    if v.data.0.is_empty()
        || !matches!(
            v.format,
            wms::CDMA | wms::POINT_TO_POINT | wms::BROADCAST | wms::WAITING
        )
    {
        return Err(CONFIG);
    }
    Ok(())
}
impl<const N: usize> Operation<Messages<N>> for wms::Reset {
    fn commit(d: &mut Messages<N>, _: &Empty) -> Result<()> {
        if d.active() {
            return Err(CONFLICT);
        }
        d.reset();
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for wms::Configure {
    fn prepare(d: &mut Messages<N>, v: wms::Reports) -> Result<()> {
        d.next_reports = v;
        Ok(())
    }
    fn commit(d: &mut Messages<N>, _: &Empty) -> Result<()> {
        merge!(d.reports, d.next_reports; enabled, control, waiting);
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for wms::Register {
    fn prepare(d: &mut Messages<N>, v: wms::Registration) -> Result<()> {
        d.next_selection = v;
        Ok(())
    }
    fn commit(d: &mut Messages<N>, _: &Empty) -> Result<()> {
        merge!(d.selected, d.next_selection; layer, transport, calls, ready, channels);
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for wms::Submit {
    fn prepare(_: &mut Messages<N>, v: wms::Send<'_>) -> Result<()> {
        pdu(v.pdu)
    }
    fn commit(d: &mut Messages<N>, v: &wms::Submitted) -> Result<()> {
        d.last = Some(Submission {
            status: Status::OK,
            id: Some(v.id),
            details: wms::Failure::default(),
        });
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for wms::Write {
    fn prepare(_: &mut Messages<N>, v: wms::Save<'_>) -> Result<()> {
        pdu(v.message.pdu)
    }
}
impl<const N: usize> Operation<Messages<N>> for wms::SendStored {
    fn commit(d: &mut Messages<N>, v: &wms::Result) -> Result<()> {
        d.last = Some(Submission::from_stored(Status::OK, *v));
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for wms::Acknowledge {
    fn prepare(d: &mut Messages<N>, v: wms::Ack) -> Result<()> {
        if d.ack.is_some() {
            return Err(STATE);
        }
        d.ack = Some(d.check(v)?);
        Ok(())
    }
    fn commit(d: &mut Messages<N>, v: &wms::Acknowledged) -> Result<()> {
        let ticket = d.ack.take().ok_or(STATE)?;
        d.acknowledge(ticket, Status::OK, v.failure);
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for sms::Submit {
    fn prepare(d: &mut Messages<N>, v: sms::Submission<'_>) -> Result<()> {
        pdu(v.pdu)?;
        if v.retry == Some(true) && v.previous.is_none() {
            return Err(CONFIG);
        }
        d.next = Some(Key::new(Self::ID, v.token));
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for sms::SendStored {
    fn prepare(d: &mut Messages<N>, v: sms::Saved) -> Result<()> {
        d.next = Some(Key::new(Self::ID, v.token));
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for sms::Acknowledge {
    fn prepare(d: &mut Messages<N>, v: sms::Acknowledgement) -> Result<()> {
        let ack = wms::Ack {
            receipt: v.receipt,
            cdma: v.cdma,
            gsm: v.gsm,
            ims: v.ims,
        };
        d.ack = Some(d.check(ack)?);
        d.next = Some(Key::new(Self::ID, v.token));
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for wms::Activate {
    fn prepare(_: &mut Messages<N>, v: wms::Broadcast) -> Result<()> {
        if v.activation.mode > 1 {
            return Err(CONFIG);
        }
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for sms::SetCenter {
    fn prepare(_: &mut Messages<N>, v: sms::ChangeCenter<'_>) -> Result<()> {
        if v.digits.len() > usize::from(u8::MAX) || v.kind.is_some_and(|kind| kind.len() != 3) {
            return Err(CONFIG);
        }
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for wms::SetChannels {
    fn prepare(_: &mut Messages<N>, v: wms::Channels<'_>) -> Result<()> {
        if v.mode > 1
            || v.channels
                .is_some_and(|list| v.mode != 1 || list.0.iter().any(|r| r.first > r.last))
            || v.categories.is_some() && v.mode != 0
        {
            return Err(CONFIG);
        }
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for sms::Bind {
    fn prepare(d: &mut Messages<N>, v: sms::Subscription) -> Result<()> {
        if v.subscription > 2 {
            return Err(CONFIG);
        }
        d.index = v.subscription;
        Ok(())
    }
    fn commit(d: &mut Messages<N>, _: &Empty) -> Result<()> {
        let index = d.index;
        if d.active() {
            return Err(CONFLICT);
        }
        d.reset();
        d.subscription = Some(index);
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for sms::GetBinding {
    fn commit(d: &mut Messages<N>, v: &sms::Binding) -> Result<()> {
        if d.subscription.is_some() && d.subscription != v.subscription {
            if d.active() {
                return Err(CONFLICT);
            }
            d.reset();
        }
        d.subscription = v.subscription;
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for sms::SetPrimary {
    fn prepare(d: &mut Messages<N>, v: sms::Selection) -> Result<()> {
        d.choice = v.primary;
        Ok(())
    }
    fn commit(d: &mut Messages<N>, _: &Empty) -> Result<()> {
        d.primary = Some(d.choice);
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for sms::GetPrimary {
    fn commit(d: &mut Messages<N>, v: &sms::Primary) -> Result<()> {
        d.primary = v.primary;
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for wms::GetRegistration {
    fn commit(d: &mut Messages<N>, v: &wms::Registered) -> Result<()> {
        if !d.changed.contains(Self::ID as u8) {
            d.network = v.status;
        }
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for sms::GetLayer {
    fn commit(d: &mut Messages<N>, v: &sms::Layer) -> Result<()> {
        if !d.changed.contains(Self::ID as u8) {
            d.layer = *v;
        }
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for sms::GetReady {
    fn commit(d: &mut Messages<N>, v: &sms::Readiness) -> Result<()> {
        if !d.changed.contains(Self::ID as u8) {
            d.ready = v.ready;
        }
        Ok(())
    }
}
impl<const N: usize> Operation<Messages<N>> for sms::GetEvents {
    fn commit(d: &mut Messages<N>, v: &wms::Registration) -> Result<()> {
        d.selected = *v;
        Ok(())
    }
}
macro_rules! operations {
    ($($m:ty),+ $(,)?) => {
        $(impl<const N:usize> Operation<Messages<N>> for $m {})+
    }
}
operations!(
    wms::GetSupported,
    wms::ReadRaw,
    wms::SetTag,
    wms::Delete,
    wms::GetProtocol,
    wms::ListMessages,
    wms::SetRoutes,
    wms::GetRoutes,
    wms::GetChannels,
    sms::GetCenter,
    sms::GetCapacity,
    sms::SetMemory,
    sms::GetDomain,
    sms::SetDomain,
    sms::GetWaiting,
    sms::GetParameters,
    sms::SetParameters,
    sms::GetDomains,
    sms::SetDomains,
    sms::GetMemory,
    sms::SetWaiting
);
