//! Device management service. Retain capability flags and observations.
//! Equipment identifiers and subscriber numbers remain in the caller's response.
use crate::{
    Endpoint, Result,
    bits::Bits,
    controller::private::{Operation, Service, simple},
    error::CONFIG,
};
use qmi::{
    Header, Kind, Message, ServiceResult,
    dms::{SERVICE, modem as m},
    radio::{Empty, Notice},
};

/// Device management traffic unrelated to the pending command.
#[derive(Clone, Copy, Debug)]
pub enum Event {
    /// Reported fields. Missing fields leave previously observed values unchanged.
    Report(m::Report),
    /// Unrecognized indication, stale reply or service request.
    Other(Header),
}
/// Current device management state.
#[derive(Default)]
pub struct Management {
    selected: m::Selection,
    next: m::Selection,
    report: m::Report,
    target: u8,
    changed: m::Report,
    radios: Option<Bits>,
}
impl Management {
    /// Most recent values from queries, mode acknowledgements and reports.
    pub const fn report(&self) -> m::Report {
        self.report
    }
    /// Acknowledged reporting preferences.
    pub const fn selection(&self) -> m::Selection {
        self.selected
    }
    /// Whether a radio interface was present in the latest capability response.
    pub fn supports(&self, id: u8) -> Option<bool> {
        self.radios.map(|bits| bits.contains(id))
    }
}
impl Endpoint for Management {
    const SERVICE: u32 = SERVICE;
    type Event<'a> = Event;
}
impl Service for Management {
    fn reset(&mut self) {
        *self = Self::default();
    }
    fn sent(&mut self, _request: Header) {
        self.changed = m::Report::default();
    }
    fn observe(
        &mut self,
        msg: Message<'_>,
        _: Option<Header>,
        notify: &mut impl FnMut(Event),
    ) -> ServiceResult<()> {
        if msg.header.kind == Kind::Indication && msg.header.id == m::Changed::ID {
            let report = m::Changed.read(msg)?;
            merge!(self.report, report; power, pin1, pin2, activation, mode, card, rf, prl);
            merge!(self.changed, report; power, mode, activation, card);
            notify(Event::Report(report));
        } else {
            notify(Event::Other(msg.header));
        }
        Ok(())
    }
}
impl Operation<Management> for m::Reset {
    fn commit(d: &mut Management, _: &Empty) -> Result<()> {
        d.reset();
        Ok(())
    }
}
impl Operation<Management> for m::Configure {
    fn prepare(d: &mut Management, v: m::Selection) -> Result<()> {
        if v.limits.is_some_and(|l| l.low > l.high || l.high > 100) {
            return Err(CONFIG);
        }
        d.next = v;
        Ok(())
    }
    fn commit(d: &mut Management, _: &Empty) -> Result<()> {
        merge!(d.selected, d.next; power, limits, pin, activation, mode, card, rf, prl);
        Ok(())
    }
}
impl Operation<Management> for m::GetCapabilities {
    fn commit(d: &mut Management, v: &m::Capabilities<'_>) -> Result<()> {
        let mut radios = Bits::default();
        for &id in v.limits.interfaces.0 {
            radios.insert(id);
        }
        d.radios = Some(radios);
        Ok(())
    }
}
impl Operation<Management> for m::SetMode {
    fn prepare(d: &mut Management, v: m::Mode) -> Result<()> {
        if v.mode > 8 {
            return Err(CONFIG);
        }
        d.target = v.mode;
        Ok(())
    }
    fn commit(d: &mut Management, _: &Empty) -> Result<()> {
        if d.changed.mode.is_none() {
            d.report.mode = Some(d.target);
        }
        Ok(())
    }
}
macro_rules! current {
    ($cmd:ty,$result:ty,$name:ident,$value:ident) => {
        impl Operation<Management> for $cmd {
            fn commit(d: &mut Management, v: &$result) -> Result<()> {
                if d.changed.$name.is_none() {
                    d.report.$name = Some(v.$value);
                }
                Ok(())
            }
        }
    };
}
current!(m::GetPower, m::Supply, power, power);
current!(m::GetCard, m::Card, card, state);
current!(m::GetActivation, m::Provisioning, activation, state);
current!(m::GetMode, m::Operating, mode, mode);
simple!(Management:
    m::GetSupported,
    m::GetManufacturer,
    m::GetModel,
    m::GetRevision,
    m::GetNumber,
    m::GetIds,
    m::GetHardware,
    m::GetTime,
    m::GetPrl,
    m::GetIccid,
    m::GetImsi,
    m::GetBands,
    m::SetTime,
    m::GetSoftware
);
