//! Typed indications borrowed during a single receive dispatch.
use crate::{Device, Session, device::Action};
use hw::Diag;
use qmi::{
    Header, Kind, Message, ServiceResult,
    loc::{self, assist, batch, event as mask, fence, fix, gnss, inertial, ni},
    radio::{Method, Notice},
};

/// Notification observed during a command or an idle poll. A caller
/// retaining any of the data must copy it into authorized storage.
#[derive(Clone, Copy)]
pub enum Event<'a> {
    /// Active session only.
    Position(&'a fix::Report<'a>),
    /// Navigation satellite visibility.
    Satellites(gnss::Sky<'a>),
    /// Raw NMEA bytes, including possible tag blocks.
    Nmea(&'a [u8]),
    /// Observation fragment, before any host processing.
    Observations(&'a gnss::Epoch<'a>),
    /// Ephemeris model.
    Polynomial(&'a gnss::Polynomial),
    /// Engine running or stopped.
    Power(bool),
    /// Session start or end.
    Session(fix::SessionState),
    /// Older recurrence-only format.
    Recurrence(fix::Recurrence),
    /// A decision is required from the authorized host.
    Verify(&'a ni::Verify<'a>),
    /// Request for clock assistance.
    Time(assist::TimeRequest<'a>),
    /// Request for orbit assistance.
    Orbits(&'a assist::OrbitRequest<'a>),
    /// Request for a coarse reference.
    Coarse(fix::PositionRequest),
    /// Local time offset requested.
    Zone(u32),
    /// Acquire or release a network connection.
    Connection(assist::LinkRequest),
    /// Requested sensor stream parameters.
    Sensors(&'a inertial::Streams),
    /// Sensor time reference.
    Sync(u32),
    /// Request stationary indicator.
    Stationary(bool),
    /// Request motion data.
    Motion(bool),
    /// Request steps.
    Pedometer(inertial::Pedometer),
    /// Batch full.
    Full(u32),
    /// Instantaneous buffered position.
    Live(&'a batch::Record),
    /// Batching status change.
    Batch(u32),
    /// Movement-triggered position.
    Travel(&'a batch::Travel<'a>),
    /// Movement tracking availability.
    Distance(batch::Progress),
    /// Region modification by the network.
    Network(fence::Network),
    /// Region service alert.
    Alert(u32),
    /// Region crossing.
    Crossing(&'a fence::Crossing),
    /// Multiple region crossings.
    Crossings(&'a fence::Crossings<'a>),
    /// Dwell threshold.
    Dwell(&'a fence::Dwell<'a>),
    /// Proximity threshold.
    Proximity(fence::Proximity),
    /// Mismatched reply, unsubscribed service event or unknown extension.
    /// Payloads from foreign sessions are always withheld.
    Other(Header),
}

impl Device {
    fn current(&self, id: u8) -> Option<Session> {
        if let Some(s) = self.session.filter(|s| s.id == id) {
            return Some(s);
        }
        if self.sending(loc::Start::ID)
            && !self.ended
            && let Action::Start(s) = self.action
            && s.id == id
        {
            return Some(s);
        }
        None
    }
    fn finish_session(&mut self, id: u8) {
        if self.session.is_some_and(|s| s.id == id) {
            self.session = None;
        }
        if self.sending(loc::Start::ID) && matches!(self.action,Action::Start(s) if s.id==id) {
            self.ended = true;
        }
    }
    fn traveling(&self, id: u8) -> bool {
        self.distance == Some(id)
            || (self.sending(loc::StartDistance::ID)
                && matches!(self.action,Action::Distance(n) if n==id))
    }
    pub(crate) fn observe<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        m: Message<'_>,
        send: &mut impl FnMut(Event<'_>),
    ) -> ServiceResult<()> {
        let header = m.header;
        if header.kind != Kind::Indication {
            send(Event::Other(header));
            return Ok(());
        }
        let subscribed = |bit| self.registration & bit != 0;
        match header.id {
            loc::Position::ID if subscribed(mask::POSITION) => {
                let report = loc::Position.read(m)?;
                if let Some(session) = self.current(report.session) {
                    if !session.periodic && report.status != loc::IN_PROGRESS {
                        self.finish_session(report.session);
                        self.settle(h);
                    }
                    send(Event::Position(&report));
                } else {
                    send(Event::Other(header));
                }
            }
            loc::SessionState::ID if subscribed(mask::SESSION) => {
                if m.get(1)?.is_none() {
                    send(Event::Recurrence(loc::FixRecurrence.read(m)?));
                } else {
                    let event = loc::SessionState.read(m)?;
                    if let Some(id) = event.session {
                        if self.current(id).is_none() {
                            send(Event::Other(header));
                            return Ok(());
                        }
                        if event.state == loc::FINISHED {
                            self.finish_session(id);
                            self.settle(h);
                        }
                    }
                    send(Event::Session(event));
                }
            }
            loc::EngineState::ID if subscribed(mask::ENGINE) => {
                let on = match loc::EngineState.read(m)?.value {
                    loc::ENGINE_ON => true,
                    loc::ENGINE_OFF => false,
                    _ => return Err(qmi::ServiceError::Value(1)),
                };
                self.power = Some(on);
                send(Event::Power(on));
            }
            loc::Visible::ID if subscribed(mask::SATELLITES) => {
                send(Event::Satellites(loc::Visible.read(m)?));
            }
            loc::Nmea::ID if subscribed(mask::NMEA) => send(Event::Nmea(loc::Nmea.read(m)?.text)),
            loc::Measurements::ID if subscribed(mask::OBSERVATIONS) => {
                send(Event::Observations(&loc::Measurements.read(m)?));
            }
            loc::Polynomial::ID if subscribed(mask::POLYNOMIALS) => {
                send(Event::Polynomial(&loc::Polynomial.read(m)?));
            }
            loc::Verification::ID if subscribed(mask::VERIFY) => {
                send(Event::Verify(&loc::Verification.read(m)?));
            }
            loc::NeedTime::ID if subscribed(mask::TIME) => {
                send(Event::Time(loc::NeedTime.read(m)?));
            }
            loc::NeedOrbits::ID if subscribed(mask::ORBITS) => {
                let request = loc::NeedOrbits.read(m)?;
                self.limits = Some(request.limits);
                send(Event::Orbits(&request));
            }
            loc::NeedPosition::ID if subscribed(mask::COARSE) => {
                send(Event::Coarse(loc::NeedPosition.read(m)?));
            }
            loc::NeedZone::ID if subscribed(mask::ZONE) => {
                send(Event::Zone(loc::NeedZone.read(m)?.status));
            }
            loc::NeedConnection::ID if subscribed(mask::LINK) => {
                send(Event::Connection(loc::NeedConnection.read(m)?));
            }
            loc::SensorStreams::ID if subscribed(mask::SENSORS) => {
                send(Event::Sensors(&loc::SensorStreams.read(m)?));
            }
            loc::NeedSync::ID if subscribed(mask::SYNC) => {
                send(Event::Sync(loc::NeedSync.read(m)?.value));
            }
            loc::NeedStationary::ID if subscribed(mask::STATIONARY) => {
                send(Event::Stationary(loc::NeedStationary.read(m)?.enabled));
            }
            loc::NeedSteps::ID if subscribed(mask::STEPS) => {
                send(Event::Pedometer(loc::NeedSteps.read(m)?));
            }
            loc::NeedMotion::ID if subscribed(mask::MOTION) => {
                send(Event::Motion(loc::NeedMotion.read(m)?.enabled));
            }
            loc::Full::ID if subscribed(mask::FULL) => {
                let count = loc::Full.read(m)?.count;
                self.batch.full = self.batch.capacity != 0;
                send(Event::Full(count));
            }
            loc::Live::ID if subscribed(mask::LIVE) => {
                send(Event::Live(&loc::Live.read(m)?.record));
            }
            loc::BatchState::ID if subscribed(mask::BATCH) => {
                send(Event::Batch(loc::BatchState.read(m)?.value));
            }
            loc::Travel::ID => {
                let fix = loc::Travel.read(m)?;
                if self.traveling(fix.request) {
                    send(Event::Travel(&fix));
                } else {
                    send(Event::Other(header));
                }
            }
            loc::DistanceState::ID => {
                let report = loc::DistanceState.read(m)?;
                if report
                    .request
                    .map_or(self.distance.is_some(), |v| self.traveling(v))
                {
                    send(Event::Distance(report));
                } else {
                    send(Event::Other(header));
                }
            }
            loc::FenceRequest::ID if subscribed(mask::FENCE_REQUEST) => {
                send(Event::Network(loc::FenceRequest.read(m)?));
            }
            loc::FenceAlert::ID if subscribed(mask::FENCE_ALERT) => {
                send(Event::Alert(loc::FenceAlert.read(m)?.value));
            }
            loc::FenceCrossed::ID if subscribed(mask::FENCE) => {
                send(Event::Crossing(&loc::FenceCrossed.read(m)?));
            }
            loc::FencesCrossed::ID if subscribed(mask::FENCES) => {
                send(Event::Crossings(&loc::FencesCrossed.read(m)?));
            }
            loc::Dwell::ID if subscribed(mask::DWELL) => send(Event::Dwell(&loc::Dwell.read(m)?)),
            loc::Proximity::ID if subscribed(mask::PROXIMITY) => {
                send(Event::Proximity(loc::Proximity.read(m)?));
            }
            _ => send(Event::Other(header)),
        }
        Ok(())
    }
}
