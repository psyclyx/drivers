//! Command validation and commit rules. Serialize one request on each
//! endpoint because untokened firmware completions identify only the opcode.
use crate::{
    Assistance, Coordinates, Device, Error, Fault, Progress, Result,
    device::Action,
    error::{CONFIG, STATE, frame},
};
use qmi::{
    Message,
    loc::{self, assist::Fragment, fix::Injected, inertial::Sensors},
    radio::{Method, Notice, Reply},
};

pub(crate) mod private {
    use super::{Device, Message, Method, Result};
    pub trait Operation: Method {
        type Answer<'a>: Copy;
        const DEFERRED: bool;
        fn prepare(_device: &mut Device, _input: Self::Input<'_>) -> Result<()> {
            Ok(())
        }
        fn decode<'a>(device: &mut Device, msg: Message<'a>) -> Result<Self::Answer<'a>>;
    }
}
/// A typed LOC command. Its answer is either the immediate response
/// or the subsequent service indication, as specified by that command.
pub trait Command: private::Operation {}
impl<M: private::Operation> Command for M {}

fn part(d: &mut Device, kind: Assistance, input: Fragment<'_>) -> Result<()> {
    if kind == Assistance::Orbits
        && d.limits.is_some_and(|limit| {
            input.size > limit.file || input.bytes.0.len() > limit.part as usize
        })
    {
        return Err(CONFIG);
    }
    d.action = Action::Part(Progress::next(d.progress, kind, input)?);
    Ok(())
}
fn position(input: &Injected<'_>) -> Result<()> {
    match (input.latitude, input.longitude) {
        (None, None) => (),
        (Some(lat), Some(lon)) if Coordinates::from_bits(lat, lon).is_some() => (),
        _ => return Err(CONFIG),
    }
    if input.confidence.is_some_and(|v| v > 100)
        || input.vertical_confidence.is_some_and(|v| v > 100)
        || input.raw_confidence.is_some_and(|v| v > 100)
    {
        return Err(CONFIG);
    }
    Ok(())
}
fn samples(input: &Sensors<'_>) -> Result<()> {
    for v in [input.acceleration, input.rotation, input.field]
        .into_iter()
        .flatten()
    {
        if v.samples.len() > 50 {
            return Err(CONFIG);
        }
    }
    for v in [input.acceleration_temp, input.rotation_temp]
        .into_iter()
        .flatten()
    {
        if v.samples.len() > 50 {
            return Err(CONFIG);
        }
    }
    Ok(())
}

macro_rules! stage {
    () => {};
    ($d:ident, $input:ident, $body:block) => {
        fn prepare($d: &mut Device, $input: Self::Input<'_>) -> Result<()> {
            $body
            Ok(())
        }
    };
}

macro_rules! direct {
    ($method:ident $(, |$d:ident, $input:ident| $body:block)? $(,)?) => {
        impl private::Operation for loc::$method {
            type Answer<'a> = Self::Output<'a>;
            const DEFERRED: bool = false;
            stage!($($d, $input, $body)?);

            fn decode<'a>(_: &mut Device, msg: Message<'a>) -> Result<Self::Answer<'a>> {
                match loc::$method.reply(msg).map_err(frame)? {
                    Reply::Success(reply) => Ok(reply),
                    Reply::Rejected(f) => Err(Error::Device(Fault::Status(f.status))),
                }
            }
        }
    };
}

direct!(SupportedMessages);
direct!(Inform);
direct!(Register, |d, input| {
    if input.client.is_some_and(|name| name.len() > 4) {
        return Err(CONFIG);
    }
    d.action = Action::Register(input.mask);
});
direct!(Start, |d, input| {
    d.start(input)?;
});
direct!(Stop, |d, input| {
    if d.session.is_none_or(|s| s.id != input.session) {
        return Err(STATE);
    }
    d.action = Action::Stop(input.session);
});

macro_rules! operation {
    ($method:ident
        $(, prepare(|$d:ident, $input:ident| $body:block))?
        $(, commit(|$state:ident, $out:ident| $apply:block))?
        $(,)?
    ) => {
        impl private::Operation for loc::$method {
            type Answer<'a> = <Self as loc::Deferred>::Completion<'a>;
            const DEFERRED: bool = true;
            stage!($($d, $input, $body)?);

            fn decode<'a>(_d: &mut Device, msg: Message<'a>) -> Result<Self::Answer<'a>> {
                let status = msg.u32(1).map_err(|e| frame(e.into()))?;
                if status != loc::SUCCESS {
                    return Err(Error::Device(Fault::Completion(status)));
                }
                let value = loc::Done(loc::$method).read(msg).map_err(frame)?;
                $(
                    let $state = _d;
                    let $out = &value;
                    $apply
                )?
                Ok(value)
            }
        }
    };
}

operation!(Revision);
operation!(GetCriteria);
operation!(
    Respond,
    prepare(|_d, input| {
        if !(1..=3).contains(&input.response) {
            return Err(CONFIG);
        }
    })
);
operation!(
    Orbits,
    prepare(|d, input| {
        part(d, Assistance::Orbits, input)?;
    })
);
operation!(
    Source,
    commit(|d, out| {
        d.limits = out.limits;
    })
);
operation!(Validity);
operation!(InjectUtc);
operation!(
    InjectPosition,
    prepare(|_d, input| {
        position(&input)?;
    })
);
operation!(SetLock);
operation!(GetLock);
operation!(SetSbas);
operation!(GetSbas);
operation!(
    SetNmea,
    prepare(|d, input| {
        d.action = Action::Nmea(input.value);
    })
);
operation!(
    GetNmea,
    commit(|d, out| {
        d.nmea = out.value;
    })
);
operation!(SetLowPower);
operation!(GetLowPower);
operation!(
    SetServer,
    prepare(|_d, input| {
        if input.url.is_some_and(|url| url.len() > 256) {
            return Err(CONFIG);
        }
    })
);
operation!(
    GetServer,
    prepare(|d, input| {
        d.action = Action::Second(input.kind);
    })
);
operation!(
    Delete,
    prepare(|_d, input| {
        if input.satellites.is_some_and(|x| x.len() > 128)
            || input.beidou.is_some_and(|x| x.len() > 37)
            || input.galileo.is_some_and(|x| x.len() > 36)
        {
            return Err(CONFIG);
        }
    })
);
operation!(SetXtraTime);
operation!(GetXtraTime);
operation!(
    GetEvents,
    commit(|d, out| {
        if let Some(mask) = out.mask {
            d.registration = mask;
        }
    })
);
operation!(
    SetMode,
    prepare(|d, input| {
        d.action = Action::Mode(input.mode);
    })
);
operation!(
    GetMode,
    commit(|d, out| {
        d.mode = out.value;
    })
);
operation!(SetStationary);
operation!(
    InjectSensors,
    prepare(|d, input| {
        samples(&input)?;
        if let Some(token) = input.token {
            d.action = Action::Token(token);
        }
    })
);
operation!(Sync);
operation!(SetExternalPower);
operation!(GetExternalPower);
operation!(Connection);
operation!(SetProtocol);
operation!(GetProtocol);
operation!(SetSensors);
operation!(GetSensors);
operation!(SetEngine);
operation!(GetEngine);
operation!(
    AddFence,
    prepare(|d, input| {
        if input.area.radius == 0
            || Coordinates::from_bits(input.area.latitude, input.area.longitude).is_none()
        {
            return Err(CONFIG);
        }
        d.action = Action::Token(input.token);
    }),
    commit(|_unused, out| {
        if out.id.is_none() {
            return Err(Error::Device(Fault::Protocol));
        }
    })
);
operation!(
    DeleteFence,
    prepare(|d, input| {
        d.action = Action::Fence {
            token: input.token,
            id: input.id,
        };
    })
);
operation!(
    QueryFence,
    prepare(|d, input| {
        d.action = Action::Fence {
            token: input.token,
            id: input.id,
        };
    })
);
operation!(
    EditFence,
    prepare(|d, input| {
        d.action = Action::Fence {
            token: input.token,
            id: input.id,
        };
    })
);
operation!(
    Best,
    prepare(|d, input| {
        d.action = Action::Token(input.value);
    })
);
operation!(Motion);
operation!(Steps);
operation!(
    Reserve,
    prepare(|d, input| {
        if d.batch.capacity != 0 || d.batch.active {
            return Err(STATE);
        }
        if input.count == 0 {
            return Err(CONFIG);
        }
        d.action = Action::Second(input.token);
    }),
    commit(|d, out| {
        d.batch.capacity = out.count;
    })
);
operation!(
    StartBatch,
    prepare(|d, input| {
        if d.batch.capacity == 0 || d.batch.active {
            return Err(STATE);
        }
        if input.request == Some(0) {
            return Err(CONFIG);
        }
        d.action = Action::Batch(input.request);
    })
);
operation!(
    ReadBatch,
    prepare(|d, input| {
        if d.batch.capacity == 0 {
            return Err(STATE);
        }
        if !(1..=5).contains(&input.count) {
            return Err(CONFIG);
        }
        d.action = Action::Read {
            token: input.token,
            count: input.count,
        };
    }),
    commit(|d, out| {
        d.validate_count(out.count, out.records.map(qmi::packed::Sequence::len))?;
        if out.records.is_some_and(|r| !r.is_empty()) {
            d.batch.full = false;
        }
    })
);
operation!(
    StopBatch,
    prepare(|d, input| {
        if !d.batch.active || input.request != d.batch.request {
            return Err(STATE);
        }
        d.action = Action::Halt {
            token: input.token,
            request: input.request,
        };
    })
);
operation!(
    Release,
    prepare(|d, input| {
        if d.batch.capacity == 0 || d.batch.active {
            return Err(STATE);
        }
        d.action = Action::Second(input.value);
    })
);
operation!(XtraVersion);
operation!(Constellations);
operation!(
    StartDistance,
    prepare(|d, input| {
        if d.distance.is_some() {
            return Err(STATE);
        }
        d.action = Action::Distance(input.request);
    })
);
operation!(
    StopDistance,
    prepare(|d, input| {
        if d.distance != Some(input.request) {
            return Err(STATE);
        }
        d.action = Action::Distance(input.request);
    })
);
operation!(InjectLocalTime);
operation!(DeleteGnss);
operation!(
    Xtra,
    prepare(|d, input| {
        part(d, Assistance::Xtra, input)?;
    })
);
