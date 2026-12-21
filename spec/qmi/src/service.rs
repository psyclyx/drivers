//! Shared validation for service-specific QMI codecs.
use crate::{Builder, Error, Header, Kind, Message, RESPONSE, Status};

/// Service message validation error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ServiceError {
    /// Invalid QMI structure or field bounds.
    Wire(Error),
    /// Wrong message number or direction.
    Unexpected(Header),
    /// Invalid value for this tag, including out-of-range element counts.
    Value(u8),
}
impl From<Error> for ServiceError {
    fn from(error: Error) -> Self {
        Self::Wire(error)
    }
}

/// Result of encoding or decoding a service message.
pub type ServiceResult<T> = core::result::Result<T, ServiceError>;

pub(crate) fn expect(msg: Message<'_>, kind: Kind, id: u16) -> ServiceResult<()> {
    if msg.header.kind != kind || msg.header.id != id {
        return Err(ServiceError::Unexpected(msg.header));
    }
    Ok(())
}

/// QMI_DATA_LEN uses a single octet for arrays of fewer than 256 elements.
pub(crate) fn counted(value: &[u8], tag: u8, max: u8, width: u8) -> ServiceResult<&[u8]> {
    let (&count, bytes) = value.split_first().ok_or(Error::Width(tag))?;
    if count > max {
        return Err(ServiceError::Value(tag));
    }
    if bytes.len() != usize::from(count) * usize::from(width) {
        return Err(Error::Width(tag).into());
    }
    Ok(bytes)
}

pub(crate) fn reserve_array<'a>(
    w: &'a mut Builder<'_>,
    tag: u8,
    max: u8,
    width: u8,
    n: usize,
) -> ServiceResult<&'a mut [u8]> {
    let count = u8::try_from(n).map_err(|_| ServiceError::Value(tag))?;
    if count > max {
        return Err(ServiceError::Value(tag));
    }
    let value = w.reserve(tag, 1 + n * usize::from(width))?;
    value[0] = count;
    Ok(&mut value[1..])
}

pub(crate) const fn boolean(value: u8, tag: u8) -> ServiceResult<bool> {
    match value {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err(ServiceError::Value(tag)),
    }
}

/// QMI status reply. Pass a request header from the same session.
pub fn respond(dst: &mut [u8], req: Header, status: Status) -> ServiceResult<usize> {
    let w = response(dst, req, req.id, status)?;
    Ok(w.finish()?)
}
/// Read a common response after correlating its transaction.
pub fn status(msg: Message<'_>, id: u16) -> ServiceResult<Status> {
    expect(msg, Kind::Response, id)?;
    msg.validate(&[RESPONSE], &[])?;
    Ok(msg.status()?)
}
pub(crate) fn response(
    dst: &mut [u8],
    req: Header,
    id: u16,
    status: Status,
) -> ServiceResult<Builder<'_>> {
    if req.kind != Kind::Request || req.id != id {
        return Err(ServiceError::Unexpected(req));
    }
    let mut w = Builder::new(dst, req.response())?;
    w.status(status)?;
    Ok(w)
}
pub(crate) fn flag(msg: Message<'_>, tag: u8) -> ServiceResult<Option<bool>> {
    msg.optional_u8(tag)?.map(|v| boolean(v, tag)).transpose()
}
