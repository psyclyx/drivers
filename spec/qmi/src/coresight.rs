//! Remote trace source service v01. linux: coresight-qmi.h and
//! coresight-remote-etm.c, CORESIGHT_QMI_SET_ETM_REQ_V01.
//! The service instance selects the remote processor.
use crate::{Builder, Header, Kind, Message, ServiceError, ServiceResult, Status, service};

/// QMI service ID.
pub const SERVICE: u32 = 0x33;
/// QMI version.
pub const VERSION: u8 = 1;
/// CORESIGHT_QMI_SET_ETM_REQ_V01.
pub const SET_ETM: u16 = 0x002c;
/// Complete request with one four-byte enum.
pub const REQUEST: usize = crate::HEADER + 7;
/// Complete status reply.
pub const REPLY: usize = crate::HEADER + 7;

/// Requested remote trace output.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SetEtm(pub bool);
impl SetEtm {
    /// Write the requested state as the mandatory four-byte QMI enum.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, SET_ETM))?;
        w.u32(1, u32::from(self.0))?;
        Ok(w.finish()?)
    }
    /// Validate the request and its boolean enum.
    pub fn parse(msg: Message<'_>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, SET_ETM)?;
        msg.validate(&[1], &[])?;
        match msg.u32(1)? {
            0 => Ok(Self(false)),
            1 => Ok(Self(true)),
            _ => Err(ServiceError::Value(1)),
        }
    }
}
/// Decode the status of a correlated reply.
pub fn status(msg: Message<'_>) -> ServiceResult<Status> {
    service::status(msg, SET_ETM)
}
/// Encode a response to a remote ETM request.
pub fn respond(dst: &mut [u8], req: Header, result: Status) -> ServiceResult<usize> {
    if req.id != SET_ETM {
        return Err(ServiceError::Unexpected(req));
    }
    service::respond(dst, req, result)
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    #[kani::unwind(8)]
    fn state_roundtrip() {
        let v = SetEtm(kani::any());
        let transaction: u16 = kani::any();
        let mut dst = [0; REQUEST];
        let n = v.write(&mut dst, transaction).unwrap();
        assert_eq!(n, REQUEST);
        let msg = Message::parse(&dst).unwrap();
        assert_eq!(msg.header, Header::request(transaction, SET_ETM));
        assert_eq!(SetEtm::parse(msg), Ok(v));
    }
    #[kani::proof]
    #[kani::unwind(8)]
    fn enum_values() {
        let val: u32 = kani::any();
        let mut dst = [0; REQUEST];
        let mut w = Builder::new(&mut dst, Header::request(1, SET_ETM)).unwrap();
        w.u32(1, val).unwrap();
        w.finish().unwrap();
        let msg = Message::parse(&dst).unwrap();
        assert_eq!(SetEtm::parse(msg).is_ok(), val <= 1);
    }
}
