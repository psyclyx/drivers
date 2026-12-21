//! ADSP manual low-power vote service.
//!
//! linux: drivers/soc/qcom/adsp_lpm_voting_v01.{h,c}, adsp_vote_qmi.c.
use crate::{
    Builder, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status, service,
};
/// Product-specific ADSP vote service.
pub const SERVICE: u32 = 0x428;
/// Service major version.
pub const VERSION: u8 = 1;
/// Set low-power vote.
pub const SET_LPM_VOTE: u16 = 1;
/// Largest datagram sent by the client.
pub const REQUEST: usize = crate::HEADER + 4;
/// Largest datagram sent by the service.
pub const REPLY: usize = crate::HEADER + 7;
/// One host vote to keep the DSP awake.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vote(pub bool);
impl Vote {
    /// Write a complete request.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, SET_LPM_VOTE))?;
        w.u8(1, u8::from(self.0))?;
        Ok(w.finish()?)
    }
    /// Decode a vote or release request.
    pub fn parse(msg: Message<'_>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, SET_LPM_VOTE)?;
        msg.validate(&[1], &[])?;
        Ok(Self(service::boolean(msg.u8(1)?, 1)?))
    }
}
/// Parse a completed vote transaction.
pub fn status(msg: Message<'_>) -> ServiceResult<Status> {
    service::expect(msg, Kind::Response, SET_LPM_VOTE)?;
    msg.validate(&[RESPONSE], &[])?;
    Ok(msg.status()?)
}
/// Write the response to a vote request.
pub fn respond(dst: &mut [u8], request: Header, result: Status) -> ServiceResult<usize> {
    if request.kind != Kind::Request || request.id != SET_LPM_VOTE {
        return Err(ServiceError::Unexpected(request));
    }
    let mut w = Builder::new(dst, request.response())?;
    w.status(result)?;
    Ok(w.finish()?)
}
