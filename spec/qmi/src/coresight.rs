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
/// CORESIGHT_QMI_ETR_ASSIGN_REQ_V01.
pub const ASSIGN_ETR: u16 = 0x0042;
/// CORESIGHT_QMI_ATID_ASSIGN_V01.
pub const ASSIGN_IDS: u16 = 0x0044;
/// Longest source name. linux: CORESIGHT_QMI_TRACE_NAME_MAX_LEN less its NUL.
pub const NAME: usize = 24;
/// Most trace IDs of one source.
pub const IDS: usize = 8;
/// Longest request of this service.
pub const MAX_REQUEST: usize = crate::HEADER + 3 + NAME + 3 + IDS + 4;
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
/// Who a trace router (ETR) belongs to. linux: APSS and MPSS in
/// coresight-tmc-sec.c.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u32)]
pub enum Owner {
    /// Application processors.
    Apps = 1,
    /// Modem.
    Modem = 2,
}
/// Hand a trace router with its buffer to another processor.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct AssignEtr {
    /// Which router.
    pub etr: u32,
    /// New owner.
    pub owner: Owner,
    /// Physical address of the buffer.
    pub base: u64,
    /// Its size in bytes.
    pub size: u64,
}
impl AssignEtr {
    /// Encode the four mandatory fields.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, ASSIGN_ETR))?;
        w.u32(1, self.etr)?;
        w.u32(2, self.owner as u32)?;
        w.u64(3, self.base)?;
        w.u64(4, self.size)?;
        Ok(w.finish()?)
    }
    /// Validate a request.
    pub fn parse(msg: Message<'_>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, ASSIGN_ETR)?;
        msg.validate(&[1, 2, 3, 4], &[])?;
        Ok(Self {
            etr: msg.u32(1)?,
            owner: match msg.u32(2)? {
                1 => Owner::Apps,
                2 => Owner::Modem,
                _ => return Err(ServiceError::Value(2)),
            },
            base: msg.u64(3)?,
            size: msg.u64(4)?,
        })
    }
}
/// Trace IDs the named remote source shall use.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct AssignIds<'a> {
    /// Name of the source.
    pub name: &'a [u8],
    /// Its IDs, at most [`IDS`].
    pub ids: &'a [u8],
}
impl<'a> AssignIds<'a> {
    /// Encode the name, the fixed array and its fill count.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        if self.name.is_empty() || self.name.len() > NAME || self.name.contains(&0) {
            return Err(ServiceError::Value(1));
        }
        if self.ids.is_empty() || self.ids.len() > IDS {
            return Err(ServiceError::Value(3));
        }
        let mut w = Builder::new(dst, Header::request(transaction, ASSIGN_IDS))?;
        w.bytes(1, self.name)?;
        let all = w.reserve(2, IDS)?;
        all.fill(0);
        all[..self.ids.len()].copy_from_slice(self.ids);
        w.u8(3, self.ids.len() as u8)?;
        Ok(w.finish()?)
    }
    /// Validate a request.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, ASSIGN_IDS)?;
        msg.validate(&[1, 2, 3], &[])?;
        let name = msg.bytes(1)?;
        if name.is_empty() || name.len() > NAME {
            return Err(ServiceError::Value(1));
        }
        let all = msg.bytes(2)?;
        if all.len() != IDS {
            return Err(ServiceError::Value(2));
        }
        match all.get(..usize::from(msg.u8(3)?)) {
            Some(ids) if !ids.is_empty() => Ok(Self { name, ids }),
            _ => Err(ServiceError::Value(3)),
        }
    }
}
/// Decode the status of a correlated reply.
pub fn status(msg: Message<'_>) -> ServiceResult<Status> {
    service::status(msg, SET_ETM)
}
/// The same for any request of this service.
pub fn status_of(msg: Message<'_>, id: u16) -> ServiceResult<Status> {
    service::status(msg, id)
}
/// Encode a response to a request of this service.
pub fn respond(dst: &mut [u8], req: Header, result: Status) -> ServiceResult<usize> {
    if !matches!(req.id, SET_ETM | ASSIGN_ETR | ASSIGN_IDS) {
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
    #[kani::unwind(9)]
    fn router_roundtrip() {
        let v = AssignEtr {
            etr: kani::any(),
            owner: if kani::any() {
                Owner::Apps
            } else {
                Owner::Modem
            },
            base: kani::any(),
            size: kani::any(),
        };
        let mut dst = [0; MAX_REQUEST];
        let n = v.write(&mut dst, 1).unwrap();
        assert_eq!(n, crate::HEADER + 36);
        assert_eq!(AssignEtr::parse(Message::parse(&dst[..n]).unwrap()), Ok(v));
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
