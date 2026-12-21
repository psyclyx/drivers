//! NDP responses, peer negotiation, channel records and batched teardown.
//! linux: wmi_unified_nan_tlv.c extract_ndp_* and wmi_tlv_defs.h
//! WMITLV_TABLE_WMI_NDP_*_EVENTID.
use crate::{
    Result,
    error::PROTOCOL,
    wmi::{
        Message,
        event::vdev,
        ids::{id, tag},
        mac, malformed,
        peer::Peer,
    },
};
use eth::MacAddr;
use hw::ByteSource;
use qca_fw::wmi::{
    Tlv, Tlvs,
    tag::{ARRAY_BYTE, ARRAY_FIXED_STRUCT, ARRAY_STRUCT, ARRAY_UINT32},
};

/// The peer's response to negotiation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Decision {
    /// Service and data path accepted.
    Accepted,
    /// Data path denied.
    Rejected,
    /// Peer will respond later.
    Deferred,
}

/// One established or attempted path removed by firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct End {
    /// Firmware data instance ID.
    pub instance: u32,
    /// Remote data interface.
    pub peer: Peer,
    /// End type and reason.
    pub cause: (u32, u32),
    /// Remaining paths on this peer.
    pub remaining: u32,
}

impl End {
    fn parse(field: Tlv<'_>) -> Result<Self> {
        // Firmware may tag a homogeneous nested entry ARRAY_FIXED_STRUC.
        let b = field.value;
        if !matches!(field.tag, ARRAY_FIXED_STRUCT | tag::NDP_END_INDICATION) || b.len() != 28 {
            return Err(PROTOCOL);
        }
        Ok(Self {
            instance: b.u32_at(12),
            peer: Peer {
                vdev: vdev(&b[4..])?,
                mac: mac(&b[16..]),
            },
            cause: (b.u32_at(0), b.u32_at(8)),
            remaining: b.u32_at(24),
        })
    }
}

/// Validated end indication. All entries are checked before delivery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ends<'a>(&'a [u8]);

impl Ends<'_> {
    /// Iterate the complete array in firmware order.
    pub fn records(self) -> impl Iterator<Item = End> {
        Tlvs::new(self.0).filter_map(|item| End::parse(item.ok()?).ok())
    }
}

/// Events for a NAN data interface (NDI).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event<'a> {
    /// Initiator command accepted or rejected by local firmware.
    Initiated {
        /// Local NDI.
        vdev: u8,
        /// Initiator transaction.
        transaction: u32,
        /// Zero on success.
        status: u32,
        /// Firmware reason.
        reason: u32,
        /// Local data path ID.
        instance: u32,
    },
    /// Peer identity for a specific negotiation.
    Indication {
        /// True for a response to a local request.
        initiator: bool,
        /// In-band service identity.
        service: u32,
        /// Data path ID.
        instance: u32,
        /// Discovery address.
        discovery: MacAddr,
        /// Remote data address.
        peer: Peer,
        /// Cipher or key parameters present. Never accepted by the open path.
        protected: bool,
    },
    /// Outcome of negotiation.
    Confirm {
        /// Data path ID.
        instance: u32,
        /// Remote data address.
        peer: Peer,
        /// Peer's decision.
        decision: Decision,
        /// Firmware reason.
        reason: u32,
        /// Primary frequency in MHz, if supplied.
        frequency: Option<u32>,
    },
    /// Response to an explicit end request.
    Ending {
        /// End transaction.
        transaction: u32,
        /// Zero on success.
        status: u32,
        /// Firmware reason.
        reason: u32,
    },
    /// One or more paths are no longer active.
    Ended(Ends<'a>),
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(9)]
fn end_extent() {
    let b: [u8; 28] = kani::any();
    let n: u8 = kani::any();
    kani::assume(n <= 28);
    let field = Tlv {
        tag: kani::any(),
        value: &b[..usize::from(n)],
    };
    let valid = matches!(field.tag, ARRAY_FIXED_STRUCT | tag::NDP_END_INDICATION)
        && n == 28
        && b.u32_at(4) < crate::wmi::init::INTERFACES;
    let end = End::parse(field);
    assert_eq!(end.is_ok(), valid);
    if let Ok(end) = end {
        assert_eq!(u32::from(end.peer.vdev), b.u32_at(4));
        assert_eq!(end.instance, b.u32_at(12));
        assert_eq!(end.remaining, b.u32_at(24));
    }
}

fn item<'a>(fields: &mut Tlvs<'a>, expected: u16, min: usize) -> Result<&'a [u8]> {
    let field = fields.next().ok_or(PROTOCOL)?.map_err(malformed)?;
    if field.tag != expected || field.value.len() < min || !field.value.len().is_multiple_of(4) {
        return Err(PROTOCOL);
    }
    Ok(field.value)
}

fn bytes(fields: &mut Tlvs<'_>, n: u32) -> Result<()> {
    if item(fields, ARRAY_BYTE, 0)?.len()
        != (n as usize).checked_next_multiple_of(4).ok_or(PROTOCOL)?
    {
        return Err(PROTOCOL);
    }
    Ok(())
}

fn nested(bytes: &[u8], ty: u16, len: usize) -> Result<usize> {
    let mut count = 0;
    for tlv in Tlvs::new(bytes) {
        let field = tlv.map_err(malformed)?;
        if !matches!(field.tag, ARRAY_FIXED_STRUCT) && field.tag != ty || field.value.len() != len {
            return Err(PROTOCOL);
        }
        count += 1;
    }
    Ok(count)
}

fn transport(fields: &mut Tlvs<'_>) -> Result<()> {
    // Some firmware omits the optional transport parameter.
    if fields
        .clone()
        .next()
        .is_some_and(|v| v.is_ok_and(|f| f.tag == tag::NDP_TRANSPORT))
    {
        item(fields, tag::NDP_TRANSPORT, 36)?;
    }
    Ok(())
}

impl<'a> Event<'a> {
    pub(in crate::wmi) fn parse(m: Message<'a>) -> Result<Self> {
        let mut fields = Tlvs::new(m.body);
        let event = match m.id {
            id::NDP_INITIATOR_RSP => {
                let v = item(&mut fields, tag::NDP_INITIATOR_RSP, 20)?;
                Self::Initiated {
                    vdev: vdev(v)?,
                    transaction: v.u32_at(4),
                    status: v.u32_at(8),
                    reason: v.u32_at(12),
                    instance: v.u32_at(16),
                }
            }
            id::NDP_END_RSP => {
                let v = item(&mut fields, tag::NDP_END_RSP, 12)?;
                // Older firmware omits empty per-interface summaries.
                if fields.clone().next().is_some() {
                    let interfaces = item(&mut fields, ARRAY_STRUCT, 0)?;
                    nested(interfaces, tag::NDP_END_PER_NDI, 16)?;
                    // Each nested entry is just one active instance ID.
                    for record in Tlvs::new(item(&mut fields, ARRAY_STRUCT, 0)?) {
                        if record.map_err(malformed)?.value.len() != 4 {
                            return Err(PROTOCOL);
                        }
                    }
                }
                Self::Ending {
                    transaction: v.u32_at(0),
                    status: v.u32_at(4),
                    reason: v.u32_at(8),
                }
            }
            id::NDP_INDICATION => Self::indication(&mut fields)?,
            id::NDP_CONFIRM => Self::confirm(&mut fields)?,
            id::NDP_END_INDICATION => {
                let list = item(&mut fields, ARRAY_STRUCT, 32)?;
                for entry in Tlvs::new(list) {
                    End::parse(entry.map_err(malformed)?)?;
                }
                Self::Ended(Ends(list))
            }
            _ => return Err(PROTOCOL),
        };
        if fields.next().is_some() {
            return Err(PROTOCOL);
        }
        Ok(event)
    }

    fn indication(fields: &mut Tlvs<'a>) -> Result<Self> {
        let v = item(fields, tag::NDP_INDICATION, 52)?;
        if v.u32_at(4) > 1 || v.u32_at(8) > 1 {
            return Err(PROTOCOL);
        }
        bytes(fields, v.u32_at(36))?;
        bytes(fields, v.u32_at(40))?;
        bytes(fields, v.u32_at(48))?;
        transport(fields)?;
        let service_len = if v.len() >= 64 { v.u32_at(60) } else { 0 };
        if service_len != 0 || fields.clone().next().is_some() {
            bytes(fields, service_len)?;
        }
        Ok(Self::Indication {
            initiator: v.u32_at(4) == 0,
            service: v.u32_at(12),
            instance: v.u32_at(32),
            discovery: mac(&v[16..]),
            peer: Peer {
                vdev: vdev(v)?,
                mac: mac(&v[24..]),
            },
            protected: v.u32_at(44) != 0
                || v.u32_at(48) != 0
                || v.len() >= 68 && v.u32_at(64) != 0
                || v.len() >= 72 && v.u32_at(68) != 0,
        })
    }

    fn confirm(fields: &mut Tlvs<'a>) -> Result<Self> {
        let v = item(fields, tag::NDP_CONFIRM, 40)?;
        bytes(fields, v.u32_at(20))?;
        bytes(fields, v.u32_at(24))?;
        let count = v.u32_at(36) as usize;
        let frequency = if count != 0 || fields.clone().next().is_some() {
            let list = item(fields, ARRAY_STRUCT, 0)?;
            let nss = item(fields, ARRAY_UINT32, 0)?;
            if nested(list, tag::CHANNEL, 24)? != count || nss.len() / 4 != count {
                return Err(PROTOCOL);
            }
            transport(fields)?;
            if fields.clone().next().is_some()
                && nested(item(fields, ARRAY_STRUCT, 0)?, tag::NDP_CHANNEL_INFO, 4)? != count
            {
                return Err(PROTOCOL);
            }
            (count != 0).then(|| list.u32_at(4))
        } else {
            None
        };
        let decision = match v.u32_at(16) {
            0 => Decision::Accepted,
            1 => Decision::Rejected,
            2 => Decision::Deferred,
            _ => return Err(PROTOCOL),
        };
        Ok(Self::Confirm {
            instance: v.u32_at(4),
            peer: Peer {
                vdev: vdev(v)?,
                mac: mac(&v[8..]),
            },
            decision,
            reason: v.u32_at(28),
            frequency,
        })
    }
}
