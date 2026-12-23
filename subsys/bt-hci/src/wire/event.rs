//! Event packets (Vol 4 Part E §5.4.4 and §7.7) as borrowed views, with
//! the minimum-length checks of `hci_event.c` (`hci_ev_skb_pull`,
//! `hci_le_ev_skb_pull`): an event too short for its fixed part is
//! [`EventError::TooShort`], never a panic.

use super::EVENT_HDR_SIZE;
use super::addr::BdAddr;
use super::opcode::Opcode;

/// `HCI_EV_INQUIRY_COMPLETE`.
pub const EV_INQUIRY_COMPLETE: u8 = 0x01;
/// `HCI_EV_INQUIRY_RESULT`.
pub const EV_INQUIRY_RESULT: u8 = 0x02;
/// `HCI_EV_CONN_COMPLETE`.
pub const EV_CONN_COMPLETE: u8 = 0x03;
/// `HCI_EV_CONN_REQUEST`.
pub const EV_CONN_REQUEST: u8 = 0x04;
/// `HCI_EV_DISCONN_COMPLETE`.
pub const EV_DISCONN_COMPLETE: u8 = 0x05;
/// `HCI_EV_CMD_COMPLETE`.
pub const EV_CMD_COMPLETE: u8 = 0x0e;
/// `HCI_EV_CMD_STATUS`.
pub const EV_CMD_STATUS: u8 = 0x0f;
/// `HCI_EV_HARDWARE_ERROR`.
pub const EV_HARDWARE_ERROR: u8 = 0x10;
/// `HCI_EV_NUM_COMP_PKTS`.
pub const EV_NUM_COMP_PKTS: u8 = 0x13;
/// Data Buffer Overflow (`HCI_EV_DATA_BUFFER_OVERFLOW`... not in Linux's
/// table; spec §7.7.26).
pub const EV_DATA_BUFFER_OVERFLOW: u8 = 0x1a;
/// `HCI_EV_INQUIRY_RESULT_WITH_RSSI`.
pub const EV_INQUIRY_RESULT_WITH_RSSI: u8 = 0x22;
/// `HCI_EV_EXTENDED_INQUIRY_RESULT`.
pub const EV_EXTENDED_INQUIRY_RESULT: u8 = 0x2f;
/// `HCI_EV_LE_META`.
pub const EV_LE_META: u8 = 0x3e;
/// `HCI_EV_VENDOR`.
pub const EV_VENDOR: u8 = 0xff;

/// `HCI_EV_LE_CONN_COMPLETE`.
pub const LE_EV_CONN_COMPLETE: u8 = 0x01;
/// `HCI_EV_LE_ADVERTISING_REPORT`.
pub const LE_EV_ADVERTISING_REPORT: u8 = 0x02;
/// `HCI_EV_LE_CONN_UPDATE_COMPLETE`.
pub const LE_EV_CONN_UPDATE_COMPLETE: u8 = 0x03;
/// `HCI_EV_LE_ENHANCED_CONN_COMPLETE`.
pub const LE_EV_ENHANCED_CONN_COMPLETE: u8 = 0x0a;
/// `HCI_EV_LE_EXT_ADV_REPORT`.
pub const LE_EV_EXT_ADV_REPORT: u8 = 0x0d;

/// `struct hci_event_hdr`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct EventHeader {
    /// Event code.
    pub code: u8,
    /// Parameter bytes that follow.
    pub plen: u8,
}

impl EventHeader {
    /// Decode `b[0..2]`.
    #[inline]
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        let h = b.get(..EVENT_HDR_SIZE)?;
        Some(Self {
            code: h[0],
            plen: h[1],
        })
    }
}

/// Why an event did not decode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EventError {
    /// Shorter than its header, or the header's `plen` disagrees with the
    /// bytes present.
    BadLength {
        /// Bytes present.
        len: usize,
    },
    /// The fixed part of event `code` (or LE subevent) needs more bytes.
    TooShort {
        /// Event code.
        code: u8,
        /// LE subevent, when `code` is `HCI_EV_LE_META`.
        subevent: u8,
        /// Parameter bytes present.
        len: usize,
    },
}

/// A decoded event, borrowing the packet's bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event<'a> {
    /// Inquiry Complete.
    InquiryComplete {
        /// Status.
        status: u8,
    },
    /// Inquiry Result, Inquiry Result with RSSI or Extended Inquiry
    /// Result: iterate for the responses.
    InquiryResult(InquiryResults<'a>),
    /// Connection Complete.
    ConnComplete(ConnComplete),
    /// Connection Request.
    ConnRequest {
        /// Remote address.
        bdaddr: BdAddr,
        /// Class of device.
        dev_class: [u8; 3],
        /// `ACL_LINK`, `SCO_LINK` or `ESCO_LINK`.
        link_type: u8,
    },
    /// Disconnection Complete.
    DisconnComplete {
        /// Status.
        status: u8,
        /// Handle.
        handle: u16,
        /// Reason.
        reason: u8,
    },
    /// Command Complete; `params` are the return parameters (status
    /// first, for every command but a few vendor ones).
    CmdComplete {
        /// Commands the controller can accept now.
        ncmd: u8,
        /// The command completed (0 = credits only).
        opcode: Opcode,
        /// Return parameters.
        params: &'a [u8],
    },
    /// Command Status.
    CmdStatus {
        /// Status.
        status: u8,
        /// Commands the controller can accept now.
        ncmd: u8,
        /// The command.
        opcode: Opcode,
    },
    /// Hardware Error.
    HardwareError {
        /// Vendor code.
        code: u8,
    },
    /// Number Of Completed Packets: iterate for `(handle, count)`.
    NumCompPkts(NumCompleted<'a>),
    /// Data Buffer Overflow.
    DataBufferOverflow {
        /// Link type whose buffers overflowed.
        link_type: u8,
    },
    /// LE Meta event.
    Le(LeEvent<'a>),
    /// Anything else.
    Other {
        /// Event code.
        code: u8,
        /// Parameters.
        params: &'a [u8],
    },
}

/// Connection Complete (§7.7.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ConnComplete {
    /// Status.
    pub status: u8,
    /// Connection handle.
    pub handle: u16,
    /// Remote address.
    pub bdaddr: BdAddr,
    /// `ACL_LINK` or `SCO_LINK`.
    pub link_type: u8,
    /// Encryption enabled.
    pub encr_mode: u8,
}

impl<'a> Event<'a> {
    /// Decode a whole event packet (header included). The header's `plen`
    /// must equal the bytes that follow it.
    pub fn parse(pkt: &'a [u8]) -> Result<Self, EventError> {
        let Some(h) = EventHeader::parse(pkt) else {
            return Err(EventError::BadLength { len: pkt.len() });
        };
        let params = &pkt[EVENT_HDR_SIZE..];
        if params.len() != usize::from(h.plen) {
            return Err(EventError::BadLength { len: pkt.len() });
        }
        Self::parse_params(h.code, params)
    }

    /// Decode event `code` from its parameters.
    pub fn parse_params(code: u8, p: &'a [u8]) -> Result<Self, EventError> {
        let short = |need: usize| {
            if p.len() < need {
                Err(EventError::TooShort {
                    code,
                    subevent: 0,
                    len: p.len(),
                })
            } else {
                Ok(())
            }
        };
        Ok(match code {
            EV_INQUIRY_COMPLETE => {
                short(1)?;
                Self::InquiryComplete { status: p[0] }
            }
            EV_INQUIRY_RESULT | EV_INQUIRY_RESULT_WITH_RSSI | EV_EXTENDED_INQUIRY_RESULT => {
                short(1)?;
                match InquiryResults::new(code, p) {
                    Some(r) => Self::InquiryResult(r),
                    None => {
                        return Err(EventError::TooShort {
                            code,
                            subevent: 0,
                            len: p.len(),
                        });
                    }
                }
            }
            EV_CONN_COMPLETE => {
                short(11)?;
                Self::ConnComplete(ConnComplete {
                    status: p[0],
                    handle: u16::from_le_bytes([p[1], p[2]]) & 0x0fff,
                    bdaddr: BdAddr([p[3], p[4], p[5], p[6], p[7], p[8]]),
                    link_type: p[9],
                    encr_mode: p[10],
                })
            }
            EV_CONN_REQUEST => {
                short(10)?;
                Self::ConnRequest {
                    bdaddr: BdAddr([p[0], p[1], p[2], p[3], p[4], p[5]]),
                    dev_class: [p[6], p[7], p[8]],
                    link_type: p[9],
                }
            }
            EV_DISCONN_COMPLETE => {
                short(4)?;
                Self::DisconnComplete {
                    status: p[0],
                    handle: u16::from_le_bytes([p[1], p[2]]) & 0x0fff,
                    reason: p[3],
                }
            }
            EV_CMD_COMPLETE => {
                short(3)?;
                Self::CmdComplete {
                    ncmd: p[0],
                    opcode: Opcode(u16::from_le_bytes([p[1], p[2]])),
                    params: &p[3..],
                }
            }
            EV_CMD_STATUS => {
                short(4)?;
                Self::CmdStatus {
                    status: p[0],
                    ncmd: p[1],
                    opcode: Opcode(u16::from_le_bytes([p[2], p[3]])),
                }
            }
            EV_HARDWARE_ERROR => {
                short(1)?;
                Self::HardwareError { code: p[0] }
            }
            EV_NUM_COMP_PKTS => {
                short(1)?;
                let n = usize::from(p[0]);
                // `hci_ev_skb_pull(.., flex_array_size(ev, handles, ev->num))`.
                short(1 + 4 * n)?;
                Self::NumCompPkts(NumCompleted {
                    entries: &p[1..=4 * n],
                })
            }
            EV_DATA_BUFFER_OVERFLOW => {
                short(1)?;
                Self::DataBufferOverflow { link_type: p[0] }
            }
            EV_LE_META => {
                short(1)?;
                Self::Le(LeEvent::parse(p[0], &p[1..])?)
            }
            _ => Self::Other { code, params: p },
        })
    }
}

/// The `(handle, count)` pairs of a Number Of Completed Packets event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NumCompleted<'a> {
    entries: &'a [u8],
}

impl<'a> NumCompleted<'a> {
    /// Pairs in the event.
    #[inline]
    #[must_use]
    pub const fn len(&self) -> usize {
        self.entries.len() / 4
    }
    /// Is the event empty?
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
    /// The pairs, handle masked to 12 bits.
    pub fn iter(&self) -> impl Iterator<Item = (u16, u16)> + 'a {
        self.entries.as_chunks::<4>().0.iter().map(|c| {
            (
                u16::from_le_bytes([c[0], c[1]]) & 0x0fff,
                u16::from_le_bytes([c[2], c[3]]),
            )
        })
    }
}

/// One inquiry response, from any of the three result events
/// (`struct inquiry_data` as `hci_inquiry_cache_update` stores it).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct InquiryResponse {
    /// Address.
    pub bdaddr: BdAddr,
    /// Page scan repetition mode.
    pub pscan_rep_mode: u8,
    /// Page scan period mode.
    pub pscan_period_mode: u8,
    /// Page scan mode (0 when the event does not carry it).
    pub pscan_mode: u8,
    /// Class of device.
    pub dev_class: [u8; 3],
    /// Clock offset.
    pub clock_offset: u16,
    /// RSSI, when the event carries it.
    pub rssi: Option<i8>,
    /// SSP mode (1 for an Extended Inquiry Result).
    pub ssp_mode: u8,
}

/// The responses of an inquiry result event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InquiryResults<'a> {
    code: u8,
    num: u8,
    stride: usize,
    body: &'a [u8],
}

impl<'a> InquiryResults<'a> {
    /// `hci_inquiry_result_evt` (14-byte `inquiry_info`),
    /// `hci_inquiry_result_with_rssi_evt` (14-byte `inquiry_info_rssi`, or
    /// 15-byte `inquiry_info_rssi_pscan` when the length says so) and
    /// `hci_extended_inquiry_result_evt` (254-byte `extended_inquiry_info`).
    /// `None` when the length does not fit `num` entries of any form.
    fn new(code: u8, p: &'a [u8]) -> Option<Self> {
        let num = *p.first()?;
        let body = &p[1..];
        let n = usize::from(num);
        let stride = match code {
            EV_INQUIRY_RESULT_WITH_RSSI if n > 0 && body.len() == n * 15 => 15,
            EV_INQUIRY_RESULT | EV_INQUIRY_RESULT_WITH_RSSI => 14,
            _ => 254,
        };
        if body.len() < n * stride {
            return None;
        }
        Some(Self {
            code,
            num,
            stride,
            body,
        })
    }

    /// The event code it came from.
    #[inline]
    #[must_use]
    pub const fn code(&self) -> u8 {
        self.code
    }

    /// Number of responses.
    #[inline]
    #[must_use]
    pub const fn len(&self) -> usize {
        self.num as usize
    }

    /// No responses?
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.num == 0
    }

    /// The EIR data of response `i` of an Extended Inquiry Result.
    #[must_use]
    pub fn eir(&self, i: usize) -> Option<&'a [u8]> {
        if self.code != EV_EXTENDED_INQUIRY_RESULT || i >= self.len() {
            return None;
        }
        let e = &self.body[i * 254..(i + 1) * 254];
        Some(&e[14..254])
    }

    /// The responses.
    pub fn iter(&self) -> impl Iterator<Item = InquiryResponse> + 'a {
        let (code, stride) = (self.code, self.stride);
        self.body
            .chunks_exact(stride)
            .take(self.len())
            .map(move |e| {
                let bdaddr = BdAddr([e[0], e[1], e[2], e[3], e[4], e[5]]);
                match (code, stride) {
                    (EV_INQUIRY_RESULT, _) => InquiryResponse {
                        bdaddr,
                        pscan_rep_mode: e[6],
                        pscan_period_mode: e[7],
                        pscan_mode: e[8],
                        dev_class: [e[9], e[10], e[11]],
                        clock_offset: u16::from_le_bytes([e[12], e[13]]),
                        rssi: None,
                        ssp_mode: 0,
                    },
                    (EV_INQUIRY_RESULT_WITH_RSSI, 15) => InquiryResponse {
                        bdaddr,
                        pscan_rep_mode: e[6],
                        pscan_period_mode: e[7],
                        pscan_mode: e[8],
                        dev_class: [e[9], e[10], e[11]],
                        clock_offset: u16::from_le_bytes([e[12], e[13]]),
                        rssi: Some(e[14].cast_signed()),
                        ssp_mode: 0,
                    },
                    _ => InquiryResponse {
                        bdaddr,
                        pscan_rep_mode: e[6],
                        pscan_period_mode: e[7],
                        pscan_mode: 0,
                        dev_class: [e[8], e[9], e[10]],
                        clock_offset: u16::from_le_bytes([e[11], e[12]]),
                        rssi: Some(e[13].cast_signed()),
                        ssp_mode: u8::from(code == EV_EXTENDED_INQUIRY_RESULT),
                    },
                }
            })
    }
}

/// LE Connection Complete / LE Enhanced Connection Complete (§7.7.65.1,
/// §7.7.65.10).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct LeConnComplete {
    /// Status.
    pub status: u8,
    /// Connection handle.
    pub handle: u16,
    /// `HCI_ROLE_MASTER` (0) or `HCI_ROLE_SLAVE` (1).
    pub role: u8,
    /// Peer address type.
    pub peer_addr_type: u8,
    /// Peer address.
    pub peer_addr: BdAddr,
    /// Local resolvable private address (enhanced only).
    pub local_rpa: Option<BdAddr>,
    /// Connection interval (1.25 ms units).
    pub interval: u16,
    /// Peripheral latency.
    pub latency: u16,
    /// Supervision timeout (10 ms units).
    pub supervision_timeout: u16,
    /// Central clock accuracy.
    pub clk_accuracy: u8,
}

/// A decoded LE meta subevent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeEvent<'a> {
    /// LE Connection Complete or LE Enhanced Connection Complete.
    ConnComplete(LeConnComplete),
    /// LE Advertising Report or LE Extended Advertising Report: iterate
    /// for the reports.
    AdvertisingReport(AdvReports<'a>),
    /// LE Connection Update Complete.
    ConnUpdateComplete {
        /// Status.
        status: u8,
        /// Handle.
        handle: u16,
        /// New interval.
        interval: u16,
        /// New latency.
        latency: u16,
        /// New supervision timeout.
        supervision_timeout: u16,
    },
    /// Any other subevent.
    Other {
        /// Subevent code.
        subevent: u8,
        /// Its parameters.
        params: &'a [u8],
    },
}

impl<'a> LeEvent<'a> {
    /// Decode subevent `sub` from its parameters (the bytes after the
    /// subevent code).
    pub fn parse(sub: u8, p: &'a [u8]) -> Result<Self, EventError> {
        let short = |need: usize| {
            if p.len() < need {
                Err(EventError::TooShort {
                    code: EV_LE_META,
                    subevent: sub,
                    len: p.len(),
                })
            } else {
                Ok(())
            }
        };
        let u16_at = |i: usize| u16::from_le_bytes([p[i], p[i + 1]]);
        let addr_at = |i: usize| BdAddr([p[i], p[i + 1], p[i + 2], p[i + 3], p[i + 4], p[i + 5]]);
        Ok(match sub {
            LE_EV_CONN_COMPLETE => {
                short(18)?;
                Self::ConnComplete(LeConnComplete {
                    status: p[0],
                    handle: u16_at(1) & 0x0fff,
                    role: p[3],
                    peer_addr_type: p[4],
                    peer_addr: addr_at(5),
                    local_rpa: None,
                    interval: u16_at(11),
                    latency: u16_at(13),
                    supervision_timeout: u16_at(15),
                    clk_accuracy: p[17],
                })
            }
            LE_EV_ENHANCED_CONN_COMPLETE => {
                short(30)?;
                Self::ConnComplete(LeConnComplete {
                    status: p[0],
                    handle: u16_at(1) & 0x0fff,
                    role: p[3],
                    peer_addr_type: p[4],
                    peer_addr: addr_at(5),
                    local_rpa: Some(addr_at(11)),
                    interval: u16_at(23),
                    latency: u16_at(25),
                    supervision_timeout: u16_at(27),
                    clk_accuracy: p[29],
                })
            }
            LE_EV_ADVERTISING_REPORT => {
                short(1)?;
                Self::AdvertisingReport(AdvReports {
                    num: p[0],
                    extended: false,
                    body: &p[1..],
                })
            }
            LE_EV_EXT_ADV_REPORT => {
                short(1)?;
                Self::AdvertisingReport(AdvReports {
                    num: p[0],
                    extended: true,
                    body: &p[1..],
                })
            }
            LE_EV_CONN_UPDATE_COMPLETE => {
                short(9)?;
                Self::ConnUpdateComplete {
                    status: p[0],
                    handle: u16_at(1) & 0x0fff,
                    interval: u16_at(3),
                    latency: u16_at(5),
                    supervision_timeout: u16_at(7),
                }
            }
            _ => Self::Other {
                subevent: sub,
                params: p,
            },
        })
    }
}

/// `HCI_MAX_AD_LENGTH`: a legacy advertising report's data limit.
pub const MAX_AD_LENGTH: usize = 31;

/// `ext_evt_type_to_legacy`. `None` is Linux's `LE_ADV_INVALID`.
#[must_use]
pub const fn legacy_adv_type(ext: u16) -> Option<u8> {
    // The data status (bits 5 and 6) says whether more data follows.
    let pdu = ext & 0x1f;
    Some(match pdu {
        0 | 0x10 => 0x03,    // LE_ADV_NONCONN_IND
        0x13 => 0x00,        // LE_ADV_IND
        0x15 => 0x01,        // LE_ADV_DIRECT_IND
        0x12 => 0x02,        // LE_ADV_SCAN_IND
        0x1a | 0x1b => 0x04, // LE_ADV_SCAN_RSP
        _ if pdu & 0x10 != 0 => return None,
        _ if pdu & 0x05 == 0x05 => 0x01,
        _ if pdu & 0x01 != 0 => 0x00,
        _ if pdu & 0x08 != 0 => 0x04,
        _ if pdu & 0x02 != 0 => 0x02,
        _ => 0x03,
    })
}

/// One advertising report (`struct hci_ev_le_advertising_info` or what
/// `hci_le_ext_adv_report_evt` keeps of `struct hci_ev_le_ext_adv_info`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct AdvReport<'a> {
    /// `LE_ADV_IND` .., for extended reports by [`legacy_adv_type`].
    pub evt_type: u8,
    /// Address type.
    pub addr_type: u8,
    /// Address.
    pub addr: BdAddr,
    /// Advertising data: at most [`MAX_AD_LENGTH`] bytes in a legacy
    /// report. An extended one may carry a part of a longer whole.
    pub data: &'a [u8],
    /// RSSI (127 = not available).
    pub rssi: i8,
}

impl<'a> AdvReport<'a> {
    /// Take a legacy report off the front.
    fn legacy(b: &'a [u8]) -> Option<(Option<Self>, &'a [u8])> {
        let (head, rest) = b.split_first_chunk::<9>()?;
        let len = usize::from(head[8]);
        // Linux: `info->length <= max_adv_len(hdev)` and room for RSSI.
        if len > MAX_AD_LENGTH || rest.len() < len + 1 {
            return None;
        }
        let r = Self {
            evt_type: head[0],
            addr_type: head[1],
            addr: BdAddr([head[2], head[3], head[4], head[5], head[6], head[7]]),
            data: &rest[..len],
            rssi: rest[len].cast_signed(),
        };
        Some((Some(r), &rest[len + 1..]))
    }

    /// Take an extended report off the front. It comes without a report
    /// if its type is unknown.
    fn extended(b: &'a [u8]) -> Option<(Option<Self>, &'a [u8])> {
        let (head, rest) = b.split_first_chunk::<24>()?;
        let data = rest.get(..usize::from(head[23]))?;
        let kind = legacy_adv_type(u16::from_le_bytes([head[0], head[1]]));
        let r = kind.map(|evt_type| Self {
            evt_type,
            addr_type: head[2],
            addr: BdAddr([head[3], head[4], head[5], head[6], head[7], head[8]]),
            data,
            rssi: head[13].cast_signed(),
        });
        Some((r, &rest[data.len()..]))
    }
}

/// The reports of an LE (Extended) Advertising Report event. Iteration
/// stops at the first report that does not fit (Linux
/// `hci_le_adv_report_evt` drops the rest: "Malicious advertising data").
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AdvReports<'a> {
    num: u8,
    extended: bool,
    body: &'a [u8],
}

impl<'a> AdvReports<'a> {
    /// Reports the event announces.
    #[inline]
    #[must_use]
    pub const fn announced(&self) -> usize {
        self.num as usize
    }

    /// The well-formed reports, in order.
    pub fn iter(&self) -> impl Iterator<Item = AdvReport<'a>> + 'a {
        let mut rest = self.body;
        let mut left = self.num;
        let extended = self.extended;
        core::iter::from_fn(move || {
            while left != 0 {
                let next = if extended {
                    AdvReport::extended(rest)
                } else {
                    AdvReport::legacy(rest)
                };
                let Some((report, after)) = next else {
                    left = 0;
                    return None;
                };
                rest = after;
                left -= 1;
                if report.is_some() {
                    return report;
                }
            }
            None
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    #[test]
    fn command_complete() {
        let pkt = [0x0e, 0x04, 0x01, 0x03, 0x0c, 0x00];
        assert_eq!(
            Event::parse(&pkt),
            Ok(Event::CmdComplete {
                ncmd: 1,
                opcode: Opcode::RESET,
                params: &[0]
            })
        );
        assert_eq!(
            Event::parse(&pkt[..5]),
            Err(EventError::BadLength { len: 5 })
        );
        assert_eq!(
            Event::parse(&[0x0e, 0x02, 1, 2]),
            Err(EventError::TooShort {
                code: 0x0e,
                subevent: 0,
                len: 2
            })
        );
    }

    #[test]
    fn nocp_and_status() {
        let p = [0x13, 0x09, 2, 0x01, 0x00, 3, 0, 0x02, 0x10, 1, 0];
        let Ok(Event::NumCompPkts(n)) = Event::parse(&p) else {
            panic!()
        };
        assert_eq!(n.iter().collect::<Vec<_>>(), [(1, 3), (2, 1)]);
        // A count that does not fit is dropped, as hci_ev_skb_pull does.
        assert!(Event::parse(&[0x13, 0x03, 2, 1, 0]).is_err());
        let s = [0x0f, 0x04, 0x00, 0x01, 0x01, 0x04];
        assert_eq!(
            Event::parse(&s),
            Ok(Event::CmdStatus {
                status: 0,
                ncmd: 1,
                opcode: Opcode::INQUIRY
            })
        );
    }

    #[test]
    fn inquiry_results_three_forms() {
        let mut p = [0u8; 1 + 15];
        p[0] = 1;
        p[1..7].copy_from_slice(&[1, 2, 3, 4, 5, 6]);
        p[15] = 0xc4;
        let Ok(Event::InquiryResult(r)) = Event::parse_params(EV_INQUIRY_RESULT_WITH_RSSI, &p)
        else {
            panic!()
        };
        let v: Vec<_> = r.iter().collect();
        assert_eq!(v.len(), 1);
        assert_eq!(v[0].rssi, Some(-60));
        let Ok(Event::InquiryResult(r)) =
            Event::parse_params(EV_INQUIRY_RESULT_WITH_RSSI, &p[..15])
        else {
            panic!()
        };
        assert_eq!(r.iter().next().unwrap().rssi, Some(0));
        let mut e = [0u8; 255];
        e[0] = 1;
        e[14] = 0xd0;
        e[15] = 9;
        let Ok(Event::InquiryResult(r)) = Event::parse_params(EV_EXTENDED_INQUIRY_RESULT, &e)
        else {
            panic!()
        };
        assert_eq!(r.iter().next().unwrap().rssi, Some(-48));
        assert_eq!(r.eir(0).unwrap()[0], 9);
        assert!(Event::parse_params(EV_EXTENDED_INQUIRY_RESULT, &e[..200]).is_err());
    }

    #[test]
    fn adv_reports_stop_at_malformed() {
        let mut p = std::vec![0x02, 2];
        p.extend_from_slice(&[0, 1, 1, 2, 3, 4, 5, 6, 3, 0xa, 0xb, 0xc, 0xc8]);
        p.extend_from_slice(&[0, 0, 1, 2, 3, 4, 5, 6, 40]);
        let Ok(Event::Le(LeEvent::AdvertisingReport(r))) = Event::parse_params(EV_LE_META, &p)
        else {
            panic!()
        };
        let v: Vec<_> = r.iter().collect();
        assert_eq!(v.len(), 1);
        assert_eq!(v[0].data, &[0xa, 0xb, 0xc]);
        assert_eq!(v[0].rssi, -56);
        assert_eq!(r.announced(), 2);
    }

    #[test]
    fn extended_adv_reports() {
        let one = |kind: u16, last: u8, data: &[u8]| {
            let mut r = kind.to_le_bytes().to_vec();
            r.extend_from_slice(&[1, last, 2, 3, 4, 5, 6, 1, 0, 0xff, 127, 0xc8]);
            r.extend_from_slice(&[0; 9]);
            r.push(data.len() as u8);
            r.extend_from_slice(data);
            r
        };
        let mut p = std::vec![LE_EV_EXT_ADV_REPORT, 4];
        p.extend(one(0x0013, 1, &[7; 40]));
        p.extend(one(0x001f, 2, &[1])); // Not a type.
        p.extend(one(0x001b, 3, &[]));
        p.extend(one(0x0013, 4, &[1, 2]));
        p.pop();
        let Ok(Event::Le(LeEvent::AdvertisingReport(r))) = Event::parse_params(EV_LE_META, &p)
        else {
            panic!()
        };
        let v: Vec<_> = r.iter().collect();
        assert_eq!(v.len(), 2);
        assert_eq!((v[0].evt_type, v[0].addr_type, v[0].rssi), (0, 1, -56));
        assert_eq!(v[0].addr, BdAddr([1, 2, 3, 4, 5, 6]));
        assert_eq!(v[0].data, &[7; 40]);
        assert_eq!((v[1].evt_type, v[1].addr.0[0]), (4, 3));
        assert!(v[1].data.is_empty());
    }

    #[test]
    fn extended_types_as_linux_names_them() {
        for (ext, legacy) in [
            (0x00, Some(3)),
            (0x20, Some(3)),
            (0x01, Some(0)),
            (0x05, Some(1)),
            (0x02, Some(2)),
            (0x08, Some(4)),
            (0x04, Some(3)),
            (0x10, Some(3)),
            (0x12, Some(2)),
            (0x13, Some(0)),
            (0x15, Some(1)),
            (0x1a, Some(4)),
            (0x1b, Some(4)),
            (0x11, None),
        ] {
            assert_eq!(legacy_adv_type(ext), legacy, "{ext:#x}");
        }
    }

    proptest! {
        /// Every byte string decodes or is rejected; nothing panics, and
        /// whatever iterator a decoded event offers stays in bounds.
        #[test]
        fn parse_total(code in any::<u8>(), sub in any::<u8>(), body in proptest::collection::vec(any::<u8>(), 0..300)) {
            let mut p = body.clone();
            if code == EV_LE_META && !p.is_empty() { p[0] = sub; }
            match Event::parse_params(code, &p) {
                Ok(Event::InquiryResult(r)) => { prop_assert!(r.iter().count() <= r.len()); }
                Ok(Event::NumCompPkts(n)) => { prop_assert_eq!(n.iter().count(), n.len()); }
                Ok(Event::Le(LeEvent::AdvertisingReport(r))) => {
                    let most = if r.extended { 255 } else { MAX_AD_LENGTH };
                    for a in r.iter() { prop_assert!(a.data.len() <= most); }
                }
                _ => {}
            }
            if body.len() <= 255 {
                let mut pkt = std::vec![code, body.len() as u8];
                pkt.extend_from_slice(&body);
                let _ = Event::parse(&pkt);
            }
        }
    }
}
