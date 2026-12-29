//! A virtual USB device the model's root hub ports accept: speed,
//! descriptors, the standard requests enumeration needs, and a bulk
//! loopback pair (EP1 OUT feeds EP1 IN). Fault switches make the next
//! request stall, return a short packet, fail with a transaction error, or
//! never produce data.

use std::collections::VecDeque;

#[cfg(feature = "classes")]
mod classes;
mod target;
pub(crate) use target::Target;

/// Device speed, as a PORTSC Port Speed ID (default PSIV assignments).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeviceSpeed {
    /// Low speed (PSIV 2).
    Low,
    /// Full speed (PSIV 1).
    Full,
    /// High speed (PSIV 3).
    High,
    /// SuperSpeed (PSIV 4).
    Super,
    /// SuperSpeedPlus (PSIV 5).
    SuperPlus,
}

impl DeviceSpeed {
    /// The Port Speed ID PORTSC reports.
    pub const fn psiv(self) -> u32 {
        match self {
            Self::Full => 1,
            Self::Low => 2,
            Self::High => 3,
            Self::Super => 4,
            Self::SuperPlus => 5,
        }
    }
    /// Is this a USB 3 speed (only attachable to a USB 3 port)?
    pub const fn is_usb3(self) -> bool {
        matches!(self, Self::Super | Self::SuperPlus)
    }
    /// The device's real EP0 max packet size.
    pub const fn ep0_max_packet(self) -> u16 {
        match self {
            Self::Low | Self::Full => 8,
            Self::High => 64,
            Self::Super | Self::SuperPlus => 512,
        }
    }
    /// bMaxPacketSize0 as the device descriptor encodes it.
    pub const fn b_max_packet_size0(self) -> u8 {
        match self {
            Self::Low | Self::Full => 8,
            Self::High => 64,
            Self::Super | Self::SuperPlus => 9,
        }
    }
    /// Bulk max packet size for the loopback endpoints.
    pub const fn bulk_max_packet(self) -> u16 {
        match self {
            Self::Low => 8,
            Self::Full => 64,
            Self::High => 512,
            Self::Super | Self::SuperPlus => 1024,
        }
    }
}

/// Fault switches on the device. Each `next_*` fires once and clears.
#[derive(Debug, Clone, Default)]
pub struct DeviceFaults {
    /// STALL the next control request (protocol stall on EP0).
    pub stall_next_control: bool,
    /// STALL the next bulk OUT packet; the endpoint stays halted until
    /// CLEAR_FEATURE(ENDPOINT_HALT).
    pub stall_next_bulk_out: bool,
    /// STALL the next bulk IN packet.
    pub stall_next_bulk_in: bool,
    /// Deliver at most this many bytes on the next bulk IN TD, as a short
    /// packet.
    pub short_next_bulk_in: Option<usize>,
    /// Report a USB Transaction Error (three failed attempts) on the next
    /// bulk transaction.
    pub transaction_error_next_bulk: bool,
    /// Never answer bulk IN (NAK forever): the TD stays pending.
    pub nak_bulk_in: bool,
}

/// A virtual device.
#[derive(Debug, Clone)]
pub struct VirtualDevice {
    /// Speed.
    pub speed: DeviceSpeed,
    /// Vendor ID.
    pub vendor_id: u16,
    /// Product ID.
    pub product_id: u16,
    /// Current address (0 after reset).
    pub address: u8,
    /// Selected configuration (0 = unconfigured).
    pub configuration: u8,
    /// Bytes written to EP1 OUT and not yet read from EP1 IN.
    pub loopback: VecDeque<u8>,
    /// Device-side halt of the bulk endpoints (address → halted).
    pub halted_eps: Vec<u8>,
    /// Fault switches.
    pub faults: DeviceFaults,
    /// Standard requests seen, for assertions: (bmRequestType, bRequest, wValue).
    pub requests: Vec<(u8, u8, u16)>,
    /// Bytes received on EP1 OUT in total.
    pub bytes_out: u64,
    /// Bytes sent on EP1 IN in total.
    pub bytes_in: u64,
    /// SuperSpeed only: the bulk pair's companion MaxStreams exponent
    /// (`2^n` streams; 0 = none). Stream `s` of EP1 OUT feeds stream `s`
    /// of EP1 IN.
    pub max_streams_exp: u8,
    /// Per-stream loopback queues (index = stream ID).
    pub stream_loopback: Vec<VecDeque<u8>>,
    /// Adds an isochronous loopback pair, EP2 OUT feeding EP2 IN; an IN
    /// packet with nothing queued is a zero-length packet, never a NAK.
    pub isoch: bool,
    /// Bytes written to EP2 OUT and not yet read from EP2 IN.
    pub isoch_loopback: VecDeque<u8>,
    /// Zero-length bulk OUT packets received (the `URB_ZERO_PACKET` TD).
    pub zero_length_out: u32,
    strings: Vec<String>,
    #[cfg(feature = "classes")]
    function: Option<classes::Function>,
}

/// Device-side outcome of a bulk packet.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BulkResult {
    /// Accepted (OUT) or data (IN); IN may be shorter than asked.
    Ok(Vec<u8>),
    /// NAK: no data yet (IN) or not ready; retry later.
    Nak,
    /// STALL.
    Stall,
    /// The device exceeded the size of the IN buffer.
    Babble,
    /// Three transaction failures.
    TransactionError,
}

/// Device-side outcome of a control request.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ControlResult {
    /// Accepted; `data` is what an IN data stage returns (truncated to
    /// wLength by the caller).
    Ok(Vec<u8>),
    /// STALL (request error).
    Stall,
}

impl VirtualDevice {
    /// The EP1 OUT endpoint address.
    pub const EP_OUT: u8 = 0x01;
    /// The EP1 IN endpoint address.
    pub const EP_IN: u8 = 0x81;

    /// A loopback device at `speed`.
    pub fn new(speed: DeviceSpeed) -> Self {
        Self {
            speed,
            vendor_id: 0x1d6b,
            product_id: 0x0104,
            address: 0,
            configuration: 0,
            loopback: VecDeque::new(),
            halted_eps: Vec::new(),
            faults: DeviceFaults::default(),
            requests: Vec::new(),
            bytes_out: 0,
            bytes_in: 0,
            max_streams_exp: 0,
            stream_loopback: Vec::new(),
            isoch: false,
            isoch_loopback: VecDeque::new(),
            zero_length_out: 0,
            #[cfg(feature = "classes")]
            function: None,
            strings: vec!["halos-xhci".into(), "loopback".into(), "0001".into()],
        }
    }

    /// The isochronous EP2 OUT address (with [`isoch`](Self::isoch)).
    pub const ISO_OUT: u8 = 0x02;
    /// The isochronous EP2 IN address.
    pub const ISO_IN: u8 = 0x82;

    /// The same device with `2^exp` streams on its SuperSpeed bulk pair.
    #[must_use]
    pub fn with_streams(mut self, exp: u8) -> Self {
        self.max_streams_exp = exp;
        self
    }

    /// The same device with the isochronous loopback pair.
    #[must_use]
    pub fn with_isoch(mut self) -> Self {
        self.isoch = true;
        self
    }

    /// Isochronous max packet size at this speed.
    pub const fn isoch_max_packet(&self) -> u16 {
        match self.speed {
            DeviceSpeed::Low | DeviceSpeed::Full => 192,
            _ => 1024,
        }
    }

    /// Reset (port reset): address 0, unconfigured, loopback cleared.
    pub fn reset(&mut self) {
        #[cfg(feature = "classes")]
        if let Some(f) = &mut self.function {
            f.device.bus_reset();
        }
        self.address = 0;
        self.configuration = 0;
        self.loopback.clear();
        self.stream_loopback.clear();
        self.isoch_loopback.clear();
        self.halted_eps.clear();
    }

    /// The 18-byte device descriptor.
    pub fn device_descriptor(&self) -> [u8; 18] {
        #[cfg(feature = "classes")]
        if let Some(f) = &self.function {
            return f.device.device_descriptor();
        }
        let bcd_usb: u16 = match self.speed {
            DeviceSpeed::Low | DeviceSpeed::Full => 0x0110,
            DeviceSpeed::High => 0x0200,
            DeviceSpeed::Super => 0x0300,
            DeviceSpeed::SuperPlus => 0x0310,
        };
        let mut d = [0u8; 18];
        d[0] = 18;
        d[1] = 1;
        d[2..4].copy_from_slice(&bcd_usb.to_le_bytes());
        d[4] = 0xff; // vendor specific
        d[7] = self.speed.b_max_packet_size0();
        d[8..10].copy_from_slice(&self.vendor_id.to_le_bytes());
        d[10..12].copy_from_slice(&self.product_id.to_le_bytes());
        d[12..14].copy_from_slice(&0x0100u16.to_le_bytes());
        d[14] = 1;
        d[15] = 2;
        d[16] = 3;
        d[17] = 1;
        d
    }

    /// The configuration descriptor with one interface and the two bulk
    /// endpoints (plus SuperSpeed companions for USB 3 speeds).
    pub fn config_descriptor(&self) -> Vec<u8> {
        #[cfg(feature = "classes")]
        if let Some(f) = &self.function {
            return f.device.config_descriptor();
        }
        let mps = self.speed.bulk_max_packet().to_le_bytes();
        let mut v = vec![9, 2, 0, 0, 1, 1, 0, 0x80, 50];
        let neps = if self.isoch { 4 } else { 2 };
        v.extend_from_slice(&[9, 4, 0, 0, neps, 0xff, 0, 0, 0]);
        for addr in [Self::EP_OUT, Self::EP_IN] {
            v.extend_from_slice(&[7, 5, addr, 2, mps[0], mps[1], 0]);
            if self.speed.is_usb3() {
                // bMaxBurst 3, MaxStreams, no bytes per interval.
                v.extend_from_slice(&[6, 0x30, 3, self.max_streams_exp & 0x1f, 0, 0]);
            }
        }
        if self.isoch {
            let m = self.isoch_max_packet().to_le_bytes();
            for addr in [Self::ISO_OUT, Self::ISO_IN] {
                // Isochronous, no synchronisation, every (micro)frame.
                v.extend_from_slice(&[7, 5, addr, 1, m[0], m[1], 1]);
                if self.speed.is_usb3() {
                    // bMaxBurst 0, Mult 0, wBytesPerInterval = max packet.
                    v.extend_from_slice(&[6, 0x30, 0, 0, m[0], m[1]]);
                }
            }
        }
        let total = (v.len() as u16).to_le_bytes();
        v[2] = total[0];
        v[3] = total[1];
        v
    }

    /// A string descriptor (index 0 is the language list).
    pub fn string_descriptor(&self, index: u8) -> Option<Vec<u8>> {
        if index == 0 {
            return Some(vec![4, 3, 0x09, 0x04]);
        }
        let s = self.strings.get(index as usize - 1)?;
        let mut v = vec![0, 3];
        for u in s.encode_utf16() {
            v.extend_from_slice(&u.to_le_bytes());
        }
        v[0] = v.len() as u8;
        Some(v)
    }

    /// Handle a SETUP packet. `data_out` is the OUT data stage payload (empty
    /// for IN and no-data requests).
    pub fn control(&mut self, setup: [u8; 8], data_out: &[u8]) -> ControlResult {
        let request_type = setup[0];
        let request = setup[1];
        let value = u16::from_le_bytes([setup[2], setup[3]]);
        let index = u16::from_le_bytes([setup[4], setup[5]]);
        let length = u16::from_le_bytes([setup[6], setup[7]]);
        self.requests.push((request_type, request, value));
        if self.faults.stall_next_control {
            self.faults.stall_next_control = false;
            return ControlResult::Stall;
        }
        #[cfg(feature = "classes")]
        if let Some(f) = &mut self.function {
            let ret = f.control(setup, data_out);
            self.address = f.device.address;
            self.configuration = f.device.configuration;
            return ret;
        }
        let _ = data_out;
        let standard = request_type & 0x60 == 0;
        if !standard {
            return ControlResult::Stall;
        }
        let truncate = |mut v: Vec<u8>| {
            v.truncate(length as usize);
            ControlResult::Ok(v)
        };
        match request {
            // GET_STATUS
            0x00 => match request_type & 0x1f {
                0 => truncate(vec![0, 0]),
                2 => {
                    let halted = self.halted_eps.contains(&(index as u8));
                    truncate(vec![u8::from(halted), 0])
                }
                _ => truncate(vec![0, 0]),
            },
            // CLEAR_FEATURE(ENDPOINT_HALT)
            0x01 if request_type & 0x1f == 2 && value == 0 => {
                self.halted_eps.retain(|&e| e != index as u8);
                ControlResult::Ok(Vec::new())
            }
            // SET_FEATURE: accept
            0x03 => ControlResult::Ok(Vec::new()),
            // SET_ADDRESS: the xHC issues it from Address Device.
            0x05 => {
                self.address = value as u8;
                ControlResult::Ok(Vec::new())
            }
            // GET_DESCRIPTOR
            0x06 => {
                let kind = (value >> 8) as u8;
                let idx = value as u8;
                match kind {
                    1 => truncate(self.device_descriptor().to_vec()),
                    2 => truncate(self.config_descriptor()),
                    3 => self
                        .string_descriptor(idx)
                        .map_or(ControlResult::Stall, truncate),
                    // BOS for USB 3: a minimal one with no capabilities.
                    0x0f if self.speed.is_usb3() => truncate(vec![5, 0x0f, 5, 0, 0]),
                    _ => ControlResult::Stall,
                }
            }
            // GET_CONFIGURATION
            0x08 => truncate(vec![self.configuration]),
            // SET_CONFIGURATION
            0x09 => {
                if value > 1 {
                    return ControlResult::Stall;
                }
                self.configuration = value as u8;
                self.loopback.clear();
                ControlResult::Ok(Vec::new())
            }
            // GET_INTERFACE / SET_INTERFACE
            0x0a => truncate(vec![0]),
            0x0b => ControlResult::Ok(Vec::new()),
            // SET_SEL, SET_ISOCH_DELAY (USB 3)
            0x30 | 0x31 => ControlResult::Ok(Vec::new()),
            _ => ControlResult::Stall,
        }
    }

    /// [`bulk_out`](Self::bulk_out) on stream `stream` (0: no streams).
    pub fn bulk_out_stream(&mut self, ep: u8, stream: u16, data: &[u8]) -> BulkResult {
        #[cfg(feature = "classes")]
        if let Some(f) = &mut self.function {
            return f.transfer(ep, stream, data, 0);
        }
        if stream == 0 {
            return self.loopback_out(ep, data);
        }
        if ep != Self::EP_OUT || self.configuration == 0 || self.max_streams_exp == 0 {
            return BulkResult::Stall;
        }
        let s = usize::from(stream);
        if self.stream_loopback.len() <= s {
            self.stream_loopback.resize_with(s + 1, VecDeque::new);
        }
        self.stream_loopback[s].extend(data);
        self.bytes_out += data.len() as u64;
        BulkResult::Ok(Vec::new())
    }

    /// [`bulk_in`](Self::bulk_in) on stream `stream`: NAK until that
    /// stream's OUT data arrived.
    pub fn bulk_in_stream(&mut self, ep: u8, stream: u16, max: usize) -> BulkResult {
        #[cfg(feature = "classes")]
        if let Some(f) = &mut self.function {
            return f.transfer(ep, stream, &[], max);
        }
        if stream == 0 {
            return self.loopback_in(ep, max);
        }
        if ep != Self::EP_IN || self.configuration == 0 || self.max_streams_exp == 0 {
            return BulkResult::Stall;
        }
        let Some(q) = self.stream_loopback.get_mut(usize::from(stream)) else {
            return BulkResult::Nak;
        };
        if q.is_empty() {
            return BulkResult::Nak;
        }
        let n = max.min(q.len());
        let v: Vec<u8> = q.drain(..n).collect();
        self.bytes_in += v.len() as u64;
        BulkResult::Ok(v)
    }

    /// A bulk OUT packet arrived on `ep` (address with direction bit clear).
    pub fn bulk_out(&mut self, ep: u8, data: &[u8]) -> BulkResult {
        self.bulk_out_stream(ep, 0, data)
    }

    fn loopback_out(&mut self, ep: u8, data: &[u8]) -> BulkResult {
        if data.is_empty() {
            self.zero_length_out += 1;
        }
        if self.isoch && ep == Self::ISO_OUT && self.configuration != 0 {
            self.isoch_loopback.extend(data);
            return BulkResult::Ok(Vec::new());
        }
        if ep != Self::EP_OUT || self.configuration == 0 {
            return BulkResult::Stall;
        }
        if self.faults.transaction_error_next_bulk {
            self.faults.transaction_error_next_bulk = false;
            return BulkResult::TransactionError;
        }
        if self.faults.stall_next_bulk_out {
            self.faults.stall_next_bulk_out = false;
            self.halted_eps.push(ep);
            return BulkResult::Stall;
        }
        if self.halted_eps.contains(&ep) {
            return BulkResult::Stall;
        }
        self.loopback.extend(data);
        self.bytes_out += data.len() as u64;
        BulkResult::Ok(Vec::new())
    }

    /// The host asks for up to `max` bytes on bulk IN `ep`.
    pub fn bulk_in(&mut self, ep: u8, max: usize) -> BulkResult {
        self.bulk_in_stream(ep, 0, max)
    }

    fn loopback_in(&mut self, ep: u8, max: usize) -> BulkResult {
        if self.isoch && ep == Self::ISO_IN && self.configuration != 0 {
            // Isochronous: whatever is there this interval, never a NAK.
            let n = max.min(self.isoch_loopback.len());
            return BulkResult::Ok(self.isoch_loopback.drain(..n).collect());
        }
        if ep != Self::EP_IN || self.configuration == 0 {
            return BulkResult::Stall;
        }
        if self.faults.transaction_error_next_bulk {
            self.faults.transaction_error_next_bulk = false;
            return BulkResult::TransactionError;
        }
        if self.faults.stall_next_bulk_in {
            self.faults.stall_next_bulk_in = false;
            self.halted_eps.push(ep);
            return BulkResult::Stall;
        }
        if self.halted_eps.contains(&ep) {
            return BulkResult::Stall;
        }
        if max == 0 {
            // A zero-length IN completes with a zero-length packet.
            return BulkResult::Ok(Vec::new());
        }
        if self.faults.nak_bulk_in || self.loopback.is_empty() {
            return BulkResult::Nak;
        }
        let mut n = max.min(self.loopback.len());
        if let Some(limit) = self.faults.short_next_bulk_in.take() {
            n = n.min(limit);
        }
        let v: Vec<u8> = self.loopback.drain(..n).collect();
        self.bytes_in += v.len() as u64;
        BulkResult::Ok(v)
    }
}
