//! Only the agreed P2P attributes and the push-button method selector.
use super::{
    Action, CAPABILITY, CHANNELS, DEVICE, GROUP, INTENDED, INTENT, Kind, LISTEN, OPERATING, PREFIX,
    STATUS, TIMEOUT,
};
use crate::{Error, Id, Result, ie};

struct Fields {
    bytes: [u8; 255],
    len: usize,
}

impl Fields {
    fn new() -> Self {
        let mut bytes = [0; 255];
        bytes[..4].copy_from_slice(&PREFIX[2..]);
        Self { bytes, len: 4 }
    }
    fn push(&mut self, ty: u8, value: &[u8]) -> Result<()> {
        let (header, rest) = self.bytes[self.len..]
            .split_first_chunk_mut::<3>()
            .ok_or(Error::Space)?;
        let dst = rest.get_mut(..value.len()).ok_or(Error::Space)?;
        header[0] = ty;
        header[1..].copy_from_slice(&(value.len() as u16).to_le_bytes());
        dst.copy_from_slice(value);
        self.len += 3 + value.len();
        Ok(())
    }
}

// WPS Version, Device Password ID (method only), WFA Version2.
const METHOD: [u8; 25] = [
    0x00, 0x50, 0xf2, 4, 0x10, 0x4a, 0, 1, 0x10, 0x10, 0x12, 0, 2, 0, 4, 0x10, 0x49, 0, 6, 0, 0x37,
    0x2a, 0, 1, 0x20,
];

impl Action {
    fn device_info(&self, fields: &mut Fields) -> Result<()> {
        let mut info = [0; 53];
        info[..6].copy_from_slice(&self.device);
        info[6..8].copy_from_slice(&0x80u16.to_be_bytes());
        info[8..10].copy_from_slice(&self.device_type[0].to_be_bytes());
        info[10..14].copy_from_slice(&[0, 0x50, 0xf2, 4]);
        info[14..16].copy_from_slice(&self.device_type[1].to_be_bytes());
        // No secondary device types. Device Name follows immediately.
        info[17..21].copy_from_slice(&[0x10, 0x11, 0, self.name.len]);
        let n = 21 + usize::from(self.name.len);
        info[21..n].copy_from_slice(self.name.as_bytes());
        fields.push(DEVICE, &info[..n])
    }

    /// Write one Public Action body. No MAC header or FCS is included.
    /// A 192-byte output suffices. Short output is left unchanged.
    pub fn encode(&self, out: &mut [u8]) -> Result<usize> {
        let mut fields = Fields::new();
        let method = self.kind != Kind::Confirmation;
        let [x, y] = self.country;
        let ch = self.group.channel.number();
        if self.kind != Kind::Request {
            fields.push(STATUS, &[0])?;
        }
        fields.push(CAPABILITY, &[0, 0])?;
        if method {
            fields.push(INTENT, &[self.intent])?;
            fields.push(TIMEOUT, &self.timeout)?;
            if self.kind == Kind::Request {
                fields.push(LISTEN, &[x, y, 4, 81, self.listen])?;
            }
            fields.push(INTENDED, &self.interface)?;
        }
        fields.push(CHANNELS, &[x, y, 4, self.class, 1, ch])?;
        if method {
            self.device_info(&mut fields)?;
        }
        if self.kind != Kind::Request && self.group.owner == self.device {
            let mut id = [0; 38];
            id[..6].copy_from_slice(&self.device);
            let n = 6 + usize::from(self.group.ssid.len);
            id[6..n].copy_from_slice(self.group.ssid.as_bytes());
            fields.push(GROUP, &id[..n])?;
        }
        if self.kind != Kind::Response || self.group.owner == self.device {
            fields.push(OPERATING, &[x, y, 4, self.class, ch])?;
        }
        let n = 8 + if method { 2 + METHOD.len() } else { 0 } + 2 + fields.len;
        let dst = out.get_mut(..n).ok_or(Error::Space)?;
        dst[..6].copy_from_slice(&PREFIX);
        dst[6] = self.kind as u8;
        dst[7] = self.token;
        let at = if method {
            8 + ie::write(Id::VENDOR, &METHOD, &mut dst[8..])?
        } else {
            8
        };
        ie::write(Id::VENDOR, &fields.bytes[..fields.len], &mut dst[at..])?;
        Ok(n)
    }
}
