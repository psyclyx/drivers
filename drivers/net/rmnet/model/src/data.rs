//! Link-layer framing and checksum completion.
use super::Model;
use hw::{ByteSource, Kind};
use qmap::{Checksum, Envelope, Metadata, Mode, Trailer, control::Command};
use raw_ip::{Headers, Sum, Transport};
/// One reconstructed network packet emitted by a data queue.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Sent {
    /// Logical interface.
    pub mux: u8,
    /// Completed IP packet.
    pub bytes: Vec<u8>,
    /// Hardware checksum completion was requested.
    pub offloaded: bool,
    /// V5 priority flag.
    pub priority: bool,
}
/// Build a modem-to-host frame from an IP packet.
pub fn downlink(
    mode: Mode,
    mux: u8,
    ip: &[u8],
    valid: bool,
    priority: bool,
    alignment: u8,
) -> Result<Vec<u8>, Kind> {
    let meta = match mode {
        Mode::Plain => Metadata::None,
        Mode::UplinkV4 => return Err(Kind::Invalid),
        Mode::DownlinkV4 => {
            let mut sum = Sum::default();
            sum.add(ip);
            Metadata::Trailer(Trailer {
                valid,
                start: 0,
                length: u16::try_from(ip.len()).map_err(|_| Kind::Invalid)?,
                value: sum.checksum(),
            })
        }
        Mode::V5 => Metadata::Check(Checksum { valid, priority }),
    };
    let pad = qmap::padding(ip.len(), alignment).map_err(|_| Kind::Invalid)?;
    let e = Envelope::new(mux, false, meta, ip.len(), pad).map_err(|_| Kind::Invalid)?;
    let mut wire = vec![0; e.size()];
    e.write(ip, &mut wire).map_err(|_| Kind::Invalid)?;
    Ok(wire)
}
fn complete(bytes: &mut [u8], meta: Metadata) -> Result<bool, Kind> {
    let v4 = match meta {
        Metadata::Insert(i) if i.enabled => Some(i),
        Metadata::Check(v) if v.valid => None,
        _ => return Ok(false),
    };
    let h = Headers::parse(bytes).map_err(|_| Kind::Invalid)?;
    let mut seed = raw_ip::pseudo(bytes, h, h.payload_len()).map_err(|_| Kind::Invalid)?;
    if let Some(i) = v4 {
        if usize::from(i.start) != h.ip_len()
            || usize::from(i.offset) != h.transport().checksum()
            || i.udp != (h.transport() == Transport::Udp)
        {
            return Err(Kind::Invalid);
        }
        seed = !seed;
    }
    if bytes.array_at::<2>(h.checksum()) != seed.to_be_bytes() {
        return Err(Kind::Invalid);
    }
    raw_ip::repair(bytes, raw_ip::Checksum::Full).map_err(|_| Kind::Invalid)?;
    Ok(true)
}
impl Model {
    pub(crate) fn uplink(&mut self, bytes: &[u8]) -> Result<(), Kind> {
        let f = self.config.format;
        if bytes.is_empty() || bytes.len() > f.up.bytes as usize {
            return Err(Kind::Invalid);
        }
        let mut responses = Vec::new();
        let mut packets = Vec::new();
        for (i, item) in f.up.mode.frames(bytes).enumerate() {
            if i >= usize::from(f.up.datagrams) {
                return Err(Kind::Invalid);
            }
            let frame = item.map_err(|_| Kind::Invalid)?;
            if frame.header().command {
                Command::parse(frame).map_err(|_| Kind::Invalid)?;
                continue;
            }
            let mux = frame.header().mux;
            let mut data = vec![0; frame.payload().len()];
            frame.payload().copy(&mut data).map_err(|_| Kind::Invalid)?;
            let offloaded = complete(&mut data, frame.metadata())?;
            let priority = matches!(frame.metadata(),Metadata::Check(v)if v.priority);
            if self.config.loopback {
                responses.extend_from_slice(&downlink(
                    f.down.mode,
                    mux,
                    &data,
                    true,
                    priority,
                    f.alignment,
                )?);
            }
            packets.push(Sent {
                mux,
                bytes: data,
                offloaded,
                priority,
            });
        }
        self.packets.extend(packets);
        if !responses.is_empty() {
            self.queue.push_back(responses);
        }
        Ok(())
    }
}
