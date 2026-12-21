//! External USB sound and Bluetooth audio setup.
//! linux: aoc_alsa_hw.c aoc_set_usb_config_v2,
//! aoc_set_usb_feedback_endpoint and aoc_a2dp_set_enc_param.
use crate::{Client, Result, command::output as o, mixer::VALUE};
use hw::{Diag, Sleep};
use ipc::Packet;

/// Bluetooth encoder or dynamic parameter update.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct A2dp {
    /// Firmware codec selector.
    pub codec: u32,
    /// Requested bits per second.
    pub bitrate: u32,
    /// Peer MTU.
    pub mtu: u16,
    /// Codec-specific parameters.
    pub params: [u32; 6],
}

impl A2dp {
    /// BT_A2DP_ENC_CFG payload.
    pub fn encode(self) -> [u8; 34] {
        let mut b = [0; 34];
        b[..4].copy_from_slice(&self.codec.to_le_bytes());
        b[4..8].copy_from_slice(&self.bitrate.to_le_bytes());
        b[8..10].copy_from_slice(&self.mtu.to_le_bytes());
        for (dst, n) in b[10..].as_chunks_mut::<4>().0.iter_mut().zip(self.params) {
            dst.copy_from_slice(&n.to_le_bytes());
        }
        b
    }
}
/// USB PCM endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Endpoint {
    /// Endpoint number.
    pub number: u16,
    /// Host audio format.
    pub format: u32,
    /// Sample rate.
    pub rate_hz: u32,
    /// Channel count.
    pub channels: u8,
    /// Physical sample width.
    pub width: u8,
}

impl Endpoint {
    fn encode(self) -> Result<[u8; 13]> {
        if self.number == 0 || self.rate_hz == 0 || self.channels == 0 || self.width == 0 {
            return Err(VALUE);
        }
        let mut b = [0; 13];
        b[..2].copy_from_slice(&self.number.to_le_bytes());
        b[2..6].copy_from_slice(&self.format.to_le_bytes());
        b[6..10].copy_from_slice(&self.rate_hz.to_le_bytes());
        b[10..].copy_from_slice(&[self.channels, self.width, 1]);
        Ok(b)
    }
}
/// USB audio configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Usb {
    /// USB bus.
    pub bus: u16,
    /// USB device number.
    pub device: u16,
    /// Transmit stream.
    pub tx: Option<Endpoint>,
    /// Receive stream.
    pub rx: Option<Endpoint>,
}

impl Usb {
    /// USB_CONFIG payload. The original command carries the device ID
    /// and two directions. Bus and host sample format fields only exist
    /// on the V2 wire. Use the variant supported by this firmware.
    pub fn encode_v1(self) -> Result<[u8; 20]> {
        let mut b = [0; 20];
        b[..2].copy_from_slice(&self.device.to_le_bytes());
        for (slot, ep) in b[2..]
            .as_chunks_mut::<9>()
            .0
            .iter_mut()
            .zip([self.tx, self.rx])
        {
            if let Some(endpoint) = ep {
                let fields = endpoint.encode()?;
                slot[..2].copy_from_slice(&fields[..2]);
                slot[2..].copy_from_slice(&fields[6..]);
            }
        }
        Ok(b)
    }
    /// USB_CONFIG_V2 payload.
    pub fn encode(self) -> Result<[u8; 30]> {
        let mut b = [0; 30];
        b[..2].copy_from_slice(&self.bus.to_le_bytes());
        b[2..4].copy_from_slice(&self.device.to_le_bytes());
        if let Some(tx) = self.tx {
            b[4..17].copy_from_slice(&tx.encode()?);
        }
        if let Some(rx) = self.rx {
            b[17..].copy_from_slice(&rx.encode()?);
        }
        Ok(b)
    }
}
/// USB asynchronous feedback endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Feedback {
    /// USB bus.
    pub bus: u16,
    /// USB device number.
    pub device: u16,
    /// Controller slot.
    pub slot: u16,
    /// Feedback endpoint number.
    pub endpoint: u16,
    /// Maximum packet size.
    pub max_packet: u32,
    /// Endpoint interval.
    pub interval: u16,
    /// Endpoint refresh.
    pub refresh: u16,
}

impl Feedback {
    /// SEND_FEEDBACK_EP_INFO on the output audio queue.
    pub fn encode(self, enabled: bool) -> [u8; 17] {
        let mut b = [0; 17];
        b[0] = u8::from(enabled);
        for (dst, n) in b[1..9].as_chunks_mut::<2>().0.iter_mut().zip([
            self.bus,
            self.device,
            self.slot,
            self.endpoint,
        ]) {
            dst.copy_from_slice(&n.to_le_bytes());
        }
        b[9..13].copy_from_slice(&self.max_packet.to_le_bytes());
        b[13..15].copy_from_slice(&self.interval.to_le_bytes());
        b[15..].copy_from_slice(&self.refresh.to_le_bytes());
        b
    }
}
impl<P: Packet + ?Sized> Client<'_, P> {
    /// Program a Bluetooth encoder.
    pub async fn a2dp<H: Sleep + Diag + ?Sized>(&mut self, h: &H, cfg: A2dp) -> Result<()> {
        self.set(h, o::BT_A2DP_ENC_CFG, &cfg.encode()).await
    }
    /// Configure first-generation USB PCM streams. The command omits the
    /// bus number and sample-format codes. See [Usb::encode_v1].
    pub async fn usb_v1<H: Sleep + Diag + ?Sized>(&mut self, h: &H, cfg: Usb) -> Result<()> {
        self.set(h, o::USB_CONFIG, &cfg.encode_v1()?).await
    }
    /// Configure transmit and receive USB PCM streams using V2.
    pub async fn usb<H: Sleep + Diag + ?Sized>(&mut self, h: &H, cfg: Usb) -> Result<()> {
        self.set(h, o::USB_CONFIG_V2, &cfg.encode()?).await
    }
    /// Enable or disable asynchronous feedback.
    pub async fn usb_feedback<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cfg: Feedback,
        on: bool,
    ) -> Result<()> {
        self.set(h, o::USB_FEEDBACK, &cfg.encode(on)).await
    }
    /// Toggle USB audio offload on the output control queue.
    pub async fn usb_offload<H: Sleep + Diag + ?Sized>(&mut self, h: &H, on: bool) -> Result<()> {
        self.set(h, o::USB_OFFLOAD_STATE, &[u8::from(on)]).await
    }
}
