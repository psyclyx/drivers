//! # halos-dsi
//!
//! MIPI Display Serial Interface and Display Command Set.
//!
//! ## Layers
//!
//! [`Dsi`] is the host transfer operation. [`Client`] builds DCS and
//! generic transactions. [`packet`] handles framing and responses.
//! [`link`] shares display timings with framebuffer and DSC users.
//! [`handoff`] compares a live display path to its programmed settings.
//!
//! ## Who owns what
//!
//! The host owns FIFOs, packet timeouts and the physical link. A panel
//! driver borrows the host for a transfer. The caller owns display
//! mode changes and sequences power, reset, TE and external clocks.
//!
//! ## Lifecycle
//!
//! Bring up the host before issuing panel commands. Drain any batch
//! before reconfiguring or powering the link down. A successful write
//! transfers the entire message. Reads return the number of data bytes
//! copied, excluding header, ECC and CRC.
//!
//! ## Wiring it into a kernel
//!
//! Build [`Link`] from the display mode and lane configuration. Supply
//! the same link to the host and scanout hardware. Drive DCS commands
//! through [`Client`] with the target virtual channel.
#![no_std]
#![forbid(unsafe_code)]
use core::future::Future;
use hw::{Diag, Sleep};

mod dwell;
pub mod handoff;
pub mod link;
pub mod packet;
#[cfg(kani)]
mod proofs;
pub use dwell::Dwell;
pub use fb::Mode;
pub use link::{Format, Link, Traffic, Window};
pub use packet::{Channel, Error, Flags, Header, Message, Response, ty};
/// Diagnostic name.
pub const DEVICE: &str = "dsi";

/// Linux MIPI_DCS command bytes from include/video/mipi_display.h.
pub mod dcs {
    /// No operation.
    pub const NOP: u8 = 0x00;
    /// Software reset.
    pub const RESET: u8 = 0x01;
    /// Display identification.
    pub const GET_ID: u8 = 0x04;
    /// Power mode.
    pub const GET_POWER: u8 = 0x0a;
    /// Display status.
    pub const GET_STATUS: u8 = 0x09;
    /// Enter sleep.
    pub const SLEEP_IN: u8 = 0x10;
    /// Exit sleep.
    pub const SLEEP_OUT: u8 = 0x11;
    /// Enter partial mode.
    pub const PARTIAL: u8 = 0x12;
    /// Enter normal mode.
    pub const NORMAL: u8 = 0x13;
    /// Disable inversion.
    pub const INVERT_OFF: u8 = 0x20;
    /// Enable inversion.
    pub const INVERT_ON: u8 = 0x21;
    /// Disable display.
    pub const DISPLAY_OFF: u8 = 0x28;
    /// Enable display.
    pub const DISPLAY_ON: u8 = 0x29;
    /// Column address.
    pub const COLUMN: u8 = 0x2a;
    /// Page address.
    pub const PAGE: u8 = 0x2b;
    /// Write pixels.
    pub const MEMORY: u8 = 0x2c;
    /// Disable tearing effect.
    pub const TE_OFF: u8 = 0x34;
    /// Enable tearing effect.
    pub const TE_ON: u8 = 0x35;
    /// Memory orientation.
    pub const ADDRESS: u8 = 0x36;
    /// Interface pixel format.
    pub const PIXEL_FORMAT: u8 = 0x3a;
    /// Continue pixel write.
    pub const CONTINUE: u8 = 0x3c;
    /// TE scanline.
    pub const SCANLINE: u8 = 0x44;
    /// Brightness.
    pub const BRIGHTNESS: u8 = 0x51;
    /// Read brightness.
    pub const READ_BRIGHTNESS: u8 = 0x52;
    /// Display control.
    pub const CONTROL: u8 = 0x53;
    /// Power save mode.
    pub const CABC: u8 = 0x55;
    /// Compression mode.
    pub const COMPRESSION: u8 = 0x9d;
}
/// Error classification independent of a particular host.
pub use hw::error::BusError;
/// Host transport. linux: mipi_dsi_host_ops.transfer.
/// Validate [`Message::header`] before changing hardware. Do not
/// truncate a reply larger than the caller's buffer. Return zero for
/// writes and the number of payload bytes on reads. `last` permits
/// batching but hosts may always transmit complete packets separately.
pub trait Dsi {
    /// Host-specific error.
    type Error: BusError;
    /// Transfer one packet on a configured link.
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        message: Message<'_>,
        rx: &mut [u8],
    ) -> impl Future<Output = Result<usize, Self::Error>>;
}
impl<B: Dsi + ?Sized> Dsi for &mut B {
    type Error = B::Error;
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        message: Message<'_>,
        rx: &mut [u8],
    ) -> impl Future<Output = Result<usize, Self::Error>> {
        (**self).transfer(h, message, rx)
    }
}
/// Virtual channel and transfer flags.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Client {
    /// Target.
    pub channel: Channel,
    /// Wire and batching options.
    pub flags: Flags,
}

impl Client {
    /// Build a raw packet with this endpoint's flags.
    pub const fn message(self, kind: u8, bytes: &[u8]) -> Message<'_> {
        Message {
            channel: self.channel,
            kind,
            flags: self.flags,
            bytes,
        }
    }
    /// Select a DCS short or long write including the command byte.
    pub const fn command(self, bytes: &[u8]) -> Message<'_> {
        let kind = match bytes.len() {
            1 => ty::DCS_SHORT,
            2 => ty::DCS_PARAM,
            _ => ty::DCS_LONG,
        };
        self.message(kind, bytes)
    }
    /// Send one DCS packet. linux: mipi_dsi_dcs_write_buffer.
    pub async fn write<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        bytes: &[u8],
    ) -> Result<(), B::Error> {
        b.transfer(h, self.command(bytes), &mut []).await?;
        Ok(())
    }
    /// Send both DCS address commands. A host may group both writes
    /// unless acknowledgments are requested. If interrupted, restore
    /// both coordinates before allowing a pixel transfer.
    pub async fn window<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        window: Window,
    ) -> Result<(), B::Error> {
        let mut first = self;
        first.flags.last = self.flags.ack;
        first.write(b, h, &window.columns()).await?;
        self.write(b, h, &window.pages()).await
    }
    /// Generic write, selecting the shortest packet type.
    pub async fn generic<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        bytes: &[u8],
    ) -> Result<(), B::Error> {
        let kind = match bytes.len() {
            0 => ty::SHORT_0,
            1 => ty::SHORT_1,
            2 => ty::SHORT_2,
            _ => ty::LONG,
        };
        b.transfer(h, self.message(kind, bytes), &mut []).await?;
        Ok(())
    }
    /// Program the maximum return length, in bytes. This applies to
    /// subsequent reads until reprogrammed or reset.
    pub async fn max_return<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        len: u16,
    ) -> Result<(), B::Error> {
        b.transfer(h, self.message(ty::MAX_RETURN, &len.to_le_bytes()), &mut [])
            .await?;
        Ok(())
    }
    /// Read a DCS register. The caller sets the maximum return packet
    /// size before a long response when required by the link.
    pub async fn read<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        command: u8,
        out: &mut [u8],
    ) -> Result<usize, B::Error> {
        b.transfer(h, self.message(ty::DCS_READ, &[command]), out)
            .await
    }
    /// Generic read with zero to two request bytes.
    pub async fn generic_read<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        request: &[u8],
        out: &mut [u8],
    ) -> Result<usize, B::Error> {
        let kind = match request.len() {
            0 => ty::READ_0,
            1 => ty::READ_1,
            _ => ty::READ_2,
        };
        b.transfer(h, self.message(kind, request), out).await
    }
    /// Send a DSC picture parameter set.
    pub async fn pps<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        bytes: &[u8; dsc::SIZE],
    ) -> Result<(), B::Error> {
        b.transfer(h, self.message(ty::PPS, bytes), &mut []).await?;
        Ok(())
    }
    /// Set a 16-bit, most-significant-byte-first brightness.
    pub async fn brightness<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        value: u16,
    ) -> Result<(), B::Error> {
        let [hi, lo] = value.to_be_bytes();
        self.write(b, h, &[dcs::BRIGHTNESS, hi, lo]).await
    }
}
