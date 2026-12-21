//! Second-stage package transport and final result.
//!
//! linux: libfwupdater/src/fwupdater.c prepare_hstc,
//! xfer_payload_prep_next and run_fwupdater_get_status.
use crate::{
    Controller, Fault, Link, Result, Wait, gpio_error,
    image::{Image, checksum},
    rom::{Options, decode, rate},
    spi_error,
    wire::{Header, Target},
};
use hw::{ByteSource, Diag, Sleep};
use spi::{Client, Transfer};

/// Updater result magic in little-endian transport order.
pub const MAGIC: u32 = 0xcafe_cafe;
/// Firmware updater status, excluding the STC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Package status. Zero means success.
    pub code: u32,
    /// Firmware-specific detail.
    pub detail: u32,
    /// Updater-observed SPI failures.
    pub spi: u32,
    /// Data checksum errors.
    pub checksum: u32,
    /// RRAM write errors.
    pub rram: u32,
    /// Authentication or encryption errors.
    pub crypto: u32,
}
impl Status {
    /// Decode the fixed 28-byte status record.
    pub fn parse(raw: &[u8; 28]) -> Result<Self> {
        let raw = raw.as_slice();
        if raw.u32_at(0) != MAGIC {
            return Err(Fault::Update(raw.u32_at(0)).into());
        }
        Ok(Self {
            code: raw.u32_at(4),
            detail: raw.u32_at(8),
            spi: raw.u32_at(12),
            checksum: raw.u32_at(16),
            rram: raw.u32_at(20),
            crypto: raw.u32_at(24),
        })
    }
}
async fn status<P: Copy, L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
    c: &mut Controller<P>,
    l: &mut L,
    h: &H,
    o: &Options,
    mut client: Client,
) -> Result<Status> {
    let mut left = o.retries.status;
    loop {
        let mut request = [0; 8];
        let mut reply = [0; 8];
        c.mark_busy(l);
        l.transfer(h, client, &mut [Transfer::Duplex(&request, &mut reply)])
            .await
            .map_err(spi_error)?;
        decode([reply[0], reply[1], reply[2], reply[3]])?;
        c.wait_ready(l, h, Wait::Updater, o.timeouts.status, false)
            .await?;
        request[0] = 64;
        c.mark_busy(l);
        l.transfer(h, client, &mut [Transfer::Duplex(&request, &mut reply)])
            .await
            .map_err(spi_error)?;
        let pending = decode([reply[0], reply[1], reply[2], reply[3]])?.waiting();
        c.wait_ready(l, h, Wait::Updater, o.timeouts.status, false)
            .await?;
        // The target's result immediately follows its four-byte STC.
        // Host clocks an additional dword for the transport checksum.
        let mut data = [0; 36];
        let mut read = [0; 36];
        read[0] = 32;
        read[2] = 28;
        c.mark_busy(l);
        l.transfer(h, client, &mut [Transfer::Duplex(&read, &mut data)])
            .await
            .map_err(spi_error)?;
        decode([data[0], data[1], data[2], data[3]])?;
        let mut result = [0; 28];
        result.copy_from_slice(&data[4..32]);
        if pending && let Ok(status) = Status::parse(&result) {
            if status.code != 0 {
                return Err(Fault::Status(status).into());
            }
            return Ok(status);
        }
        if left == 0 {
            return Err(Fault::Update(result.as_slice().u32_at(0)).into());
        }
        left -= 1;
        client = rate(client, o.recovery_hz);
        c.wait_ready(l, h, Wait::Updater, o.timeouts.status, false)
            .await?;
    }
}
pub(crate) async fn run<P: Copy, L: Link<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
    c: &mut Controller<P>,
    l: &mut L,
    h: &H,
    o: &Options,
    image: Image<'_>,
) -> Result<Status> {
    let client = rate(c.config.spi, o.updater_hz);
    let mut total = o.retries.updater_total;
    c.wait_ready(l, h, Wait::Updater, o.timeouts.chunk, false)
        .await?;
    for bytes in image.chunks() {
        let header = Header {
            flags: 128,
            id: 0,
            len: (bytes.len() + 4) as u16,
        }
        .bytes();
        let sum = checksum(bytes)?.to_le_bytes();
        let mut left = o.retries.updater;
        loop {
            let mut raw = [0; 4];
            c.mark_busy(l);
            l.transfer(
                h,
                client,
                &mut [
                    Transfer::Duplex(&header, &mut raw),
                    Transfer::Write(&sum),
                    Transfer::Write(bytes),
                ],
            )
            .await
            .map_err(spi_error)?;
            let response = decode(raw)?;
            c.wait_ready(l, h, Wait::Updater, o.timeouts.chunk, false)
                .await?;
            let rejected = c.config.pins.output.read(l).map_err(gpio_error)?;
            let flags = Target(response.flags);
            if flags.contains(Target::READY) && !flags.contains(Target::ERROR) && !rejected {
                break;
            }
            if left == 0 || total == 0 {
                return Err(Fault::Update(u32::from_le_bytes(raw)).into());
            }
            left -= 1;
            total -= 1;
        }
    }
    status(c, l, h, o, client).await
}
