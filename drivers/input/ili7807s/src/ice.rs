//! ICE accesses own CS for the address header and the whole payload.
//! Reads start a separate transaction and have no slave-mode ACK bytes.
use crate::{
    Error, Fault, Firmware, Result, Timeouts, Unsupported, Wait, error::bus, firmware::Block, wire,
};
use hw::{Diag, Sleep, wait::Paced};
use spi::{Client, Spi, Transfer};

const DMA1_CTRL: u32 = 0x72100;
const CRC_CTRL: u32 = 0x41016;
const DMA_IRQ: u32 = 0x48006;
const DMA_CRC: u32 = 0x4101c;
const PID: u32 = 0x4009c;
const RESET: u32 = 0x40040;

pub(crate) struct Link<'a, B: ?Sized, H: ?Sized> {
    pub client: Client,
    pub spi: &'a mut B,
    pub timeouts: Timeouts,
    pub h: &'a H,
}
impl<B: Spi + ?Sized, H: Sleep + Diag + ?Sized> Link<'_, B, H> {
    async fn write(&mut self, a: u32, data: &[u8]) -> Result<()> {
        self.spi
            .transfer(
                self.h,
                self.client,
                &mut [Transfer::Write(&wire::header(a)), Transfer::Write(data)],
            )
            .await
            .map_err(bus)
    }
    async fn read(&mut self, a: u32, out: &mut [u8]) -> Result<()> {
        self.write(a, &[]).await?;
        self.client
            .write_read(self.spi, self.h, &[0x83], out, 0)
            .await
            .map_err(bus)
    }
    async fn read32(&mut self, a: u32) -> Result<u32> {
        let mut b = [0; 4];
        self.read(a, &mut b).await?;
        Ok(u32::from_le_bytes(b))
    }

    // linux: calc_hw_dma_crc, local DMA1 copies into the CRC port.
    async fn verify(&mut self, b: Block<'_>) -> Result<()> {
        let len = b.bytes.len() as u32 - 4;
        for (offset, value) in [
            (4, b.address),
            (8, 0x8000_0001),
            (0x14, 0x2725c),
            (0x18, 0x8000_0000),
            (0x1c, len),
        ] {
            self.write(DMA1_CTRL + offset, &value.to_le_bytes()).await?;
        }
        self.write(CRC_CTRL, &[0]).await?;
        self.write(CRC_CTRL + 1, &[3]).await?;
        self.write(DMA1_CTRL, &0x0200_0000u32.to_le_bytes()).await?;
        self.write(CRC_CTRL, &[1]).await?;
        self.write(DMA_IRQ, &[2]).await?;
        self.write(DMA1_CTRL, &0x0100_0000u32.to_le_bytes()).await?;
        let mut poll = Paced::start(self.h, Wait::Crc, self.timeouts.crc);
        loop {
            let mut status = [0];
            self.read(DMA_IRQ, &mut status).await?;
            if status[0] == 255 {
                return Err(Error::Gone);
            }
            if status[0] & 2 != 0 {
                poll.ready(());
                break;
            }
            poll.not_yet(status[0]).await?;
        }
        let digest = self.read32(DMA_CRC).await?;
        let stored = self.read32(b.address + len).await?.swap_bytes();
        if digest != b.crc || stored != b.crc {
            return Err(Error::Device(Fault::Crc));
        }
        Ok(())
    }
    async fn download(&mut self, fw: &Firmware<'_>) -> Result<u32> {
        let pid = self.read32(PID).await?;
        if pid == u32::MAX {
            return Err(Error::Gone);
        }
        if pid >> 16 != 0x7807 {
            return Err(Error::Unsupported(Unsupported::Chip(pid)));
        }
        for &block in fw.blocks() {
            let mut addr = block.address;
            for data in block.bytes.chunks(2048) {
                let pad = (4 - data.len() % 4) % 4;
                self.spi
                    .transfer(
                        self.h,
                        self.client,
                        &mut [
                            Transfer::Write(&wire::header(addr)),
                            Transfer::Write(data),
                            Transfer::Write(&[255; 3][..pad]),
                        ],
                    )
                    .await
                    .map_err(bus)?;
                addr += data.len() as u32;
            }
            self.verify(block).await?;
        }
        self.write(RESET, &[0xae]).await?;
        Ok(pid)
    }

    pub(crate) async fn boot(&mut self, fw: &Firmware<'_>) -> Result<u32> {
        self.client
            .write(self.spi, self.h, &[0x82, 0x25, 0x62, 0x10, 0x18])
            .await
            .map_err(bus)?;
        let result = self.download(fw).await;
        if result == Err(Error::Gone) {
            return result;
        }
        let close = self
            .client
            .write(self.spi, self.h, &[0x82, 0x1b, 0x62, 0x10, 0x18])
            .await
            .map_err(bus);
        let pid = result?;
        close?;
        hw::wait::delay(self.h, self.timeouts.startup).await;
        self.ready().await?;
        Ok(pid)
    }
}
