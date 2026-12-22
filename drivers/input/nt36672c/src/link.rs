//! NT36675 memory map selected by the NT36672C trim ID.
use crate::{
    Command, Config, Crc, Error, Fault, Firmware, Info, Result, Unsupported, Wait, error::bus,
    firmware::Partition, wire,
};
use hw::{Diag, Sleep, wait::Paced};
use spi::{Client, Spi, Transfer};

const EVENT: u32 = 0x22d00;
const RESET: u32 = EVENT + 0x60;
const HOST: u32 = EVENT + 0x50;
const INFO: u32 = EVENT + 0x78;
const PROJECT: u32 = EVENT + 0x9a;
const ENGINEERING: u32 = 0x7f_ff80;
const SWRST: u32 = 0x3f0fe;
const TRIM: u32 = 0x1f64e;
const BOOT: u32 = 0x3f10d;
const BLD_CRC: u32 = 0x3f30e;
const ILM: [u32; 3] = [0x3f128, 0x3f118, 0x3f100];
const DLM: [u32; 3] = [0x3f12c, 0x3f130, 0x3f104];

pub(crate) struct Link<'a, B: ?Sized, H: ?Sized> {
    pub client: Client,
    pub cfg: &'a Config,
    pub spi: &'a mut B,
    pub h: &'a H,
}
impl<B: Spi + ?Sized, H: Sleep + Diag + ?Sized> Link<'_, B, H> {
    async fn page(&mut self, a: u32) -> Result<()> {
        self.client
            .write(self.spi, self.h, &wire::page(a))
            .await
            .map_err(bus)
    }
    async fn write(&mut self, a: u32, data: &[u8]) -> Result<()> {
        self.page(a).await?;
        self.spi
            .transfer(
                self.h,
                self.client,
                &mut [Transfer::Write(&[a as u8 | 0x80]), Transfer::Write(data)],
            )
            .await
            .map_err(bus)
    }
    async fn read(&mut self, a: u32, data: &mut [u8]) -> Result<()> {
        self.page(a).await?;
        self.client
            .write_read(self.spi, self.h, &[a as u8 & 127, 0], data, 0)
            .await
            .map_err(bus)
    }
    async fn reset(&mut self) -> Result<()> {
        self.write(SWRST, &[0x69]).await?;
        hw::wait::delay(self.h, self.cfg.timeouts.reset).await;
        Ok(())
    }
    // nvt_eng_reset.
    pub(crate) async fn engineering(&mut self) -> Result<()> {
        self.write(ENGINEERING, &[0x5a]).await?;
        hw::wait::delay(self.h, self.cfg.timeouts.release).await;
        Ok(())
    }
    pub(crate) async fn identify(&mut self) -> Result<()> {
        let mut id = [0; 6];
        for attempt in 0..=self.cfg.retries.trim {
            if attempt != 0 {
                hw::wait::delay(self.h, self.cfg.timeouts.trim).await;
            }
            self.reset().await?;
            self.read(TRIM, &mut id).await?;
            if matches!(id, [0x0c, _, _, 0x72, 0x66, 3]) {
                return Ok(());
            }
        }
        Err(if id == [255; 6] {
            Error::Gone
        } else {
            Error::Unsupported(Unsupported::Trim)
        })
    }
    async fn bank(&mut self, regs: [u32; 3], part: Partition<'_>) -> Result<()> {
        self.write(regs[0], &part.address.to_le_bytes()[..3])
            .await?;
        let last = part.bytes.len() as u32 - 1;
        self.write(regs[1], &last.to_le_bytes()[..3]).await?;
        self.write(regs[2], &part.crc.to_le_bytes()).await
    }
    pub(crate) async fn load(&mut self, fw: &Firmware<'_>) -> Result<Info> {
        self.reset().await?;
        for part in fw.partitions() {
            let mut a = part.address;
            for chunk in part.bytes.chunks(512) {
                self.write(a, chunk).await?;
                a += chunk.len() as u32;
            }
        }
        for (regs, part) in [ILM, DLM].into_iter().zip(fw.partitions()) {
            self.bank(regs, part).await?;
        }
        let mut v = [0];
        self.read(BLD_CRC, &mut v).await?;
        if v[0] == 255 {
            return Err(Error::Gone);
        }
        self.write(BLD_CRC, &[v[0] | 128]).await?;
        self.write(RESET, &[0]).await?;
        self.write(HOST, &[0xae]).await?;
        self.write(BOOT, &[1]).await?;
        hw::wait::delay(self.h, self.cfg.timeouts.start).await;
        let info = self.ready().await?;
        if info.version.0 != fw.version() {
            return Err(Error::Device(Fault::Version));
        }
        Ok(info)
    }
    pub(crate) async fn ready(&mut self) -> Result<Info> {
        hw::wait::delay(self.h, self.cfg.timeouts.boot.poll).await;
        let mut poll = Paced::start(self.h, Wait::Boot, self.cfg.timeouts.boot);
        loop {
            let mut reset = [0; 5];
            self.read(RESET, &mut reset).await?;
            if (0xa0..=0xaf).contains(&reset[0]) {
                poll.ready(());
                break;
            }
            if reset == [255; 5] {
                return Err(Error::Gone);
            }
            poll.not_yet(reset[0]).await?;
        }
        let mut info = [0; 16];
        for _ in 0..=self.cfg.retries.info {
            self.read(INFO, &mut info).await?;
            if info[0] == !info[1] {
                break;
            }
            if info == [255; 16] {
                return Err(Error::Gone);
            }
        }
        if info[0] != !info[1] {
            return Err(Error::Device(Fault::Version));
        }
        let mut pid = [0; 2];
        self.read(PROJECT, &mut pid).await?;
        self.page(EVENT).await?;
        Ok(Info {
            version: (info[0], info[13]),
            project: u16::from_le_bytes(pid),
        })
    }
    pub(crate) async fn send(&mut self, cmd: Command) -> Result<()> {
        let mut retries = self.cfg.retries.command;
        let bytes = [cmd.byte(), self.cfg.monitor_frames];
        let n = if matches!(cmd, Command::Edge(_)) {
            2
        } else {
            1
        };
        let bound = self.cfg.timeouts.command;
        self.write(HOST, &bytes[..n]).await?;
        hw::wait::delay(self.h, bound.poll).await;
        let deadline = self.h.now() + bound.limit;
        let mut poll = Paced::start(self.h, Wait::Command, bound);
        loop {
            let mut ack = [0; 2];
            self.read(HOST, &mut ack[..n]).await?;
            if ack[0] == 0 {
                return poll.ready(Ok(()));
            }
            if ack[0] == 255 {
                return Err(Error::Gone);
            }
            if retries > 0 && self.h.now() < deadline {
                self.write(HOST, &bytes[..n]).await?;
                retries -= 1;
            }
            poll.not_yet(ack[0]).await?;
        }
    }

    pub(crate) async fn crc(&mut self) -> Result<Crc> {
        let mut flags = [0];
        self.read(0x3f133, &mut flags).await?;
        if flags[0] == 255 {
            return Err(Error::Gone);
        }
        let mut actual = [0; 8];
        self.read(0x3f120, &mut actual).await?;
        Ok(Crc {
            flags: flags[0],
            instruction: u32::from_le_bytes([actual[0], actual[1], actual[2], actual[3]]),
            data: u32::from_le_bytes([actual[4], actual[5], actual[6], actual[7]]),
        })
    }

    // nvt_f2c_disp_off. Only the defined recovery transaction is exposed.
    pub(crate) async fn display_off(&mut self) -> Result<()> {
        const F2C: u32 = 0x3f280;
        self.write(SWRST, &[0xaa]).await?;
        hw::wait::delay(self.h, self.cfg.timeouts.idle).await;
        self.write(0x3f284, &[0, 0x28]).await?;
        self.write(0x3f286, &[0x98, 0x51, 0]).await?;
        self.write(0x25198, &[0]).await?;
        self.write(0x3f283, &[1]).await?;
        self.write(0x3f291, &[1]).await?;
        for _ in 0..=self.cfg.retries.display {
            let mut ctl = [0; 2];
            self.read(F2C, &mut ctl[..1]).await?;
            if ctl[0] == 255 {
                return Err(Error::Gone);
            }
            self.write(F2C, &[ctl[0] | 0x27]).await?;
            let mut poll = Paced::start(self.h, Wait::Display, self.cfg.timeouts.display);
            loop {
                self.read(F2C, &mut ctl).await?;
                if ctl == [255; 2] {
                    return Err(Error::Gone);
                }
                if ctl[0] & 1 == 0 {
                    poll.ready(());
                    break;
                }
                poll.not_yet(ctl[0]).await?;
            }
            if ctl[1] & 4 != 0 {
                return Ok(());
            }
        }
        Err(Fault::Display.into())
    }
}
