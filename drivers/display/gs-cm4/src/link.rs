//! DCS transactions and access-key lifetime.
use crate::{
    Config, Error, Fault, Result,
    command::{Group, LOCK, UNLOCK},
    error::bus,
};
use dsi::{Client, Dsi, Flags, dcs};
use hw::{Diag, Sleep};

pub(crate) struct Link<'a, B: ?Sized, H: ?Sized> {
    pub(crate) h: &'a H,
    b: &'a mut B,
    c: Client,
}
impl<'a, B: Dsi + ?Sized, H: Sleep + Diag + ?Sized> Link<'a, B, H> {
    pub(crate) fn new(b: &'a mut B, h: &'a H, cfg: Config) -> Self {
        Self {
            h,
            b,
            c: Client {
                channel: cfg.channel,
                flags: if cfg.lp { Flags::LP } else { Flags::HS },
            },
        }
    }
    pub(crate) async fn write(&mut self, b: &[u8]) -> Result<()> {
        self.c.write(self.b, self.h, b).await.map_err(bus)
    }
    pub(crate) async fn group(&mut self, program: &Group) -> Result<()> {
        let mut client = self.c;
        client.flags.last = false;
        client.write(self.b, self.h, UNLOCK).await.map_err(bus)?;
        for packet in program.packets() {
            if let Err(e) = client.write(self.b, self.h, packet).await {
                let first = bus(e);
                if first == Error::Gone {
                    return Err(first);
                }
                self.write(LOCK).await?;
                return Err(first);
            }
        }
        self.write(LOCK).await
    }
    pub(crate) async fn read(&mut self, reg: u8, b: &mut [u8]) -> Result<()> {
        let n = self.c.read(self.b, self.h, reg, b).await.map_err(bus)?;
        if n != b.len() {
            return Err(Error::Device(Fault::Short));
        }
        Ok(())
    }
    pub(crate) async fn protected_read(
        &mut self,
        reg: u8,
        offset: Option<u16>,
        b: &mut [u8],
    ) -> Result<()> {
        self.write(UNLOCK).await?;
        let result = async {
            if let Some(n) = offset {
                let [hi, lo] = n.to_be_bytes();
                self.write(&[0xb0, hi, lo, reg]).await?;
            }
            self.read(reg, b).await
        }
        .await;
        if result == Err(Error::Gone) {
            return result;
        }
        self.write(LOCK).await?;
        result
    }
    pub(crate) async fn status(&mut self) -> Result<u8> {
        let mut b = [0];
        self.read(dcs::GET_POWER, &mut b).await?;
        Ok(b[0])
    }
    pub(crate) async fn identify(&mut self) -> Result<crate::Identity> {
        // linux: _gs_panel_read_extinfo, gs_panel_read_slsi_ddic_id.
        let mut extension = [0; 4];
        for (address, slot) in [0xda, 0xdb, 0xdc, 0xa1].into_iter().zip(&mut extension) {
            self.read(address, core::slice::from_mut(slot)).await?;
        }
        let mut serial = [0; 5];
        self.protected_read(0xd6, None, &mut serial).await?;
        Ok(crate::Identity { extension, serial })
    }
    pub(crate) async fn compression(&mut self, res: crate::Resolution) -> Result<()> {
        let pps = res
            .compression()
            .pack()
            .map_err(|_| Error::Unsupported(crate::Unsupported::Compression))?;
        self.write(&[dcs::COMPRESSION, 1]).await?;
        self.c.pps(self.b, self.h, &pps).await.map_err(bus)
    }
    pub(crate) async fn window(&mut self, window: dsi::Window) -> Result<()> {
        self.c.window(self.b, self.h, window).await.map_err(bus)
    }
    pub(crate) async fn full(&mut self, res: crate::Resolution) -> Result<()> {
        let window =
            dsi::Window::new(res.bounds()).map_err(|_| Error::Invalid(crate::Invalid::Region))?;
        self.window(window).await
    }
    pub(crate) async fn brightness(&mut self, level: u16) -> Result<()> {
        self.c.brightness(self.b, self.h, level).await.map_err(bus)
    }
}
