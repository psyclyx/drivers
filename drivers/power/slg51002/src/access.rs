//! Serialized I²C register access. Linux slg51002_i2c_regmap_config
//! uses a big-endian 16-bit index and an 8-bit data register.
use crate::{
    Controller, Error, Fault, Patch, Rail, Result, State,
    error::bus,
    regs::{SW_TEST_MODE_1, SYSCTL_TEST_EN, TEST_EN_ON},
};
use hw::{Diag, Sleep, lifecycle::enter};
use i2c::I2c;

impl Controller {
    pub(crate) fn observe<H: Sleep + Diag + ?Sized, T>(
        &mut self,
        h: &H,
        r: Result<T>,
    ) -> Result<T> {
        self.last = h.now();
        if let Err(e) = r {
            enter(
                h,
                &mut self.state,
                if e == Error::Gone {
                    State::Gone
                } else {
                    State::Failed
                },
            );
        }
        r
    }

    pub(crate) async fn read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, const N: usize>(
        &mut self,
        b: &mut B,
        h: &H,
        register: u16,
    ) -> Result<[u8; N]> {
        let mut data = [0; N];
        let r = self
            .client
            .write_read(b, h, &register.to_be_bytes(), &mut data)
            .await
            .map_err(bus);
        self.observe(h, r)?;
        Ok(data)
    }
    pub(crate) async fn byte<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        register: u16,
    ) -> Result<u8> {
        Ok(self.read::<_, _, 1>(b, h, register).await?[0])
    }
    async fn send<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        data: &[u8],
    ) -> Result<()> {
        let r = self.client.send(b, h, data).await.map_err(bus);
        self.observe(h, r)
    }
    async fn write<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        register: u16,
        value: u8,
    ) -> Result<()> {
        let [a, c] = register.to_be_bytes();
        self.send(b, h, &[a, c, value]).await
    }

    // slg51002_enter_sw_test_mode. Send all four bytes as one burst.
    async fn open<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let [hi, lo] = SW_TEST_MODE_1.to_be_bytes();
        self.send(b, h, &[hi, lo, 0x45, 0x53, 0x54, 0x4d]).await?;
        if self.byte(b, h, SYSCTL_TEST_EN).await? & TEST_EN_ON == 0 {
            return self.observe(h, Err(Fault::TestMode.into()));
        }
        Ok(())
    }
    pub(crate) async fn close<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.write(b, h, SYSCTL_TEST_EN, 0).await?;
        if self.byte(b, h, SYSCTL_TEST_EN).await? & TEST_EN_ON != 0 {
            return self.observe(h, Err(Fault::TestMode.into()));
        }
        Ok(())
    }
    pub(crate) async fn normalize<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.byte(b, h, SYSCTL_TEST_EN).await? & TEST_EN_ON != 0 {
            self.close(b, h).await?;
        }
        Ok(())
    }

    async fn edit<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        p: Patch,
    ) -> Result<()> {
        let old = self.byte(b, h, p.register).await?;
        let value = p.merge(old);
        if value != old {
            self.write(b, h, p.register, value).await?;
            if self.byte(b, h, p.register).await? & p.mask != value & p.mask {
                return self.observe(h, Err(Fault::Verify(p.register).into()));
            }
        }
        Ok(())
    }

    async fn edits<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        changes: &[Patch],
        protected: bool,
        aa: bool,
    ) -> Result<()> {
        if protected {
            self.open(b, h).await?;
        }
        // Linux slg51002_set_revision_specific_regs. Preserve the three
        // programming stages, then apply caller-supplied overrides.
        if aa {
            for rail in Rail::ALL {
                self.edit(b, h, Patch::new(rail.regs().conf1, 0xff, 0x0a))
                    .await?;
            }
            for rail in Rail::ALL {
                let bits = match rail {
                    Rail::Ldo6 | Rail::Ldo7 => 0x2a,
                    Rail::Ldo8 => 0x32,
                    _ => 0x2d,
                };
                self.edit(b, h, Patch::new(rail.regs().conf2, 0xff, bits))
                    .await?;
            }
            for rail in [Rail::Ldo6, Rail::Ldo7, Rail::Ldo8] {
                self.edit(b, h, Patch::new(rail.regs().trim2, 0xff, 0))
                    .await?;
            }
        }
        for p in changes {
            self.edit(b, h, *p).await?;
        }
        Ok(())
    }

    pub(crate) async fn program<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        changes: &[Patch],
        protected: bool,
        aa: bool,
    ) -> Result<()> {
        let r = self.edits(b, h, changes, protected, aa).await;
        // A failed data phase can still have opened the protected bank.
        // Prioritize a failed close over the original error.
        if protected && self.state != State::Gone {
            self.close(b, h).await?;
        }
        r
    }

    pub(crate) async fn update<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        changes: &[Patch],
        protected: bool,
    ) -> Result<()> {
        self.ready()?;
        enter(h, &mut self.state, State::Programming);
        self.program(b, h, changes, protected, false).await?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
}
