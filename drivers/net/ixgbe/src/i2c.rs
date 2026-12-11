//! The SFP+ module's I2C bus, bit-banged through `I2CCTL` (Linux
//! `ixgbe_phy.c` `ixgbe_read_i2c_byte_generic_int()`, `ixgbe_i2c_start()`,
//! `ixgbe_i2c_stop()`, `ixgbe_clock_in_i2c_byte()`,
//! `ixgbe_clock_out_i2c_byte()`, `ixgbe_get_i2c_ack()`,
//! `ixgbe_clock_in_i2c_bit()`, `ixgbe_clock_out_i2c_bit()`,
//! `ixgbe_raise_i2c_clk()`, `ixgbe_lower_i2c_clk()`, `ixgbe_set_i2c_data()`,
//! `ixgbe_get_i2c_data()`, `ixgbe_i2c_bus_clear()`).
//!
//! Each helper is Linux's, with its `udelay()`s as sleeps of the
//! [`I2cTiming`] durations (the standard-mode I2C setup, hold, high and
//! low times) and its two polls as labelled waits: the clock-stretching
//! loop (`IXGBE_I2C_CLOCK_STRETCHING_TIMEOUT`, which Linux does not treat
//! as an error: [`hw::ignore`]) and the acknowledge (10 looks, a failure).
//! The register value threads through the helpers exactly as Linux's
//! `u32 *i2cctl` does, so the access sequence matches. Which bits of
//! `I2CCTL` are which pin is the MAC's [`I2cLayout`]; on X550+ the data
//! and clock outputs have active-low enables Linux toggles around every
//! look.

use core::time::Duration;

use hw::time::us;
use hw::{Bound, Diag, Mmio, Sleep, wait};

use crate::ctx::Hw;
use crate::error::{Error, Fault, Result, Wait};
use crate::quirks::I2cLayout;
use crate::sem::Semaphore;

/// The I2C bit timings (`ixgbe_phy.h` `IXGBE_I2C_T_*`, in µs).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct I2cTiming {
    /// Start hold (`IXGBE_I2C_T_HD_STA`, 4 µs).
    pub hd_sta: Duration,
    /// Clock low (`IXGBE_I2C_T_LOW`, 5 µs).
    pub low: Duration,
    /// Clock high (`IXGBE_I2C_T_HIGH`, 4 µs).
    pub high: Duration,
    /// Start setup (`IXGBE_I2C_T_SU_STA`, 5 µs).
    pub su_sta: Duration,
    /// Data setup (`IXGBE_I2C_T_SU_DATA`, 1 µs).
    pub su_data: Duration,
    /// Rise (`IXGBE_I2C_T_RISE`, 1 µs).
    pub rise: Duration,
    /// Fall (`IXGBE_I2C_T_FALL`, 1 µs).
    pub fall: Duration,
    /// Stop setup (`IXGBE_I2C_T_SU_STO`, 4 µs).
    pub su_sto: Duration,
    /// Bus free between stop and start (`IXGBE_I2C_T_BUF`, 5 µs).
    pub buf: Duration,
}

impl I2cTiming {
    /// Linux's values.
    pub const LINUX: Self = Self {
        hd_sta: us(4),
        low: us(5),
        high: us(4),
        su_sta: us(5),
        su_data: us(1),
        rise: us(1),
        fall: us(1),
        su_sto: us(4),
        buf: us(5),
    };
}

/// Why one attempt at a byte failed (Linux's `-EIO`s).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Nak {
    /// `SDA` did not read back high (`ixgbe_set_i2c_data()`: "I2C data
    /// was not set").
    DataStuck,
    /// No acknowledge (`ixgbe_get_i2c_ack()`).
    NoAck,
    /// A wait reported the device gone.
    Gone,
}

/// The bit-banged bus of one port. `Copy`, holds no state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct I2c {
    /// The `I2CCTL` pins.
    pub layout: I2cLayout,
    /// Bit timings.
    pub timing: I2cTiming,
    /// The acknowledge look: 10 × `udelay(1)`.
    pub ack: Bound,
    /// `SCL` to rise: `IXGBE_I2C_CLOCK_STRETCHING_TIMEOUT` (500) × `T_RISE`.
    pub clock: Bound,
    /// Attempts per byte (`max_retry`: 10, 3 on X550+).
    pub retries: u32,
    /// Attempts for the identifier byte while no module is known
    /// (`IXGBE_SFP_DETECT_RETRIES`, 2).
    pub detect_retries: u32,
    /// After a failed attempt: `msleep(100)`.
    pub retry_pause: Duration,
}

impl I2c {
    fn read_ctl<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) -> u32 {
        hw.read(self.layout.reg)
    }
    fn write_flush<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>, v: u32) {
        hw.write(self.layout.reg, v);
        hw.flush();
    }

    /// `ixgbe_raise_i2c_clk()`: release the clock-output enable, drive
    /// `SCL` high and wait for it to read high (the module may stretch).
    async fn raise_clk<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>, ctl: &mut u32) {
        let l = self.layout;
        if l.clk_oe_n != 0 {
            *ctl |= l.clk_oe_n;
            hw.write(l.reg, *ctl);
        }
        *ctl |= l.clk_out;
        self.write_flush(hw, *ctl);
        hw.sleep(self.timing.rise).await;
        let v = *ctl;
        let r = wait::until(hw.hal, Wait::I2cClock, self.clock, || {
            if self.read_ctl(hw) & l.clk_in != 0 {
                return Some(());
            }
            self.write_flush(hw, v);
            None
        })
        .await;
        // linux: the loop ends quietly after the timeout.
        hw::ignore(hw.hal, Wait::I2cClock, r);
    }

    /// `ixgbe_lower_i2c_clk()`.
    async fn lower_clk<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>, ctl: &mut u32) {
        *ctl &= !(self.layout.clk_out | self.layout.clk_oe_n);
        self.write_flush(hw, *ctl);
        hw.sleep(self.timing.fall).await;
    }

    /// `ixgbe_get_i2c_data()`: release the data-output enable (X550+) and
    /// sample `SDA` from `ctl`.
    async fn get_data<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        ctl: &mut u32,
    ) -> bool {
        let l = self.layout;
        if l.data_oe_n != 0 {
            *ctl |= l.data_oe_n;
            self.write_flush(hw, *ctl);
            hw.sleep(self.timing.fall).await;
        }
        *ctl & l.data_in != 0
    }

    /// `ixgbe_set_i2c_data()`: drive `SDA`, and for a 1 check it reads
    /// back.
    async fn set_data<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        ctl: &mut u32,
        data: bool,
    ) -> core::result::Result<(), Nak> {
        let l = self.layout;
        if data {
            *ctl |= l.data_out;
        } else {
            *ctl &= !l.data_out;
        }
        *ctl &= !l.data_oe_n;
        self.write_flush(hw, *ctl);
        let t = &self.timing;
        hw.sleep(t.rise + t.fall + t.su_data).await;
        if !data {
            // "Can't verify data in this case"
            return Ok(());
        }
        if l.data_oe_n != 0 {
            *ctl |= l.data_oe_n;
            self.write_flush(hw, *ctl);
        }
        *ctl = self.read_ctl(hw);
        if self.get_data(hw, ctl).await != data {
            return Err(Nak::DataStuck);
        }
        Ok(())
    }

    /// `ixgbe_i2c_start()`: `SDA` falls while `SCL` is high.
    async fn start<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        let t = &self.timing;
        let mut ctl = self.read_ctl(hw) | self.layout.bb_en;
        // linux ignores set_i2c_data()'s result here.
        let _ = self.set_data(hw, &mut ctl, true).await;
        self.raise_clk(hw, &mut ctl).await;
        hw.sleep(t.su_sta).await;
        let _ = self.set_data(hw, &mut ctl, false).await;
        hw.sleep(t.hd_sta).await;
        self.lower_clk(hw, &mut ctl).await;
        hw.sleep(t.low).await;
    }

    /// `ixgbe_i2c_stop()`: `SDA` rises while `SCL` is high; on X550+ the
    /// bus goes back to the hardware engine.
    async fn stop<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        let l = self.layout;
        let t = &self.timing;
        let mut ctl = self.read_ctl(hw);
        let _ = self.set_data(hw, &mut ctl, false).await;
        self.raise_clk(hw, &mut ctl).await;
        hw.sleep(t.su_sto).await;
        let _ = self.set_data(hw, &mut ctl, true).await;
        hw.sleep(t.buf).await;
        if l.bb_en != 0 || l.data_oe_n != 0 || l.clk_oe_n != 0 {
            ctl &= !l.bb_en;
            ctl |= l.data_oe_n | l.clk_oe_n;
            self.write_flush(hw, ctl);
        }
    }

    /// `ixgbe_clock_out_i2c_bit()`.
    async fn clock_out_bit<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        data: bool,
    ) -> core::result::Result<(), Nak> {
        let mut ctl = self.read_ctl(hw);
        self.set_data(hw, &mut ctl, data).await?;
        self.raise_clk(hw, &mut ctl).await;
        hw.sleep(self.timing.high).await;
        self.lower_clk(hw, &mut ctl).await;
        hw.sleep(self.timing.low).await;
        Ok(())
    }

    /// `ixgbe_clock_in_i2c_bit()`.
    async fn clock_in_bit<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
    ) -> core::result::Result<bool, Nak> {
        let l = self.layout;
        let mut ctl = self.read_ctl(hw);
        if l.data_oe_n != 0 {
            ctl |= l.data_out | l.data_oe_n;
            self.write_flush(hw, ctl);
        }
        self.raise_clk(hw, &mut ctl).await;
        hw.sleep(self.timing.high).await;
        ctl = self.read_ctl(hw);
        // ixgbe_read_reg() notices a register reading all ones.
        if ctl == u32::MAX {
            return Err(Nak::Gone);
        }
        let bit = self.get_data(hw, &mut ctl).await;
        self.lower_clk(hw, &mut ctl).await;
        hw.sleep(self.timing.low).await;
        Ok(bit)
    }

    /// `ixgbe_clock_out_i2c_byte()`: eight bits, most significant first,
    /// then release `SDA`.
    async fn clock_out_byte<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        data: u8,
    ) -> core::result::Result<(), Nak> {
        let mut status = Ok(());
        for i in (0..8).rev() {
            status = self.clock_out_bit(hw, (data >> i) & 1 != 0).await;
            if status.is_err() {
                break;
            }
        }
        let l = self.layout;
        let ctl = self.read_ctl(hw) | l.data_out | l.data_oe_n;
        self.write_flush(hw, ctl);
        status
    }

    /// `ixgbe_clock_in_i2c_byte()`.
    async fn clock_in_byte<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
    ) -> core::result::Result<u8, Nak> {
        let mut d = 0u8;
        for i in (0..8).rev() {
            if self.clock_in_bit(hw).await? {
                d |= 1 << i;
            }
        }
        Ok(d)
    }

    /// `ixgbe_get_i2c_ack()`: clock once and look for `SDA` low.
    async fn get_ack<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
    ) -> core::result::Result<(), Nak> {
        let l = self.layout;
        let mut ctl = self.read_ctl(hw);
        if l.data_oe_n != 0 {
            ctl |= l.data_out | l.data_oe_n;
            self.write_flush(hw, ctl);
        }
        self.raise_clk(hw, &mut ctl).await;
        hw.sleep(self.timing.high).await;
        // "Poll for ACK. Note that ACK in I2C spec is transition from 1 to 0"
        let mut last = ctl;
        let r = wait::until(hw.hal, Wait::I2cAck, self.ack, || {
            last = self.read_ctl(hw);
            if last == u32::MAX {
                return Some(Err(Nak::Gone));
            }
            (last & l.data_in == 0).then_some(Ok(()))
        })
        .await;
        // linux: the X550 data-OE dance of ixgbe_get_i2c_data() per look.
        if l.data_oe_n != 0 {
            last |= l.data_oe_n;
            self.write_flush(hw, last);
        }
        let status = match r {
            Ok(Ok(())) => Ok(()),
            Ok(Err(e)) => Err(e),
            Err(_) => Err(Nak::NoAck),
        };
        let mut ctl = last;
        self.lower_clk(hw, &mut ctl).await;
        hw.sleep(self.timing.low).await;
        status
    }

    /// `ixgbe_i2c_bus_clear()`: nine clocks with `SDA` released, then a
    /// start and a stop.
    async fn bus_clear<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        self.start(hw).await;
        let mut ctl = self.read_ctl(hw);
        let _ = self.set_data(hw, &mut ctl, true).await;
        for _ in 0..9 {
            self.raise_clk(hw, &mut ctl).await;
            hw.sleep(self.timing.high).await;
            self.lower_clk(hw, &mut ctl).await;
            hw.sleep(self.timing.low).await;
        }
        self.start(hw).await;
        self.stop(hw).await;
    }

    /// One attempt: start, device address + write, offset, repeated
    /// start, device address + read, the byte, `NACK`, stop.
    async fn attempt<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        dev_addr: u8,
        offset: u8,
    ) -> core::result::Result<u8, Nak> {
        self.start(hw).await;
        self.clock_out_byte(hw, dev_addr).await?;
        self.get_ack(hw).await?;
        self.clock_out_byte(hw, offset).await?;
        self.get_ack(hw).await?;
        self.start(hw).await;
        self.clock_out_byte(hw, dev_addr | 1).await?;
        self.get_ack(hw).await?;
        let d = self.clock_in_byte(hw).await?;
        self.clock_out_bit(hw, true).await?;
        self.stop(hw).await;
        Ok(d)
    }

    /// `ixgbe_read_i2c_byte_generic_int()` with the lock: under the
    /// port's PHY semaphore, up to `retries` attempts (or
    /// `detect_retries` when `probing`), clearing the bus and pausing
    /// between them. A device that left the bus is [`Error::Gone`]; a
    /// module that never acknowledged is [`Fault::I2c`].
    #[allow(clippy::too_many_arguments)]
    pub async fn read_byte<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
        phy_mask: u32,
        dev_addr: u8,
        offset: u8,
        probing: bool,
    ) -> Result<u8> {
        let max = if probing {
            self.detect_retries
        } else {
            self.retries
        }
        .max(1);
        for _ in 0..max {
            sem.acquire(hw, phy_mask).await?;
            let r = self.attempt(hw, dev_addr, offset).await;
            match r {
                Ok(d) => {
                    sem.release(hw, phy_mask).await;
                    return Ok(d);
                }
                Err(Nak::Gone) => {
                    sem.release(hw, phy_mask).await;
                    return Err(Error::Gone);
                }
                Err(_) => {
                    self.bus_clear(hw).await;
                    sem.release(hw, phy_mask).await;
                    if hw.is_gone() {
                        return Err(Error::Gone);
                    }
                    hw.sleep(self.retry_pause).await;
                }
            }
        }
        Err(Fault::I2c { offset }.into())
    }
}
