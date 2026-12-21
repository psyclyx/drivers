//! SLIMbus addressing and bounded vendor register operations.
//!
//! linux: drivers/bluetooth/btfm_slim.c btfm_slim_get_logical_addr,
//! btfm_slim_hw_init, btfm_slim_read and btfm_slim_write.
use crate::{
    Config, Fault, Invalid, Port, Result, Wait, bus_error,
    regs::{self, Write},
};
use hw::{
    Hal, Kind,
    error::BusError,
    wait::{self, Paced},
};
use slimbus::{Access, Bus, Elemental, Logical, Space};

/// Interface hardware revision.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Revision {
    /// High nibble.
    pub major: u8,
    /// Low nibble.
    pub minor: u8,
    /// Stepping byte.
    pub step: u8,
}
/// Addresses and identity valid for one enumeration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Binding {
    /// Stream ports.
    pub pgd: Logical,
    /// Vendor controls.
    pub ifd: Logical,
    /// Interface silicon.
    pub revision: Revision,
}
/// Raw latched status collected by the bus owner. Bit numbers in
/// `rx` and `tx` are relative to the corresponding direction.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Interrupts {
    /// Interface events.
    pub interface: u8,
    /// Framer events.
    pub framer: u8,
    /// Generic device events.
    pub pgd: u8,
    /// Receive port bitmap.
    pub rx: u16,
    /// Transmit port bitmap.
    pub tx: u16,
}
impl Interrupts {
    /// Is this port in the status snapshot?
    #[must_use]
    pub const fn pending(self, port: Port) -> bool {
        let n = port as u8;
        if n >= 16 {
            self.rx & (1 << (n - 16)) != 0
        } else {
            self.tx & (1 << n) != 0
        }
    }
}

impl Config {
    async fn resolve<B: Bus + ?Sized, H: Hal + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        ea: Elemental,
        what: Wait,
    ) -> Result<Logical> {
        let mut lookup = Paced::start(h, what, self.timeouts.present);
        loop {
            match b.resolve(h, ea).await {
                Ok(Some(la)) => return lookup.ready(Ok(la)),
                Ok(None) => lookup.not_yet_unread().await?,
                Err(e) => return Err(bus_error(e.bus_kind())),
            }
        }
    }

    pub(crate) async fn bind<B: Bus + ?Sized, H: Hal + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Binding> {
        let pgd = self.resolve(b, h, self.addresses.pgd, Wait::Pgd).await?;
        let ifd = self.resolve(b, h, self.addresses.ifd, Wait::Ifd).await?;
        if pgd == ifd {
            return Err(Fault::Duplicate.into());
        }
        let msb = self.read(b, h, ifd, regs::HW_REV_MSB).await?;
        let step = self.read(b, h, ifd, regs::HW_REV_LSB).await?;
        Ok(Binding {
            pgd,
            ifd,
            revision: Revision {
                major: msb >> 4,
                minor: msb & 15,
                step,
            },
        })
    }
    // Only repeat idempotent accesses after an explicit adapter failure.
    // Transport timeouts may still own a published request.
    async fn transact<B: Bus + ?Sized, H: Hal + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        ifd: Logical,
        offset: u16,
        write: Option<u8>,
    ) -> Result<u8> {
        let mut left = self.retries.register;
        loop {
            let mut dst = [0];
            let access = match &write {
                None => Access::read(Space::Value, offset, &mut dst),
                Some(value) => Access::write(Space::Value, offset, core::slice::from_ref(value)),
            }
            .map_err(|_| Invalid::Register)?;
            match b.transfer(h, ifd, access).await {
                Ok(()) => return Ok(dst[0]),
                Err(e) if e.bus_kind() == Kind::Device && left != 0 => {
                    left -= 1;
                    wait::delay(h, self.timeouts.retry).await;
                }
                Err(e) => return Err(bus_error(e.bus_kind())),
            }
        }
    }
    pub(crate) async fn read<B: Bus + ?Sized, H: Hal + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        ifd: Logical,
        offset: u16,
    ) -> Result<u8> {
        self.transact(b, h, ifd, offset, None).await
    }
    pub(crate) async fn write<B: Bus + ?Sized, H: Hal + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        ifd: Logical,
        w: Write,
    ) -> Result<()> {
        self.transact(b, h, ifd, w.offset, Some(w.value)).await?;
        Ok(())
    }
    pub(crate) async fn snapshot<B: Bus + ?Sized, H: Hal + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        ifd: Logical,
    ) -> Result<Interrupts> {
        let interface = self.read(b, h, ifd, regs::INTF_INT_STATUS).await?;
        let framer = self.read(b, h, ifd, regs::FRM_INT_STATUS).await?;
        let pgd = self.read(b, h, ifd, regs::PGD_DEV_INT_STATUS).await?;
        let mut data = [0; 4];
        let a = Access::read(Space::Value, regs::PORT_INT_STATUS, &mut data)
            .map_err(|_| Invalid::Register)?;
        b.transfer(h, ifd, a)
            .await
            .map_err(|e| bus_error(e.bus_kind()))?;
        let [rx0, rx1, tx0, tx1] = data;
        Ok(Interrupts {
            interface,
            framer,
            pgd,
            rx: u16::from_le_bytes([rx0, rx1]),
            tx: u16::from_le_bytes([tx0, tx1]),
        })
    }
}

impl Interrupts {
    pub(crate) async fn clear<B: Bus + ?Sized, H: Hal + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        ifd: Logical,
    ) -> Result<()> {
        // W1C is not replay-safe if a new event arrives. Acknowledge
        // leaf sources first and never retry an ambiguous write.
        if self.rx != 0 || self.tx != 0 {
            let [r0, r1] = self.rx.to_le_bytes();
            let [t0, t1] = self.tx.to_le_bytes();
            let data = [r0, r1, t0, t1];
            let a = Access::write(Space::Value, regs::PORT_INT_CLR, &data)
                .map_err(|_| Invalid::Register)?;
            b.transfer(h, ifd, a)
                .await
                .map_err(|e| bus_error(e.bus_kind()))?;
        }
        for (offset, value) in [
            (regs::PGD_DEV_INT_CLR, self.pgd),
            (regs::FRM_INT_CLR, self.framer),
            (regs::INTF_INT_CLR, self.interface),
        ] {
            if value != 0 {
                let data = [value];
                let a =
                    Access::write(Space::Value, offset, &data).map_err(|_| Invalid::Register)?;
                b.transfer(h, ifd, a)
                    .await
                    .map_err(|e| bus_error(e.bus_kind()))?;
            }
        }
        Ok(())
    }
}
