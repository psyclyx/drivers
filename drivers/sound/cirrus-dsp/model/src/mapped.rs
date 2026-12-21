//! A decoded register view for probe audits. This is a simulation
//! interface only. Real transports go through SPI or I²C. Reads use a
//! 64-bit result so a legitimate all-ones mask is distinct from removal.
use super::{Registers, Target};
use cirrus_dsp::{Error, Register, Transport};
use core::{
    future::{Future, ready},
    marker::PhantomData,
};
use hw::{Diag, Mmio, Sleep, error::Vocabulary};
use sim::{Ctx, Device, Width};

impl<D: Registers> Device for Target<D> {
    fn mmio_read(&mut self, _: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(value) = self.presence.guard(offset, width) {
            return value;
        }
        assert_eq!(width, Width::W64);
        u64::from(self.device.read(Register::new(offset)))
    }
    fn mmio_write(&mut self, _: &mut Ctx, offset: usize, width: Width, value: u64) {
        if self.presence.accepts(offset, width) {
            assert_eq!(width, Width::W32);
            self.device.write(Register::new(offset), value as u32);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.device.irq_asserted()
    }
}
/// Route each word through a separate instrumentable register operation.
pub struct Mapped<M, V> {
    regs: M,
    vocab: PhantomData<fn() -> V>,
}
impl<M, V> Mapped<M, V> {
    /// Wrap a simulator mapping, optionally traced or fault-injected.
    pub const fn new(regs: M) -> Self {
        Self {
            regs,
            vocab: PhantomData,
        }
    }
}
impl<M: Mmio, V: Vocabulary> Transport for Mapped<M, V>
where
    V::Invalid: From<Error>,
{
    type Error = hw::Error<V>;
    fn image_error(error: Error) -> Self::Error {
        hw::Error::Invalid(error.into())
    }
    fn max_payload(&self) -> usize {
        128
    }
    fn read_raw<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        reg: Register,
        data: &mut [u8],
    ) -> impl Future<Output = Result<(), Self::Error>> {
        assert!(data.len().is_multiple_of(4));
        for (i, b) in data.as_chunks_mut::<4>().0.iter_mut().enumerate() {
            let response = self.regs.read64(reg.at(i, 4).offset);
            let Ok(value) = u32::try_from(response) else {
                return ready(Err(hw::Error::Gone));
            };
            *b = value.to_be_bytes();
        }
        ready(Ok(()))
    }
    fn write_raw<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        reg: Register,
        data: &[u8],
    ) -> impl Future<Output = Result<(), Self::Error>> {
        assert!(data.len().is_multiple_of(4));
        for (i, b) in data.as_chunks::<4>().0.iter().enumerate() {
            self.regs
                .write32(reg.at(i, 4).offset, u32::from_be_bytes(*b));
        }
        ready(Ok(()))
    }
}

/// Audit an entire exercise, then repeat it with the decoded register
/// interface removed after each successive word. The exercise owns setup
/// and virtual deadlines. Only accesses routed through its [probe::Faulty]
/// view count toward the returned sweep length.
pub fn sweep<D: Registers, V: Vocabulary>(
    map: hw::RegMap,
    mut exercise: impl FnMut(&probe::Removal) -> (sim::Sim<Target<D>>, Result<(), hw::Error<V>>),
) -> u64 {
    use probe::{Removal, audit};
    let baseline = Removal::after(u64::MAX);
    let (world, result) = exercise(&baseline);
    result.unwrap();
    let records = world.records();
    assert_eq!(audit::sync(&records, map).next(), None);
    assert_eq!(audit::fences(&records, map).next(), None);
    for at in 0..=baseline.accesses() {
        let plan = Removal::after(at);
        match exercise(&plan).1 {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "at {at}"),
            Err(e) => assert_eq!(e.kind(), hw::Kind::Gone, "at {at}"),
        }
    }
    baseline.accesses()
}
