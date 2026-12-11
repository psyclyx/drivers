//! Model-specific registers, as the caller reaches them.
//!
//! A crate that forbids `unsafe` and builds for wasm cannot execute
//! `rdmsr`/`wrmsr`/`rdtsc`, so everything the APIC does through MSRs (the
//! x2APIC register file, `MSR_IA32_APICBASE`, `MSR_IA32_TSC_DEADLINE`)
//! goes through [`Msr`], implemented with inline assembly on bare metal,
//! with trap handlers in a hypervisor, with the model's handle in tests
//! (`pure_apic_model::ModelMsr`). Methods take `&self` like
//! [`Mmio`](pure_hw::Mmio).

use crate::regs::MSR_IA32_TSC;

/// The MSR space of the CPU this value runs on.
pub trait Msr {
    /// `rdmsr`.
    fn rdmsr(&self, msr: u32) -> u64;
    /// `wrmsr`.
    fn wrmsr(&self, msr: u32, value: u64);
    /// `weak_wrmsr_fence()`: `mfence; lfence` before an x2APIC MSR write
    /// that must be ordered after earlier stores ("x2apic MSRs are special
    /// and need a special fence": `WRMSR` to them is not serialising). A
    /// CPU with `X86_FEATURE_APIC_MSRS_FENCE` clear, a hypervisor trap or
    /// a simulator may do nothing.
    fn wrmsr_fence(&self);
    /// `rdtsc`. The default reads `MSR_IA32_TSC`, which is the same counter.
    #[inline(always)]
    fn rdtsc(&self) -> u64 {
        self.rdmsr(MSR_IA32_TSC)
    }
}

impl<R: Msr + ?Sized> Msr for &R {
    #[inline(always)]
    fn rdmsr(&self, msr: u32) -> u64 {
        (**self).rdmsr(msr)
    }
    #[inline(always)]
    fn wrmsr(&self, msr: u32, value: u64) {
        (**self).wrmsr(msr, value);
    }
    #[inline(always)]
    fn wrmsr_fence(&self) {
        (**self).wrmsr_fence();
    }
    #[inline(always)]
    fn rdtsc(&self) -> u64 {
        (**self).rdtsc()
    }
}

/// No MSR access: for an xAPIC caller whose CPU has no TSC-deadline timer
/// (or a wasm host), where the driver never needs one. Reads return zero,
/// writes are dropped.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NoMsr;

impl Msr for NoMsr {
    #[inline(always)]
    fn rdmsr(&self, _: u32) -> u64 {
        0
    }
    #[inline(always)]
    fn wrmsr(&self, _: u32, _: u64) {}
    #[inline(always)]
    fn wrmsr_fence(&self) {}
}
