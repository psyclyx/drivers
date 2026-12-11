//! Interrupt vectors: Linux's fixed assignments
//! (`arch/x86/include/asm/irq_vectors.h`), the position of a vector in the
//! eight 32-bit IRR/ISR/TMR registers (`APIC_VECTOR_TO_REG_OFFSET`), the
//! priority class, and `apic_find_highest_vector`.

/// `NMI_VECTOR`: an IPI to this vector is sent as an NMI (`__prepare_ICR`).
pub const NMI_VECTOR: u8 = 0x02;
/// `FIRST_EXTERNAL_VECTOR`: vectors below are exceptions.
pub const FIRST_EXTERNAL_VECTOR: u8 = 0x20;
/// `SPURIOUS_APIC_VECTOR` (its low nibble must be `0xf`).
pub const SPURIOUS_APIC_VECTOR: u8 = 0xff;
/// `ERROR_APIC_VECTOR`.
pub const ERROR_APIC_VECTOR: u8 = 0xfe;
/// `RESCHEDULE_VECTOR`.
pub const RESCHEDULE_VECTOR: u8 = 0xfd;
/// `CALL_FUNCTION_VECTOR`.
pub const CALL_FUNCTION_VECTOR: u8 = 0xfc;
/// `CALL_FUNCTION_SINGLE_VECTOR`.
pub const CALL_FUNCTION_SINGLE_VECTOR: u8 = 0xfb;
/// `THERMAL_APIC_VECTOR`.
pub const THERMAL_APIC_VECTOR: u8 = 0xfa;
/// `REBOOT_VECTOR`.
pub const REBOOT_VECTOR: u8 = 0xf8;
/// `LOCAL_TIMER_VECTOR`.
pub const LOCAL_TIMER_VECTOR: u8 = 0xec;
/// The lowest vector the APIC accepts: 0-15 raise "illegal vector" in
/// `APIC_ESR` (SDM 11.5.3).
pub const FIRST_LEGAL_VECTOR: u8 = 16;
/// Vectors in the IRR/ISR/TMR bitmaps.
pub const NR_VECTORS: usize = 256;

/// `ISA_IRQ_VECTOR(irq)`: where Linux puts legacy IRQ `irq` (`0x30 + irq`).
#[must_use]
#[inline(always)]
pub const fn isa_irq_vector(irq: u8) -> u8 {
    ((FIRST_EXTERNAL_VECTOR + 16) & !15) + irq
}

/// The register offset (from `APIC_ISR`/`APIC_TMR`/`APIC_IRR`) and bit
/// mask of `vector` (`APIC_VECTOR_TO_REG_OFFSET`, `APIC_VECTOR_TO_BIT_NUMBER`).
#[must_use]
#[inline(always)]
pub const fn ir_position(vector: u8) -> (usize, u32) {
    ((vector as usize / 32) * 0x10, 1 << (vector % 32))
}

/// The priority class: the high nibble. The APIC delivers a vector only
/// when its class is above the processor priority's class.
#[must_use]
#[inline(always)]
pub const fn priority_class(vector: u8) -> u8 {
    vector >> 4
}

/// `apic_find_highest_vector`: the highest vector set in an IRR/ISR/TMR
/// image (`regs[i]` is the register at `0x10 * i`).
#[must_use]
pub fn highest_vector(regs: &[u32; 8]) -> Option<u8> {
    regs.iter()
        .enumerate()
        .rev()
        .find(|(_, r)| **r != 0)
        .map(|(i, r)| (i * 32 + 31 - r.leading_zeros() as usize) as u8)
}

/// Is `vector` set in the image?
#[must_use]
#[inline]
pub const fn test_vector(regs: &[u32; 8], vector: u8) -> bool {
    regs[vector as usize / 32] & (1 << (vector % 32)) != 0
}

/// Every vector set in the image, ascending.
pub fn vectors(regs: &[u32; 8]) -> impl Iterator<Item = u8> + '_ {
    regs.iter().enumerate().flat_map(|(i, &r)| {
        (0..32u32)
            .filter(move |b| r & (1 << b) != 0)
            .map(move |b| (i as u32 * 32 + b) as u8)
    })
}

/// The processor priority the APIC computes from the task priority and the
/// highest in-service vector (SDM 11.8.3.1): `PPR = TPR` when the task
/// priority class is at least the in-service class, else `ISRV & 0xf0`.
#[must_use]
#[inline]
pub const fn processor_priority(tpr: u8, isrv: Option<u8>) -> u8 {
    let isrv = match isrv {
        Some(v) => v,
        None => 0,
    };
    if tpr >> 4 >= isrv >> 4 {
        tpr
    } else {
        isrv & 0xf0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_constants() {
        assert_eq!(isa_irq_vector(0), 0x30);
        assert_eq!(isa_irq_vector(15), 0x3f);
        assert_eq!(SPURIOUS_APIC_VECTOR & 0xf, 0xf);
        assert_eq!(ir_position(0xec), (0x70, 1 << 12));
        assert_eq!(ir_position(0), (0, 1));
        assert_eq!(ir_position(255), (0x70, 1 << 31));
        assert_eq!(highest_vector(&[0; 8]), None);
        let mut r = [0u32; 8];
        r[1] = 1 << 4; // 0x24
        r[7] = 1 << 12; // 0xec
        assert_eq!(highest_vector(&r), Some(0xec));
        assert_eq!(vectors(&r).collect::<std::vec::Vec<_>>(), [0x24, 0xec]);
        assert_eq!(processor_priority(0x10, None), 0x10);
        assert_eq!(processor_priority(0x10, Some(0xec)), 0xe0);
        assert_eq!(processor_priority(0xf3, Some(0xec)), 0xf3);
    }

    proptest! {
        #[test]
        fn highest_is_the_maximum(bits: [u32; 8]) {
            let want = vectors(&bits).max();
            prop_assert_eq!(highest_vector(&bits), want);
            for v in vectors(&bits) {
                prop_assert!(test_vector(&bits, v));
                let (off, mask) = ir_position(v);
                prop_assert!(bits[off / 0x10] & mask != 0);
            }
        }
    }
}
