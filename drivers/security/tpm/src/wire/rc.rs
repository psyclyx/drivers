//! TPM 2.0 response codes (TPM 2.0 Part 2 §6.6; Linux `enum
//! tpm2_return_codes`, `tpm2_rc_value()`).
//!
//! A response code is one of two formats. Format-zero (bit 7 clear) codes
//! name an error or warning directly; bit 8 (`RC_VER1`) marks a TPM 2.0
//! code and bit 11 (`RC_WARN`) a warning. Format-one (bit 7 set) codes
//! name a parameter, handle or session error and carry its number in bits
//! 8..11 with bit 6 saying "parameter"; Linux strips the number with
//! `rc & 0xbf` before comparing (`tpm2_rc_value`).

/// A TPM response code.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(transparent)]
pub struct Rc(pub u32);

impl Rc {
    /// `TPM2_RC_SUCCESS`.
    pub const SUCCESS: Self = Self(0x0000);
    /// `TPM2_RC_HASH` (format one).
    pub const HASH: Self = Self(0x0083);
    /// `TPM2_RC_HANDLE` (format one).
    pub const HANDLE: Self = Self(0x008B);
    /// `TPM2_RC_POLICY_FAIL` (format one): a policy does not hold.
    pub const POLICY_FAIL: Self = Self(0x009D);
    /// `TPM2_RC_INTEGRITY` (format one).
    pub const INTEGRITY: Self = Self(0x009F);
    /// `TPM2_RC_INITIALIZE`: the TPM has not run `TPM2_Startup`.
    pub const INITIALIZE: Self = Self(0x0100);
    /// `TPM2_RC_FAILURE`: failure mode.
    pub const FAILURE: Self = Self(0x0101);
    /// `TPM2_RC_DISABLED`.
    pub const DISABLED: Self = Self(0x0120);
    /// `TPM2_RC_UPGRADE`: field upgrade mode.
    pub const UPGRADE: Self = Self(0x012D);
    /// `TPM2_RC_COMMAND_CODE`: unknown command.
    pub const COMMAND_CODE: Self = Self(0x0143);
    /// `TPM2_RC_SESSION_MEMORY` (warning).
    pub const SESSION_MEMORY: Self = Self(0x0903);
    /// `TPM2_RC_TESTING` (warning): self tests are still running.
    pub const TESTING: Self = Self(0x090A);
    /// `TPM2_RC_REFERENCE_H0` (warning).
    pub const REFERENCE_H0: Self = Self(0x0910);
    /// `TPM2_RC_RETRY` (warning): the command may be retried.
    pub const RETRY: Self = Self(0x0922);
    /// TPM 1.2 `TPM_ERR_DISABLED`, which `tpm_transmit_cmd` does not log.
    pub const TPM1_DISABLED: Self = Self(7);
    /// TPM 1.2 `TPM_ERR_DEACTIVATED`.
    pub const TPM1_DEACTIVATED: Self = Self(6);

    /// `RC_FMT1`: bit 7, the format-one marker.
    pub const FMT1: u32 = 0x080;
    /// `RC_VER1`: bit 8, a TPM 2.0 format-zero code.
    pub const VER1: u32 = 0x100;
    /// `RC_WARN`: bit 11, a format-zero warning.
    pub const WARN: u32 = 0x800;
    /// `RC_P`: bit 6 of a format-one code, "parameter" rather than handle
    /// or session.
    pub const P: u32 = 0x040;

    /// Success?
    #[inline]
    #[must_use]
    pub const fn is_success(self) -> bool {
        self.0 == 0
    }
    /// Format one: a handle, session or parameter error.
    #[inline]
    #[must_use]
    pub const fn is_format_one(self) -> bool {
        self.0 & Self::FMT1 != 0
    }
    /// `tpm2_rc_value`: the code with the format-one number and P bit
    /// stripped, so it can be compared with the `TPM2_RC_*` constants.
    #[inline]
    #[must_use]
    pub const fn value(self) -> Self {
        if self.is_format_one() {
            Self(self.0 & 0xbf)
        } else {
            self
        }
    }
    /// A format-zero warning (`RC_WARN` set): `TESTING`, `RETRY`, ...
    #[inline]
    #[must_use]
    pub const fn is_warning(self) -> bool {
        !self.is_format_one() && self.0 & Self::WARN != 0
    }
    /// For a format-one code: the one-based number of the offending
    /// parameter (`Some((true, n))`) or handle/session (`Some((false, n))`).
    #[inline]
    #[must_use]
    pub const fn format_one_number(self) -> Option<(bool, u8)> {
        if self.is_format_one() {
            Some((self.0 & Self::P != 0, ((self.0 >> 8) & 0xf) as u8))
        } else {
            None
        }
    }
    /// A TPM 1.2 code (`RC_VER1` clear and not format one, non-zero).
    #[inline]
    #[must_use]
    pub const fn is_tpm1(self) -> bool {
        self.0 != 0 && !self.is_format_one() && self.0 & Self::VER1 == 0
    }
    /// Should `tpm_transmit` retry this (`TPM2_RC_RETRY`, or `TESTING`
    /// unless the command was `SelfTest` itself)?
    #[inline]
    #[must_use]
    pub const fn is_retryable(self, command: u32) -> bool {
        self.0 == Self::RETRY.0
            || (self.0 == Self::TESTING.0 && command != crate::wire::header::cc::SELF_TEST)
    }
}

impl core::fmt::Display for Rc {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let name = match self.value() {
            Self::SUCCESS => "SUCCESS",
            Self::HASH => "HASH",
            Self::HANDLE => "HANDLE",
            Self::POLICY_FAIL => "POLICY_FAIL",
            Self::INTEGRITY => "INTEGRITY",
            Self::INITIALIZE => "INITIALIZE",
            Self::FAILURE => "FAILURE",
            Self::DISABLED => "DISABLED",
            Self::UPGRADE => "UPGRADE",
            Self::COMMAND_CODE => "COMMAND_CODE",
            Self::SESSION_MEMORY => "SESSION_MEMORY",
            Self::TESTING => "TESTING",
            Self::REFERENCE_H0 => "REFERENCE_H0",
            Self::RETRY => "RETRY",
            _ => "",
        };
        if name.is_empty() {
            write!(f, "TPM_RC {:#05x}", self.0)
        } else {
            write!(f, "TPM_RC_{name} ({:#05x})", self.0)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_values() {
        // tpm2_rc_value strips the parameter number of a format-one code.
        assert_eq!(Rc(0x0183).value(), Rc::HASH);
        assert_eq!(Rc(0x01c3).value(), Rc::HASH);
        assert_eq!(Rc(0x0183).format_one_number(), Some((false, 1)));
        assert_eq!(Rc(0x02c3).format_one_number(), Some((true, 2)));
        assert_eq!(Rc::RETRY.value(), Rc::RETRY);
        assert_eq!(Rc::RETRY.format_one_number(), None);
        assert!(Rc::RETRY.is_warning() && Rc::TESTING.is_warning());
        assert!(!Rc::INITIALIZE.is_warning() && !Rc::HASH.is_warning());
        assert!(Rc::RETRY.is_retryable(cc_self_test()));
        assert!(Rc::TESTING.is_retryable(crate::wire::header::cc::GET_RANDOM));
        assert!(!Rc::TESTING.is_retryable(cc_self_test()));
        assert!(!Rc::SUCCESS.is_retryable(0));
        assert!(Rc::TPM1_DISABLED.is_tpm1() && !Rc::INITIALIZE.is_tpm1());
        assert_eq!(std::format!("{}", Rc::RETRY), "TPM_RC_RETRY (0x922)");
        assert_eq!(std::format!("{}", Rc(0x1234)), "TPM_RC 0x1234");
    }

    fn cc_self_test() -> u32 {
        crate::wire::header::cc::SELF_TEST
    }

    proptest! {
        #[test]
        fn value_matches_linux(rc: u32) {
            let want = if rc & 0x80 != 0 { rc & 0xbf } else { rc };
            prop_assert_eq!(Rc(rc).value().0, want);
            prop_assert_eq!(Rc(rc).is_format_one(), rc & 0x80 != 0);
        }
    }
}
