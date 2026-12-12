//! Event queue entries (`struct mlx5_eqe`, `union ev_data` in
//! `device.h`; event types `enum mlx5_event` in `mlx5_ifc.h`).
//!
//! An EQE is 64 bytes: `type` at byte 1, `sub_type` at byte 3, the event
//! data at byte 0x20, `signature` and `owner` in the last two bytes.

/// Bytes of an EQE (`MLX5_EQE_SIZE`).
pub const EQE_SIZE: usize = 64;
/// `log2` of [`EQE_SIZE`].
pub const EQE_SHIFT: u32 = 6;
/// Offset of `type`.
pub const TYPE: usize = 1;
/// Offset of `sub_type`.
pub const SUB_TYPE: usize = 3;
/// Offset of `data`.
pub const DATA: usize = 0x20;
/// Offset of `owner`.
pub const OWNER: usize = 0x3f;
/// What the host writes to every `owner` before the EQ is created
/// (`MLX5_EQE_OWNER_INIT_VAL`): not valid on the first pass.
pub const OWNER_INIT: u8 = 0x1;

/// Event types (`MLX5_EVENT_TYPE_*`) this driver decodes or subscribes.
pub mod event_type {
    /// Completion on a CQ.
    pub const COMP: u8 = 0x00;
    /// A CQ overflowed or was misused.
    pub const CQ_ERROR: u8 = 0x04;
    /// A work queue entered a catastrophic error.
    pub const WQ_CATAS_ERROR: u8 = 0x05;
    /// Internal error.
    pub const INTERNAL_ERROR: u8 = 0x08;
    /// Port state changed.
    pub const PORT_CHANGE: u8 = 0x09;
    /// A command completed (event mode).
    pub const CMD: u8 = 0x0a;
    /// The firmware asks for (or returns) pages.
    pub const PAGE_REQUEST: u8 = 0x0b;
    /// NIC vport context changed.
    pub const NIC_VPORT_CHANGE: u8 = 0x0d;
}

/// `MLX5_PORT_CHANGE_SUBTYPE_*`.
pub mod port_subtype {
    /// Link down.
    pub const DOWN: u8 = 1;
    /// Link active.
    pub const ACTIVE: u8 = 4;
    /// Initialized.
    pub const INITIALIZED: u8 = 5;
}

/// `ec_function` bit: the request is for the embedded CPU function.
pub const EC_FUNCTION_MASK: u16 = 0x8000;
/// `ec_function` bit: release every page of the function.
pub const RELEASE_ALL_PAGES_MASK: u16 = 0x4000;

/// One event, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// Completions are waiting on CQ `cqn` (`mlx5_eq_comp_int()`).
    Completion {
        /// The CQ.
        cqn: u32,
    },
    /// Commands completed: bit `n` of `vector` is entry `n`
    /// (`mlx5_cmd_comp_handler()`).
    Command {
        /// The completed entries.
        vector: u32,
    },
    /// The firmware asks for pages (`npages > 0`) or offers them back
    /// (`< 0`) (`req_pages_handler()`).
    PageRequest {
        /// `func_id`.
        function_id: u16,
        /// `num_pages`.
        npages: i32,
        /// `EC_FUNCTION_MASK`.
        ec_function: bool,
        /// `RELEASE_ALL_PAGES_MASK`.
        release_all: bool,
    },
    /// The port's state changed (`port_change()` in `events.c`).
    PortChange {
        /// Port number, from 1.
        port: u8,
        /// `MLX5_PORT_CHANGE_SUBTYPE_*`.
        subtype: u8,
    },
    /// A CQ reported an error (`cq_err_event_notifier()`).
    CqError {
        /// The CQ.
        cqn: u32,
        /// `syndrome`.
        syndrome: u8,
    },
    /// Anything else.
    Other {
        /// `type`.
        event_type: u8,
        /// `sub_type`.
        sub_type: u8,
    },
}

#[inline(always)]
fn be32(b: &[u8; EQE_SIZE], at: usize) -> u32 {
    u32::from_be_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

#[inline(always)]
fn be16(b: &[u8; EQE_SIZE], at: usize) -> u16 {
    u16::from_be_bytes([b[at], b[at + 1]])
}

impl Event {
    /// Decode an EQE the device owns no longer.
    #[must_use]
    pub fn decode(e: &[u8; EQE_SIZE]) -> Self {
        let d = DATA;
        match e[TYPE] {
            event_type::COMP => Self::Completion {
                cqn: be32(e, d + 24) & 0xff_ffff,
            },
            event_type::CMD => Self::Command { vector: be32(e, d) },
            event_type::PAGE_REQUEST => {
                let ec = be16(e, d);
                Self::PageRequest {
                    function_id: be16(e, d + 2),
                    npages: be32(e, d + 4).cast_signed(),
                    ec_function: ec & EC_FUNCTION_MASK != 0,
                    release_all: ec & RELEASE_ALL_PAGES_MASK != 0,
                }
            }
            event_type::PORT_CHANGE => Self::PortChange {
                port: (e[d + 8] >> 4) & 0xf,
                subtype: e[SUB_TYPE],
            },
            event_type::CQ_ERROR => Self::CqError {
                cqn: be32(e, d) & 0xff_ffff,
                syndrome: e[d + 11],
            },
            t => Self::Other {
                event_type: t,
                sub_type: e[SUB_TYPE],
            },
        }
    }

    /// The EQE for this event with `owner` (what a device writes; for
    /// models and tests).
    #[must_use]
    pub fn encode(&self, owner: u8) -> [u8; EQE_SIZE] {
        let mut e = [0u8; EQE_SIZE];
        let d = DATA;
        let put32 = |e: &mut [u8; EQE_SIZE], at: usize, v: u32| {
            e[at..at + 4].copy_from_slice(&v.to_be_bytes());
        };
        match *self {
            Self::Completion { cqn } => {
                e[TYPE] = event_type::COMP;
                put32(&mut e, d + 24, cqn & 0xff_ffff);
            }
            Self::Command { vector } => {
                e[TYPE] = event_type::CMD;
                put32(&mut e, d, vector);
            }
            Self::PageRequest {
                function_id,
                npages,
                ec_function,
                release_all,
            } => {
                e[TYPE] = event_type::PAGE_REQUEST;
                let mut ec = 0u16;
                if ec_function {
                    ec |= EC_FUNCTION_MASK;
                }
                if release_all {
                    ec |= RELEASE_ALL_PAGES_MASK;
                }
                e[d..d + 2].copy_from_slice(&ec.to_be_bytes());
                e[d + 2..d + 4].copy_from_slice(&function_id.to_be_bytes());
                put32(&mut e, d + 4, npages.cast_unsigned());
            }
            Self::PortChange { port, subtype } => {
                e[TYPE] = event_type::PORT_CHANGE;
                e[SUB_TYPE] = subtype;
                e[d + 8] = (port & 0xf) << 4;
            }
            Self::CqError { cqn, syndrome } => {
                e[TYPE] = event_type::CQ_ERROR;
                put32(&mut e, d, cqn & 0xff_ffff);
                e[d + 11] = syndrome;
            }
            Self::Other {
                event_type,
                sub_type,
            } => {
                e[TYPE] = event_type;
                e[SUB_TYPE] = sub_type;
            }
        }
        e[OWNER] = owner;
        e
    }
}

/// Is the entry at consumer index `ci` of an EQ of `1 << log_size`
/// entries the software's (`next_eqe_sw()`: `(owner ^ (ci >> log_sz)) &
/// 1` is zero)?
#[inline(always)]
#[must_use]
pub const fn eqe_is_sw(owner: u8, ci: u32, log_size: u32) -> bool {
    (owner as u32 ^ (ci >> log_size)) & 1 == 0
}

/// The `owner` value a device writes for producer index `pi`: the pass
/// number's low bit.
#[inline(always)]
#[must_use]
pub const fn eqe_owner_for(pi: u32, log_size: u32) -> u8 {
    ((pi >> log_size) & 1) as u8
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn page_request_decodes_like_req_pages_handler() {
        let e = Event::PageRequest {
            function_id: 0,
            npages: -12,
            ec_function: false,
            release_all: true,
        };
        let raw = e.encode(0);
        assert_eq!(raw[TYPE], 0x0b);
        assert_eq!(&raw[0x24..0x28], &(-12i32).to_be_bytes());
        assert_eq!(Event::decode(&raw), e);
    }

    #[test]
    fn first_pass_needs_owner_zero() {
        assert!(!eqe_is_sw(OWNER_INIT, 0, 4));
        assert!(eqe_is_sw(eqe_owner_for(0, 4), 0, 4));
        assert!(eqe_is_sw(eqe_owner_for(16, 4), 16, 4));
        assert!(!eqe_is_sw(eqe_owner_for(0, 4), 16, 4));
    }

    proptest! {
        #[test]
        fn events_round_trip(cqn in 0u32..0x100_0000, port in 1u8..16, sub: u8, n: i32, f: u16) {
            for e in [
                Event::Completion { cqn },
                Event::Command { vector: cqn },
                Event::PortChange { port, subtype: sub },
                Event::CqError { cqn, syndrome: sub },
                Event::PageRequest { function_id: f, npages: n, ec_function: f & 1 == 1, release_all: f & 2 == 2 },
            ] {
                prop_assert_eq!(Event::decode(&e.encode(1)), e);
            }
        }

        #[test]
        fn the_device_owner_is_valid_exactly_on_its_own_pass(pi in 0u32..1_000_000, log in 1u32..12) {
            // An entry written on pass `pi >> log` is software-owned for a
            // consumer on the same pass and not for one a pass behind.
            prop_assert!(eqe_is_sw(eqe_owner_for(pi, log), pi, log));
            if pi >= 1 << log {
                prop_assert!(!eqe_is_sw(eqe_owner_for(pi - (1 << log), log), pi, log));
            }
        }
    }
}
