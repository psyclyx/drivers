//! On-the-wire data only a memory-based (PCIe) controller has.
//!
//! Every NVMe codec a fabrics host shares (SQE, CQE, status, identify,
//! features, admin and NVM commands, SGLs, controller properties) is
//! `halos-nvme-spec` (`nvme_spec`). What stays here is the admin command
//! set's queue management, which a fabrics controller replaces with
//! Connect. PRP lists are [`crate::prp`], doorbells [`crate::regs`].
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`admin`] | Create/Delete I/O Submission and Completion Queue |

pub mod admin;
