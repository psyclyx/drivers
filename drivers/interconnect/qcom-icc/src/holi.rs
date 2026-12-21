// SPDX-License-Identifier: GPL-2.0-only
// Topology derived from drivers/interconnect/qcom/{holi.c,rpm-ids.h}
// and include/dt-bindings/interconnect/qcom,holi.h.
// Copyright (c) 2020-2021, The Linux Foundation. All rights reserved.
// Copyright (c) 2023, Qualcomm Innovation Center, Inc. All rights reserved.
//! Holi interconnect descriptors in numeric binding order.
use crate::{
    Fabric, Id, Node,
    qos::Port::{Bimc, Qnoc},
};
use rpm::Resource;
/// apps proc (binding 0).
pub const MASTER_AMPSS_M0: Id = Id(0);
/// mas snoc bimc rt (binding 1).
pub const MASTER_SNOC_BIMC_RT: Id = Id(1);
/// mas snoc bimc nrt (binding 2).
pub const MASTER_SNOC_BIMC_NRT: Id = Id(2);
/// mas snoc bimc (binding 3).
pub const SNOC_BIMC_MAS: Id = Id(3);
/// qnm gpu (binding 4).
pub const MASTER_GRAPHICS_3D: Id = Id(4);
/// qnm cdsp (binding 5).
pub const MASTER_CDSP_PROC: Id = Id(5);
/// tcu 0 (binding 6).
pub const MASTER_TCU_0: Id = Id(6);
/// qup0 core master (binding 7).
pub const MASTER_QUP_CORE_0: Id = Id(7);
/// qup1 core master (binding 8).
pub const MASTER_QUP_CORE_1: Id = Id(8);
/// mas crypto c0 (binding 9).
pub const MASTER_CRYPTO_CORE0: Id = Id(9);
/// mas snoc cnoc (binding 10).
pub const SNOC_CNOC_MAS: Id = Id(10);
/// xm qdss dap (binding 11).
pub const MASTER_QDSS_DAP: Id = Id(11);
/// qnm camera nrt (binding 12).
pub const MASTER_CAMNOC_SF: Id = Id(12);
/// qnm camera rt (binding 13).
pub const MASTER_CAMNOC_HF: Id = Id(13);
/// qxm mdp0 (binding 14).
pub const MASTER_MDP_PORT0: Id = Id(14);
/// qxm venus0 (binding 15).
pub const MASTER_VIDEO_P0: Id = Id(15);
/// qxm venus cpu (binding 16).
pub const MASTER_VIDEO_PROC: Id = Id(16);
/// mas snoc cfg (binding 17).
pub const MASTER_SNOC_CFG: Id = Id(17);
/// qhm tic (binding 18).
pub const MASTER_TIC: Id = Id(18);
/// mas a1noc snoc (binding 19).
pub const A1NOC_SNOC_MAS: Id = Id(19);
/// mas a2noc snoc (binding 20).
pub const A2NOC_SNOC_MAS: Id = Id(20);
/// mas bimc snoc (binding 21).
pub const BIMC_SNOC_MAS: Id = Id(21);
/// qxm pimem (binding 22).
pub const MASTER_PIMEM: Id = Id(22);
/// qhm qup0 (binding 23).
pub const MASTER_QUP_0: Id = Id(23);
/// qhm qup1 (binding 24).
pub const MASTER_QUP_1: Id = Id(24);
/// xm emmc (binding 25).
pub const MASTER_EMMC: Id = Id(25);
/// xm sdc2 (binding 26).
pub const MASTER_SDCC_2: Id = Id(26);
/// xm ufs mem (binding 27).
pub const MASTER_UFS_MEM: Id = Id(27);
/// qhm qdss bam (binding 28).
pub const MASTER_QDSS_BAM: Id = Id(28);
/// qxm ipa (binding 29).
pub const MASTER_IPA: Id = Id(29);
/// xm qdss etr (binding 30).
pub const MASTER_QDSS_ETR: Id = Id(30);
/// xm usb3 0 (binding 31).
pub const MASTER_USB3_0: Id = Id(31);
/// qnm camera nrt snoc (binding 32).
pub const MASTER_CAMNOC_SF_SNOC: Id = Id(32);
/// qnm camera rt snoc (binding 33).
pub const MASTER_CAMNOC_HF_SNOC: Id = Id(33);
/// qxm mdp0 snoc (binding 34).
pub const MASTER_MDP_PORT0_SNOC: Id = Id(34);
/// qxm venus0 snoc (binding 35).
pub const MASTER_VIDEO_P0_SNOC: Id = Id(35);
/// qxm venus cpu snoc (binding 36).
pub const MASTER_VIDEO_PROC_SNOC: Id = Id(36);
/// mas snoc rt (binding 37).
pub const MASTER_SNOC_RT: Id = Id(37);
/// mas snoc nrt (binding 38).
pub const MASTER_SNOC_NRT: Id = Id(38);
/// ebi (binding 512).
pub const SLAVE_EBI: Id = Id(39);
/// slv bimc snoc (binding 513).
pub const BIMC_SNOC_SLV: Id = Id(40);
/// qhs pka wrapper (binding 514).
pub const SLAVE_PKA_CORE: Id = Id(41);
/// qup0 core slave (binding 515).
pub const SLAVE_QUP_CORE_0: Id = Id(42);
/// qup1 core slave (binding 516).
pub const SLAVE_QUP_CORE_1: Id = Id(43);
/// qhs bimc cfg (binding 517).
pub const SLAVE_BIMC_CFG: Id = Id(44);
/// qhs apss (binding 518).
pub const SLAVE_APPSS: Id = Id(45);
/// qhs camera nrt throttle cfg (binding 519).
pub const SLAVE_CAMERA_NRT_THROTTLE_CFG: Id = Id(46);
/// qhs camera rt throttle cfg (binding 520).
pub const SLAVE_CAMERA_RT_THROTTLE_CFG: Id = Id(47);
/// qhs camera ss cfg (binding 521).
pub const SLAVE_CAMERA_CFG: Id = Id(48);
/// qhs clk ctl (binding 522).
pub const SLAVE_CLK_CTL: Id = Id(49);
/// qhs compute dsp cfg (binding 523).
pub const SLAVE_DSP_CFG: Id = Id(50);
/// qhs cpr cx (binding 524).
pub const SLAVE_RBCPR_CX_CFG: Id = Id(51);
/// qhs cpr mx (binding 525).
pub const SLAVE_RBCPR_MX_CFG: Id = Id(52);
/// qhs crypto0 cfg (binding 526).
pub const SLAVE_CRYPTO_0_CFG: Id = Id(53);
/// qhs dcc cfg (binding 527).
pub const SLAVE_DCC_CFG: Id = Id(54);
/// qhs ddr phy cfg (binding 528).
pub const SLAVE_DDR_PHY_CFG: Id = Id(55);
/// qhs ddr ss cfg (binding 529).
pub const SLAVE_DDR_SS_CFG: Id = Id(56);
/// qhs disp ss cfg (binding 530).
pub const SLAVE_DISPLAY_CFG: Id = Id(57);
/// qhs display throttle cfg (binding 531).
pub const SLAVE_DISPLAY_THROTTLE_CFG: Id = Id(58);
/// qhs emmc cfg (binding 532).
pub const SLAVE_EMMC_CFG: Id = Id(59);
/// qhs gpuss cfg (binding 533).
pub const SLAVE_GRAPHICS_3D_CFG: Id = Id(60);
/// qhs hw km (binding 534).
pub const SLAVE_HWKM: Id = Id(61);
/// qhs imem cfg (binding 535).
pub const SLAVE_IMEM_CFG: Id = Id(62);
/// qhs ipa cfg (binding 536).
pub const SLAVE_IPA_CFG: Id = Id(63);
/// qhs lpass (binding 537).
pub const SLAVE_LPASS: Id = Id(64);
/// qhs mapss (binding 538).
pub const SLAVE_MAPSS: Id = Id(65);
/// qhs mesg ram (binding 539).
pub const SLAVE_MESSAGE_RAM: Id = Id(66);
/// qhs pdm (binding 540).
pub const SLAVE_PDM: Id = Id(67);
/// qhs pimem cfg (binding 541).
pub const SLAVE_PIMEM_CFG: Id = Id(68);
/// qhs pmic arb (binding 542).
pub const SLAVE_PMIC_ARB: Id = Id(69);
/// qhs qdss cfg (binding 543).
pub const SLAVE_QDSS_CFG: Id = Id(70);
/// qhs qm cfg (binding 544).
pub const SLAVE_QM_CFG: Id = Id(71);
/// qhs qm mpu cfg (binding 545).
pub const SLAVE_QM_MPU_CFG: Id = Id(72);
/// qhs qup0 (binding 546).
pub const SLAVE_QUP_0: Id = Id(73);
/// qhs qup1 (binding 547).
pub const SLAVE_QUP_1: Id = Id(74);
/// qhs rpm (binding 548).
pub const SLAVE_RPM: Id = Id(75);
/// qhs sdc2 (binding 549).
pub const SLAVE_SDCC_2: Id = Id(76);
/// qhs security (binding 550).
pub const SLAVE_SECURITY: Id = Id(77);
/// slv snoc cfg (binding 551).
pub const SLAVE_SNOC_CFG: Id = Id(78);
/// qhs tcsr (binding 552).
pub const SLAVE_TCSR: Id = Id(79);
/// qhs tlmm (binding 553).
pub const SLAVE_TLMM: Id = Id(80);
/// qhs ufs mem cfg (binding 554).
pub const SLAVE_UFS_MEM_CFG: Id = Id(81);
/// qhs usb3 0 (binding 555).
pub const SLAVE_USB3: Id = Id(82);
/// qhs venus cfg (binding 556).
pub const SLAVE_VENUS_CFG: Id = Id(83);
/// qhs venus throttle cfg (binding 557).
pub const SLAVE_VENUS_THROTTLE_CFG: Id = Id(84);
/// qhs vsense ctrl cfg (binding 558).
pub const SLAVE_VSENSE_CTRL_CFG: Id = Id(85);
/// slv snoc bimc nrt (binding 559).
pub const SLAVE_SNOC_BIMC_NRT: Id = Id(86);
/// slv snoc bimc rt (binding 560).
pub const SLAVE_SNOC_BIMC_RT: Id = Id(87);
/// slv snoc cnoc (binding 561).
pub const SNOC_CNOC_SLV: Id = Id(88);
/// qxs imem (binding 562).
pub const SLAVE_OCIMEM: Id = Id(89);
/// qxs pimem (binding 563).
pub const SLAVE_PIMEM: Id = Id(90);
/// slv snoc bimc (binding 564).
pub const SNOC_BIMC_SLV: Id = Id(91);
/// srvc snoc (binding 565).
pub const SLAVE_SERVICE_SNOC: Id = Id(92);
/// xs qdss stm (binding 566).
pub const SLAVE_QDSS_STM: Id = Id(93);
/// slv a1noc snoc (binding 567).
pub const A1NOC_SNOC_SLV: Id = Id(94);
/// slv a2noc snoc (binding 568).
pub const A2NOC_SNOC_SLV: Id = Id(95);
/// slv camera rt snoc (binding 569).
pub const SLAVE_CAMNOC_HF_SNOC: Id = Id(96);
/// slv mdp0 snoc (binding 570).
pub const SLAVE_MDP_PORT0_SNOC: Id = Id(97);
/// slv camera nrt snoc (binding 571).
pub const SLAVE_CAMNOC_SF_SNOC: Id = Id(98);
/// slv venus0 snoc (binding 572).
pub const SLAVE_VIDEO_P0_SNOC: Id = Id(99);
/// slv venus cpu snoc (binding 573).
pub const SLAVE_VIDEO_PROC_SNOC: Id = Id(100);
/// slv snoc rt (binding 574).
pub const SLAVE_SNOC_RT: Id = Id(101);
/// slv snoc nrt (binding 575).
pub const SLAVE_SNOC_NRT: Id = Id(102);
/// xs sys tcu cfg (binding 576).
pub const SLAVE_TCU: Id = Id(103);

/// RPM resources in node order.
pub const RESOURCES: [Resource; 19] = [
    Resource::new(*b"bmas", 3),
    Resource::new(*b"bmas", 170),
    Resource::new(*b"bmas", 171),
    Resource::new(*b"bmas", 23),
    Resource::new(*b"bmas", 111),
    Resource::new(*b"bmas", 112),
    Resource::new(*b"bmas", 21),
    Resource::new(*b"bmas", 166),
    Resource::new(*b"bmas", 41),
    Resource::new(*b"bmas", 35),
    Resource::new(*b"bmas", 59),
    Resource::new(*b"bslv", 0),
    Resource::new(*b"bslv", 2),
    Resource::new(*b"bslv", 25),
    Resource::new(*b"bslv", 26),
    Resource::new(*b"bslv", 24),
    Resource::new(*b"bslv", 30),
    Resource::new(*b"bslv", 142),
    Resource::new(*b"bslv", 143),
];
macro_rules! node {
    ($id:ident,$fabric:ident,$channels:expr,$width:expr,$remote:expr,$qos:expr,$links:expr) => {
        Node {
            id: $id,
            name: stringify!($id),
            fabric: Fabric::$fabric,
            channels: $channels,
            width: $width,
            remote: $remote,
            qos: $qos,
            links: &$links,
        }
    };
}
/// One node per binding. The last column lists directed links in routing order.
#[rustfmt::skip]
pub static NODES:[Node;104]=[
    node!(MASTER_AMPSS_M0, Bimc, 1, 16, None, Some(Bimc { port: 2, priority: 0, enable: true }), [SLAVE_EBI, BIMC_SNOC_SLV]),
    node!(MASTER_SNOC_BIMC_RT, Bimc, 1, 16, None, Some(Bimc { port: 4, priority: 0, enable: false }), [SLAVE_EBI]),
    node!(MASTER_SNOC_BIMC_NRT, Bimc, 1, 16, None, Some(Bimc { port: 5, priority: 0, enable: false }), [SLAVE_EBI]),
    node!(SNOC_BIMC_MAS, Bimc, 1, 16, Some(0), Some(Bimc { port: 9, priority: 0, enable: false }), [SLAVE_EBI]),
    node!(MASTER_GRAPHICS_3D, Bimc, 1, 32, None, Some(Bimc { port: 3, priority: 0, enable: true }), [SLAVE_EBI, BIMC_SNOC_SLV]),
    node!(MASTER_CDSP_PROC, Bimc, 1, 32, None, Some(Bimc { port: 8, priority: 0, enable: true }), [SLAVE_EBI, BIMC_SNOC_SLV]),
    node!(MASTER_TCU_0, Bimc, 1, 8, None, Some(Bimc { port: 6, priority: 6, enable: true }), [SLAVE_EBI, BIMC_SNOC_SLV]),
    node!(MASTER_QUP_CORE_0, Qup, 1, 4, Some(1), None, [SLAVE_QUP_CORE_0]),
    node!(MASTER_QUP_CORE_1, Qup, 1, 4, Some(2), None, [SLAVE_QUP_CORE_1]),
    node!(MASTER_CRYPTO_CORE0, System, 1, 8, Some(3), Some(Qnoc { port: 43, priority: 2, urgent: false }), [A2NOC_SNOC_SLV]),
    node!(SNOC_CNOC_MAS, Config, 1, 8, None, None, [SLAVE_BIMC_CFG, SLAVE_APPSS, SLAVE_CAMERA_NRT_THROTTLE_CFG, SLAVE_CAMERA_RT_THROTTLE_CFG, SLAVE_CAMERA_CFG, SLAVE_CLK_CTL, SLAVE_DSP_CFG, SLAVE_RBCPR_CX_CFG, SLAVE_RBCPR_MX_CFG, SLAVE_CRYPTO_0_CFG, SLAVE_DCC_CFG, SLAVE_DDR_PHY_CFG, SLAVE_DDR_SS_CFG, SLAVE_DISPLAY_CFG, SLAVE_DISPLAY_THROTTLE_CFG, SLAVE_EMMC_CFG, SLAVE_GRAPHICS_3D_CFG, SLAVE_HWKM, SLAVE_IMEM_CFG, SLAVE_IPA_CFG, SLAVE_LPASS, SLAVE_MAPSS, SLAVE_MESSAGE_RAM, SLAVE_PDM, SLAVE_PIMEM_CFG, SLAVE_PKA_CORE, SLAVE_PMIC_ARB, SLAVE_QDSS_CFG, SLAVE_QM_CFG, SLAVE_QM_MPU_CFG, SLAVE_QUP_0, SLAVE_QUP_1, SLAVE_RPM, SLAVE_SDCC_2, SLAVE_SECURITY, SLAVE_SNOC_CFG, SLAVE_TCSR, SLAVE_TLMM, SLAVE_UFS_MEM_CFG, SLAVE_USB3, SLAVE_VENUS_CFG, SLAVE_VENUS_THROTTLE_CFG, SLAVE_VSENSE_CTRL_CFG]),
    node!(MASTER_QDSS_DAP, Config, 1, 8, None, None, [SLAVE_BIMC_CFG, SLAVE_APPSS, SLAVE_CAMERA_NRT_THROTTLE_CFG, SLAVE_CAMERA_RT_THROTTLE_CFG, SLAVE_CAMERA_CFG, SLAVE_CLK_CTL, SLAVE_DSP_CFG, SLAVE_RBCPR_CX_CFG, SLAVE_RBCPR_MX_CFG, SLAVE_CRYPTO_0_CFG, SLAVE_DCC_CFG, SLAVE_DDR_PHY_CFG, SLAVE_DDR_SS_CFG, SLAVE_DISPLAY_CFG, SLAVE_DISPLAY_THROTTLE_CFG, SLAVE_EMMC_CFG, SLAVE_GRAPHICS_3D_CFG, SLAVE_HWKM, SLAVE_IMEM_CFG, SLAVE_IPA_CFG, SLAVE_LPASS, SLAVE_MAPSS, SLAVE_MESSAGE_RAM, SLAVE_PDM, SLAVE_PIMEM_CFG, SLAVE_PKA_CORE, SLAVE_PMIC_ARB, SLAVE_QDSS_CFG, SLAVE_QM_CFG, SLAVE_QM_MPU_CFG, SLAVE_QUP_0, SLAVE_QUP_1, SLAVE_RPM, SLAVE_SDCC_2, SLAVE_SECURITY, SLAVE_SNOC_CFG, SLAVE_TCSR, SLAVE_TLMM, SLAVE_UFS_MEM_CFG, SLAVE_USB3, SLAVE_VENUS_CFG, SLAVE_VENUS_THROTTLE_CFG, SLAVE_VSENSE_CTRL_CFG]),
    node!(MASTER_CAMNOC_SF, NonRealtime, 1, 32, None, None, [SLAVE_CAMNOC_SF_SNOC]),
    node!(MASTER_CAMNOC_HF, Realtime, 1, 32, None, None, [SLAVE_CAMNOC_HF_SNOC]),
    node!(MASTER_MDP_PORT0, Realtime, 1, 32, None, None, [SLAVE_MDP_PORT0_SNOC]),
    node!(MASTER_VIDEO_P0, NonRealtime, 1, 16, None, None, [SLAVE_VIDEO_P0_SNOC]),
    node!(MASTER_VIDEO_PROC, NonRealtime, 1, 8, None, None, [SLAVE_VIDEO_PROC_SNOC]),
    node!(MASTER_SNOC_CFG, System, 1, 4, None, None, [SLAVE_SERVICE_SNOC]),
    node!(MASTER_TIC, System, 1, 4, None, None, [SLAVE_APPSS, SNOC_CNOC_SLV, SLAVE_OCIMEM, SLAVE_PIMEM, SNOC_BIMC_SLV, SLAVE_QDSS_STM, SLAVE_TCU]),
    node!(A1NOC_SNOC_MAS, System, 1, 8, Some(4), None, [SLAVE_APPSS, SNOC_CNOC_SLV, SLAVE_OCIMEM, SLAVE_PIMEM, SNOC_BIMC_SLV, SLAVE_QDSS_STM]),
    node!(A2NOC_SNOC_MAS, System, 1, 16, Some(5), None, [SLAVE_APPSS, SNOC_CNOC_SLV, SLAVE_OCIMEM, SLAVE_PIMEM, SNOC_BIMC_SLV, SLAVE_QDSS_STM, SLAVE_TCU]),
    node!(BIMC_SNOC_MAS, System, 1, 8, Some(6), Some(Qnoc { port: 29, priority: 2, urgent: false }), [SLAVE_APPSS, SNOC_CNOC_SLV, SLAVE_OCIMEM, SLAVE_PIMEM, SLAVE_QDSS_STM, SLAVE_TCU]),
    node!(MASTER_PIMEM, System, 1, 8, None, Some(Qnoc { port: 41, priority: 2, urgent: false }), [SLAVE_OCIMEM, SNOC_BIMC_SLV]),
    node!(MASTER_QUP_0, System, 1, 4, Some(7), Some(Qnoc { port: 21, priority: 2, urgent: false }), [A1NOC_SNOC_SLV]),
    node!(MASTER_QUP_1, System, 1, 4, Some(8), Some(Qnoc { port: 22, priority: 2, urgent: false }), [A1NOC_SNOC_SLV]),
    node!(MASTER_EMMC, System, 1, 8, None, Some(Qnoc { port: 38, priority: 2, urgent: false }), [A1NOC_SNOC_SLV]),
    node!(MASTER_SDCC_2, System, 1, 8, Some(9), Some(Qnoc { port: 44, priority: 2, urgent: false }), [A1NOC_SNOC_SLV]),
    node!(MASTER_UFS_MEM, System, 1, 8, None, Some(Qnoc { port: 46, priority: 2, urgent: false }), [A1NOC_SNOC_SLV]),
    node!(MASTER_QDSS_BAM, System, 1, 4, None, Some(Qnoc { port: 23, priority: 2, urgent: false }), [A2NOC_SNOC_SLV]),
    node!(MASTER_IPA, System, 1, 8, Some(10), Some(Qnoc { port: 24, priority: 2, urgent: false }), [A2NOC_SNOC_SLV]),
    node!(MASTER_QDSS_ETR, System, 1, 8, None, Some(Qnoc { port: 33, priority: 2, urgent: false }), [A2NOC_SNOC_SLV]),
    node!(MASTER_USB3_0, System, 1, 8, None, Some(Qnoc { port: 45, priority: 2, urgent: false }), [A1NOC_SNOC_SLV]),
    node!(MASTER_CAMNOC_SF_SNOC, System, 1, 256, None, Some(Qnoc { port: 25, priority: 3, urgent: false }), [SLAVE_SNOC_NRT]),
    node!(MASTER_CAMNOC_HF_SNOC, System, 1, 256, None, Some(Qnoc { port: 31, priority: 0, urgent: true }), [SLAVE_SNOC_RT]),
    node!(MASTER_MDP_PORT0_SNOC, System, 1, 256, None, Some(Qnoc { port: 26, priority: 0, urgent: true }), [SLAVE_SNOC_RT]),
    node!(MASTER_VIDEO_P0_SNOC, System, 1, 256, None, Some(Qnoc { port: 30, priority: 0, urgent: true }), [SLAVE_SNOC_NRT]),
    node!(MASTER_VIDEO_PROC_SNOC, System, 1, 256, None, Some(Qnoc { port: 34, priority: 4, urgent: false }), [SLAVE_SNOC_NRT]),
    node!(MASTER_SNOC_RT, Realtime, 1, 256, None, None, [SLAVE_SNOC_BIMC_RT]),
    node!(MASTER_SNOC_NRT, NonRealtime, 1, 256, None, None, [SLAVE_SNOC_BIMC_NRT]),
    node!(SLAVE_EBI, Bimc, 2, 4, Some(11), None, []),
    node!(BIMC_SNOC_SLV, Bimc, 1, 16, Some(12), None, [BIMC_SNOC_MAS]),
    node!(SLAVE_PKA_CORE, Config, 1, 4, None, None, []),
    node!(SLAVE_QUP_CORE_0, Qup, 1, 4, None, None, []),
    node!(SLAVE_QUP_CORE_1, Qup, 1, 4, None, None, []),
    node!(SLAVE_BIMC_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_APPSS, System, 1, 8, None, None, []),
    node!(SLAVE_CAMERA_NRT_THROTTLE_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_CAMERA_RT_THROTTLE_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_CAMERA_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_CLK_CTL, Config, 1, 4, None, None, []),
    node!(SLAVE_DSP_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_RBCPR_CX_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_RBCPR_MX_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_CRYPTO_0_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_DCC_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_DDR_PHY_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_DDR_SS_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_DISPLAY_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_DISPLAY_THROTTLE_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_EMMC_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_GRAPHICS_3D_CFG, Config, 1, 8, None, None, []),
    node!(SLAVE_HWKM, Config, 1, 4, None, None, []),
    node!(SLAVE_IMEM_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_IPA_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_LPASS, Config, 1, 4, None, None, []),
    node!(SLAVE_MAPSS, Config, 1, 4, None, None, []),
    node!(SLAVE_MESSAGE_RAM, Config, 1, 4, None, None, []),
    node!(SLAVE_PDM, Config, 1, 4, None, None, []),
    node!(SLAVE_PIMEM_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_PMIC_ARB, Config, 1, 4, None, None, []),
    node!(SLAVE_QDSS_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_QM_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_QM_MPU_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_QUP_0, Config, 1, 4, None, None, []),
    node!(SLAVE_QUP_1, Config, 1, 4, None, None, []),
    node!(SLAVE_RPM, Config, 1, 4, None, None, []),
    node!(SLAVE_SDCC_2, Config, 1, 4, None, None, []),
    node!(SLAVE_SECURITY, Config, 1, 4, None, None, []),
    node!(SLAVE_SNOC_CFG, Config, 1, 4, None, None, [MASTER_SNOC_CFG]),
    node!(SLAVE_TCSR, Config, 1, 4, None, None, []),
    node!(SLAVE_TLMM, Config, 1, 4, None, None, []),
    node!(SLAVE_UFS_MEM_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_USB3, Config, 1, 4, None, None, []),
    node!(SLAVE_VENUS_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_VENUS_THROTTLE_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_VSENSE_CTRL_CFG, Config, 1, 4, None, None, []),
    node!(SLAVE_SNOC_BIMC_NRT, NonRealtime, 1, 32, None, None, [MASTER_SNOC_BIMC_NRT]),
    node!(SLAVE_SNOC_BIMC_RT, Realtime, 1, 32, None, None, [MASTER_SNOC_BIMC_RT]),
    node!(SNOC_CNOC_SLV, System, 1, 8, Some(13), None, [SNOC_CNOC_MAS]),
    node!(SLAVE_OCIMEM, System, 1, 8, Some(14), None, []),
    node!(SLAVE_PIMEM, System, 1, 8, None, None, []),
    node!(SNOC_BIMC_SLV, System, 1, 16, Some(15), None, [SNOC_BIMC_MAS]),
    node!(SLAVE_SERVICE_SNOC, System, 1, 4, None, None, []),
    node!(SLAVE_QDSS_STM, System, 1, 4, Some(16), None, []),
    node!(A1NOC_SNOC_SLV, System, 1, 8, Some(17), None, [A1NOC_SNOC_MAS]),
    node!(A2NOC_SNOC_SLV, System, 1, 16, Some(18), None, [A2NOC_SNOC_MAS]),
    node!(SLAVE_CAMNOC_HF_SNOC, Realtime, 1, 32, None, None, [MASTER_CAMNOC_HF_SNOC]),
    node!(SLAVE_MDP_PORT0_SNOC, Realtime, 1, 32, None, None, [MASTER_MDP_PORT0_SNOC]),
    node!(SLAVE_CAMNOC_SF_SNOC, NonRealtime, 1, 32, None, None, [MASTER_CAMNOC_SF_SNOC]),
    node!(SLAVE_VIDEO_P0_SNOC, NonRealtime, 1, 16, None, None, [MASTER_VIDEO_P0_SNOC]),
    node!(SLAVE_VIDEO_PROC_SNOC, NonRealtime, 1, 8, None, None, [MASTER_VIDEO_PROC_SNOC]),
    node!(SLAVE_SNOC_RT, System, 1, 256, None, None, [MASTER_SNOC_RT]),
    node!(SLAVE_SNOC_NRT, System, 1, 256, None, None, [MASTER_SNOC_NRT]),
    node!(SLAVE_TCU, System, 1, 8, None, None, []),
];
