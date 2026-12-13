/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (c) 2019 MediaTek Inc.
 * Exact transitive register definitions from the committed MT6357 BSP header.
 */
#ifndef F21_MT6357_REGULATOR_REGISTERS_H
#define F21_MT6357_REGULATOR_REGISTERS_H

#define MT6357_TOP2_ELR0                     0x15a
#define MT6357_BUCK_VPROC_CON0               0x1488
#define MT6357_BUCK_VPROC_DBG0               0x14a2
#define MT6357_BUCK_VPROC_DBG1               0x14a4
#define MT6357_BUCK_VPROC_ELR0               0x14aa
#define MT6357_BUCK_VCORE_CON0               0x1508
#define MT6357_BUCK_VCORE_DBG0               0x1522
#define MT6357_BUCK_VCORE_DBG1               0x1524
#define MT6357_BUCK_VCORE_ELR0               0x152a
#define MT6357_BUCK_VMODEM_CON0              0x1588
#define MT6357_BUCK_VMODEM_DBG0              0x15a2
#define MT6357_BUCK_VMODEM_DBG1              0x15a4
#define MT6357_BUCK_VMODEM_ELR0              0x15aa
#define MT6357_BUCK_VS1_CON0                 0x1608
#define MT6357_BUCK_VS1_DBG0                 0x1622
#define MT6357_BUCK_VS1_DBG1                 0x1624
#define MT6357_BUCK_VS1_ELR0                 0x1632
#define MT6357_BUCK_VPA_CON0                 0x1688
#define MT6357_BUCK_VPA_CON1                 0x168a
#define MT6357_BUCK_VPA_DBG0                 0x1692
#define MT6357_BUCK_VPA_DBG1                 0x1694
#define MT6357_VCORE_VPROC_ANA_CON0          0x170e
#define MT6357_VMODEM_ANA_CON0               0x1726
#define MT6357_VS1_ANA_CON2                  0x1736
#define MT6357_VPA_ANA_CON0                  0x173e
#define MT6357_LDO_VXO22_CON0                0x1908
#define MT6357_LDO_VXO22_CON1                0x1916
#define MT6357_LDO_VAUX18_CON0               0x191c
#define MT6357_LDO_VAUX18_CON1               0x192a
#define MT6357_LDO_VAUD28_CON0               0x1930
#define MT6357_LDO_VAUD28_CON1               0x193e
#define MT6357_LDO_VIO28_CON0                0x1944
#define MT6357_LDO_VIO28_CON1                0x1952
#define MT6357_LDO_VIO18_CON0                0x1958
#define MT6357_LDO_VIO18_CON1                0x1966
#define MT6357_LDO_VDRAM_CON0                0x196c
#define MT6357_LDO_VDRAM_CON1                0x197a
#define MT6357_LDO_VEMC_CON0                 0x1988
#define MT6357_LDO_VEMC_CON1                 0x1996
#define MT6357_LDO_VUSB33_CON0_0             0x199c
#define MT6357_LDO_VUSB33_CON1               0x19ac
#define MT6357_LDO_VSRAM_PROC_CON0           0x19b2
#define MT6357_LDO_VSRAM_PROC_DBG0           0x19cc
#define MT6357_LDO_VSRAM_PROC_DBG1           0x19ce
#define MT6357_LDO_VSRAM_OTHERS_CON0         0x19d0
#define MT6357_LDO_VSRAM_OTHERS_DBG0         0x19ea
#define MT6357_LDO_VSRAM_OTHERS_DBG1         0x19ec
#define MT6357_LDO_VSRAM_CON0                0x19fa
#define MT6357_LDO_VSRAM_CON1                0x19fc
#define MT6357_LDO_VFE28_CON0                0x1a08
#define MT6357_LDO_VFE28_CON1                0x1a16
#define MT6357_LDO_VRF18_CON0                0x1a1c
#define MT6357_LDO_VRF18_CON1                0x1a2a
#define MT6357_LDO_VRF12_CON0                0x1a30
#define MT6357_LDO_VRF12_CON1                0x1a3e
#define MT6357_LDO_VEFUSE_CON0               0x1a44
#define MT6357_LDO_VEFUSE_CON1               0x1a52
#define MT6357_LDO_VCN18_CON0                0x1a58
#define MT6357_LDO_VCN18_CON1                0x1a66
#define MT6357_LDO_VCAMA_CON0                0x1a6c
#define MT6357_LDO_VCAMA_CON1                0x1a7a
#define MT6357_LDO_VCAMD_CON0                0x1a88
#define MT6357_LDO_VCAMD_CON1                0x1a96
#define MT6357_LDO_VCAMIO_CON0               0x1a9c
#define MT6357_LDO_VCAMIO_CON1               0x1aaa
#define MT6357_LDO_VMC_CON0                  0x1ab0
#define MT6357_LDO_VMC_CON1                  0x1abe
#define MT6357_LDO_VMCH_CON0                 0x1ac4
#define MT6357_LDO_VMCH_CON1                 0x1ad2
#define MT6357_LDO_VSIM1_CON0                0x1ad8
#define MT6357_LDO_VSIM1_CON1                0x1ae6
#define MT6357_LDO_VSIM2_CON0                0x1aec
#define MT6357_LDO_VSIM2_CON1                0x1afa
#define MT6357_LDO_VIBR_CON0                 0x1b08
#define MT6357_LDO_VIBR_CON1                 0x1b16
#define MT6357_LDO_VCN33_CON0_0              0x1b1c
#define MT6357_LDO_VCN33_CON0_1              0x1b2a
#define MT6357_LDO_VCN33_CON1                0x1b2c
#define MT6357_LDO_VLDO28_CON0_0             0x1b32
#define MT6357_LDO_VLDO28_CON1               0x1b42
#define MT6357_LDO_VCN28_CON0                0x1b88
#define MT6357_LDO_VCN28_CON1                0x1b96
#define MT6357_VXO22_ANA_CON0                0x1c18
#define MT6357_VCN33_ANA_CON0                0x1c1c
#define MT6357_VEMC_ANA_CON0                 0x1c20
#define MT6357_VLDO28_ANA_CON0               0x1c24
#define MT6357_VIBR_ANA_CON0                 0x1c2c
#define MT6357_VSIM1_ANA_CON0                0x1c30
#define MT6357_VSIM2_ANA_CON0                0x1c34
#define MT6357_VMCH_ANA_CON0                 0x1c38
#define MT6357_VMC_ANA_CON0                  0x1c3c
#define MT6357_VUSB33_ANA_CON0               0x1c88
#define MT6357_VCAMA_ANA_CON0                0x1c8c
#define MT6357_VEFUSE_ANA_CON0               0x1c90
#define MT6357_VCAMD_ANA_CON0                0x1c94
#define MT6357_VDRAM_ELR_2                   0x1cac
#define MT6357_RG_TOP2_RSV0_ADDR                             \
	MT6357_TOP2_ELR0
#define MT6357_RG_BUCK_VPROC_EN_ADDR                         \
	MT6357_BUCK_VPROC_CON0
#define MT6357_DA_VPROC_VOSEL_ADDR                           \
	MT6357_BUCK_VPROC_DBG0
#define MT6357_DA_VPROC_VOSEL_MASK                           0x7F
#define MT6357_DA_VPROC_VOSEL_SHIFT                          0
#define MT6357_DA_VPROC_EN_ADDR                              \
	MT6357_BUCK_VPROC_DBG1
#define MT6357_RG_BUCK_VPROC_VOSEL_ADDR                      \
	MT6357_BUCK_VPROC_ELR0
#define MT6357_RG_BUCK_VPROC_VOSEL_MASK                      0x7F
#define MT6357_RG_BUCK_VPROC_VOSEL_SHIFT                     0
#define MT6357_RG_BUCK_VCORE_EN_ADDR                         \
	MT6357_BUCK_VCORE_CON0
#define MT6357_DA_VCORE_VOSEL_ADDR                           \
	MT6357_BUCK_VCORE_DBG0
#define MT6357_DA_VCORE_VOSEL_MASK                           0x7F
#define MT6357_DA_VCORE_VOSEL_SHIFT                          0
#define MT6357_DA_VCORE_EN_ADDR                              \
	MT6357_BUCK_VCORE_DBG1
#define MT6357_RG_BUCK_VCORE_VOSEL_ADDR                      \
	MT6357_BUCK_VCORE_ELR0
#define MT6357_RG_BUCK_VCORE_VOSEL_MASK                      0x7F
#define MT6357_RG_BUCK_VCORE_VOSEL_SHIFT                     0
#define MT6357_RG_BUCK_VMODEM_EN_ADDR                        \
	MT6357_BUCK_VMODEM_CON0
#define MT6357_DA_VMODEM_VOSEL_ADDR                          \
	MT6357_BUCK_VMODEM_DBG0
#define MT6357_DA_VMODEM_VOSEL_MASK                          0x7F
#define MT6357_DA_VMODEM_VOSEL_SHIFT                         0
#define MT6357_DA_VMODEM_EN_ADDR                             \
	MT6357_BUCK_VMODEM_DBG1
#define MT6357_RG_BUCK_VMODEM_VOSEL_ADDR                     \
	MT6357_BUCK_VMODEM_ELR0
#define MT6357_RG_BUCK_VMODEM_VOSEL_MASK                     0x7F
#define MT6357_RG_BUCK_VMODEM_VOSEL_SHIFT                    0
#define MT6357_RG_BUCK_VS1_EN_ADDR                           \
	MT6357_BUCK_VS1_CON0
#define MT6357_DA_VS1_VOSEL_ADDR                             \
	MT6357_BUCK_VS1_DBG0
#define MT6357_DA_VS1_VOSEL_MASK                             0x7F
#define MT6357_DA_VS1_VOSEL_SHIFT                            0
#define MT6357_DA_VS1_EN_ADDR                                \
	MT6357_BUCK_VS1_DBG1
#define MT6357_RG_BUCK_VS1_VOSEL_ADDR                        \
	MT6357_BUCK_VS1_ELR0
#define MT6357_RG_BUCK_VS1_VOSEL_MASK                        0x7F
#define MT6357_RG_BUCK_VS1_VOSEL_SHIFT                       0
#define MT6357_RG_BUCK_VPA_EN_ADDR                           \
	MT6357_BUCK_VPA_CON0
#define MT6357_RG_BUCK_VPA_VOSEL_ADDR                        \
	MT6357_BUCK_VPA_CON1
#define MT6357_RG_BUCK_VPA_VOSEL_MASK                        0x3F
#define MT6357_RG_BUCK_VPA_VOSEL_SHIFT                       0
#define MT6357_DA_VPA_VOSEL_ADDR                             \
	MT6357_BUCK_VPA_DBG0
#define MT6357_DA_VPA_VOSEL_MASK                             0x3F
#define MT6357_DA_VPA_VOSEL_SHIFT                            0
#define MT6357_DA_VPA_EN_ADDR                                \
	MT6357_BUCK_VPA_DBG1
#define MT6357_RG_VCORE_FPWM_ADDR                            \
	MT6357_VCORE_VPROC_ANA_CON0
#define MT6357_RG_VCORE_FPWM_SHIFT                           1
#define MT6357_RG_VPROC_FPWM_ADDR                            \
	MT6357_VCORE_VPROC_ANA_CON0
#define MT6357_RG_VPROC_FPWM_SHIFT                           2
#define MT6357_RG_VMODEM_FPWM_ADDR                           \
	MT6357_VMODEM_ANA_CON0
#define MT6357_RG_VMODEM_FPWM_SHIFT                          8
#define MT6357_RG_VS1_MODESET_ADDR                           \
	MT6357_VS1_ANA_CON2
#define MT6357_RG_VS1_MODESET_SHIFT                          8
#define MT6357_RG_VPA_MODESET_ADDR                           \
	MT6357_VPA_ANA_CON0
#define MT6357_RG_VPA_MODESET_SHIFT                          3
#define MT6357_RG_LDO_VXO22_EN_ADDR                          \
	MT6357_LDO_VXO22_CON0
#define MT6357_RG_LDO_VXO22_EN_SHIFT                         0
#define MT6357_DA_VXO22_EN_ADDR                              \
	MT6357_LDO_VXO22_CON1
#define MT6357_RG_LDO_VAUX18_EN_ADDR                         \
	MT6357_LDO_VAUX18_CON0
#define MT6357_DA_VAUX18_EN_ADDR                             \
	MT6357_LDO_VAUX18_CON1
#define MT6357_RG_LDO_VAUD28_EN_ADDR                         \
	MT6357_LDO_VAUD28_CON0
#define MT6357_DA_VAUD28_EN_ADDR                             \
	MT6357_LDO_VAUD28_CON1
#define MT6357_RG_LDO_VIO28_EN_ADDR                          \
	MT6357_LDO_VIO28_CON0
#define MT6357_DA_VIO28_EN_ADDR                              \
	MT6357_LDO_VIO28_CON1
#define MT6357_RG_LDO_VIO18_EN_ADDR                          \
	MT6357_LDO_VIO18_CON0
#define MT6357_DA_VIO18_EN_ADDR                              \
	MT6357_LDO_VIO18_CON1
#define MT6357_RG_LDO_VDRAM_EN_ADDR                          \
	MT6357_LDO_VDRAM_CON0
#define MT6357_RG_LDO_VDRAM_EN_SHIFT                         0
#define MT6357_DA_VDRAM_EN_ADDR                              \
	MT6357_LDO_VDRAM_CON1
#define MT6357_RG_LDO_VEMC_EN_ADDR                           \
	MT6357_LDO_VEMC_CON0
#define MT6357_RG_LDO_VEMC_EN_SHIFT                          0
#define MT6357_DA_VEMC_EN_ADDR                               \
	MT6357_LDO_VEMC_CON1
#define MT6357_RG_LDO_VUSB33_EN_0_ADDR                       \
	MT6357_LDO_VUSB33_CON0_0
#define MT6357_RG_LDO_VUSB33_EN_0_SHIFT                      0
#define MT6357_DA_VUSB33_EN_ADDR                             \
	MT6357_LDO_VUSB33_CON1
#define MT6357_RG_LDO_VSRAM_PROC_EN_ADDR                     \
	MT6357_LDO_VSRAM_PROC_CON0
#define MT6357_DA_VSRAM_PROC_VOSEL_ADDR                      \
	MT6357_LDO_VSRAM_PROC_DBG0
#define MT6357_DA_VSRAM_PROC_VOSEL_MASK                      0x7F
#define MT6357_DA_VSRAM_PROC_VOSEL_SHIFT                     8
#define MT6357_DA_VSRAM_PROC_EN_ADDR                         \
	MT6357_LDO_VSRAM_PROC_DBG1
#define MT6357_RG_LDO_VSRAM_OTHERS_EN_ADDR                   \
	MT6357_LDO_VSRAM_OTHERS_CON0
#define MT6357_DA_VSRAM_OTHERS_VOSEL_ADDR                    \
	MT6357_LDO_VSRAM_OTHERS_DBG0
#define MT6357_DA_VSRAM_OTHERS_VOSEL_MASK                    0x7F
#define MT6357_DA_VSRAM_OTHERS_VOSEL_SHIFT                   8
#define MT6357_DA_VSRAM_OTHERS_EN_ADDR                       \
	MT6357_LDO_VSRAM_OTHERS_DBG1
#define MT6357_RG_LDO_VSRAM_PROC_VOSEL_ADDR                  \
	MT6357_LDO_VSRAM_CON0
#define MT6357_RG_LDO_VSRAM_PROC_VOSEL_MASK                  0x7F
#define MT6357_RG_LDO_VSRAM_PROC_VOSEL_SHIFT                 0
#define MT6357_RG_LDO_VSRAM_OTHERS_VOSEL_ADDR                \
	MT6357_LDO_VSRAM_CON1
#define MT6357_RG_LDO_VSRAM_OTHERS_VOSEL_MASK                0x7F
#define MT6357_RG_LDO_VSRAM_OTHERS_VOSEL_SHIFT               0
#define MT6357_RG_LDO_VFE28_EN_ADDR                          \
	MT6357_LDO_VFE28_CON0
#define MT6357_DA_VFE28_EN_ADDR                              \
	MT6357_LDO_VFE28_CON1
#define MT6357_RG_LDO_VRF18_EN_ADDR                          \
	MT6357_LDO_VRF18_CON0
#define MT6357_DA_VRF18_EN_ADDR                              \
	MT6357_LDO_VRF18_CON1
#define MT6357_RG_LDO_VRF12_EN_ADDR                          \
	MT6357_LDO_VRF12_CON0
#define MT6357_DA_VRF12_EN_ADDR                              \
	MT6357_LDO_VRF12_CON1
#define MT6357_RG_LDO_VEFUSE_EN_ADDR                         \
	MT6357_LDO_VEFUSE_CON0
#define MT6357_RG_LDO_VEFUSE_EN_SHIFT                        0
#define MT6357_DA_VEFUSE_EN_ADDR                             \
	MT6357_LDO_VEFUSE_CON1
#define MT6357_RG_LDO_VCN18_EN_ADDR                          \
	MT6357_LDO_VCN18_CON0
#define MT6357_DA_VCN18_EN_ADDR                              \
	MT6357_LDO_VCN18_CON1
#define MT6357_RG_LDO_VCAMA_EN_ADDR                          \
	MT6357_LDO_VCAMA_CON0
#define MT6357_RG_LDO_VCAMA_EN_SHIFT                         0
#define MT6357_DA_VCAMA_EN_ADDR                              \
	MT6357_LDO_VCAMA_CON1
#define MT6357_RG_LDO_VCAMD_EN_ADDR                          \
	MT6357_LDO_VCAMD_CON0
#define MT6357_RG_LDO_VCAMD_EN_SHIFT                         0
#define MT6357_DA_VCAMD_EN_ADDR                              \
	MT6357_LDO_VCAMD_CON1
#define MT6357_RG_LDO_VCAMIO_EN_ADDR                         \
	MT6357_LDO_VCAMIO_CON0
#define MT6357_DA_VCAMIO_EN_ADDR                             \
	MT6357_LDO_VCAMIO_CON1
#define MT6357_RG_LDO_VMC_EN_ADDR                            \
	MT6357_LDO_VMC_CON0
#define MT6357_DA_VMC_EN_ADDR                                \
	MT6357_LDO_VMC_CON1
#define MT6357_RG_LDO_VMCH_EN_ADDR                           \
	MT6357_LDO_VMCH_CON0
#define MT6357_RG_LDO_VMCH_EN_SHIFT                          0
#define MT6357_DA_VMCH_EN_ADDR                               \
	MT6357_LDO_VMCH_CON1
#define MT6357_RG_LDO_VSIM1_EN_ADDR                          \
	MT6357_LDO_VSIM1_CON0
#define MT6357_RG_LDO_VSIM1_EN_SHIFT                         0
#define MT6357_DA_VSIM1_EN_ADDR                              \
	MT6357_LDO_VSIM1_CON1
#define MT6357_RG_LDO_VSIM2_EN_ADDR                          \
	MT6357_LDO_VSIM2_CON0
#define MT6357_RG_LDO_VSIM2_EN_SHIFT                         0
#define MT6357_DA_VSIM2_EN_ADDR                              \
	MT6357_LDO_VSIM2_CON1
#define MT6357_RG_LDO_VIBR_EN_ADDR                           \
	MT6357_LDO_VIBR_CON0
#define MT6357_RG_LDO_VIBR_EN_SHIFT                          0
#define MT6357_DA_VIBR_EN_ADDR                               \
	MT6357_LDO_VIBR_CON1
#define MT6357_RG_LDO_VCN33_EN_0_ADDR                        \
	MT6357_LDO_VCN33_CON0_0
#define MT6357_RG_LDO_VCN33_EN_0_SHIFT                       0
#define MT6357_RG_LDO_VCN33_EN_1_ADDR                        \
	MT6357_LDO_VCN33_CON0_1
#define MT6357_RG_LDO_VCN33_EN_1_SHIFT                       0
#define MT6357_DA_VCN33_EN_ADDR                              \
	MT6357_LDO_VCN33_CON1
#define MT6357_RG_LDO_VLDO28_EN_0_ADDR                       \
	MT6357_LDO_VLDO28_CON0_0
#define MT6357_RG_LDO_VLDO28_EN_1_SHIFT                      0
#define MT6357_DA_VLDO28_EN_ADDR                             \
	MT6357_LDO_VLDO28_CON1
#define MT6357_RG_LDO_VCN28_EN_ADDR                          \
	MT6357_LDO_VCN28_CON0
#define MT6357_DA_VCN28_EN_ADDR                              \
	MT6357_LDO_VCN28_CON1
#define MT6357_RG_VXO22_VOSEL_ADDR                           \
	MT6357_VXO22_ANA_CON0
#define MT6357_RG_VXO22_VOSEL_MASK                           0x3
#define MT6357_RG_VXO22_VOSEL_SHIFT                          8
#define MT6357_RG_VCN33_VOSEL_ADDR                           \
	MT6357_VCN33_ANA_CON0
#define MT6357_RG_VCN33_VOSEL_MASK                           0x3
#define MT6357_RG_VCN33_VOSEL_SHIFT                          8
#define MT6357_RG_VEMC_VOSEL_ADDR                            \
	MT6357_VEMC_ANA_CON0
#define MT6357_RG_VEMC_VOSEL_MASK                            0x7
#define MT6357_RG_VEMC_VOSEL_SHIFT                           8
#define MT6357_RG_VLDO28_VOSEL_ADDR                          \
	MT6357_VLDO28_ANA_CON0
#define MT6357_RG_VLDO28_VOSEL_MASK                          0x3
#define MT6357_RG_VLDO28_VOSEL_SHIFT                         8
#define MT6357_RG_VIBR_VOSEL_ADDR                            \
	MT6357_VIBR_ANA_CON0
#define MT6357_RG_VIBR_VOSEL_MASK                            0xF
#define MT6357_RG_VIBR_VOSEL_SHIFT                           8
#define MT6357_RG_VSIM1_VOSEL_ADDR                           \
	MT6357_VSIM1_ANA_CON0
#define MT6357_RG_VSIM1_VOSEL_MASK                           0xF
#define MT6357_RG_VSIM1_VOSEL_SHIFT                          8
#define MT6357_RG_VSIM2_VOSEL_ADDR                           \
	MT6357_VSIM2_ANA_CON0
#define MT6357_RG_VSIM2_VOSEL_MASK                           0xF
#define MT6357_RG_VSIM2_VOSEL_SHIFT                          8
#define MT6357_RG_VMCH_VOSEL_ADDR                            \
	MT6357_VMCH_ANA_CON0
#define MT6357_RG_VMCH_VOSEL_MASK                            0x7
#define MT6357_RG_VMCH_VOSEL_SHIFT                           8
#define MT6357_RG_VMC_VOSEL_ADDR                             \
	MT6357_VMC_ANA_CON0
#define MT6357_RG_VUSB33_VOSEL_ADDR                          \
	MT6357_VUSB33_ANA_CON0
#define MT6357_RG_VUSB33_VOSEL_MASK                          0x7
#define MT6357_RG_VUSB33_VOSEL_SHIFT                         8
#define MT6357_RG_VCAMA_VOSEL_ADDR                           \
	MT6357_VCAMA_ANA_CON0
#define MT6357_RG_VCAMA_VOSEL_MASK                           0xF
#define MT6357_RG_VCAMA_VOSEL_SHIFT                          8
#define MT6357_RG_VEFUSE_VOSEL_ADDR                          \
	MT6357_VEFUSE_ANA_CON0
#define MT6357_RG_VEFUSE_VOSEL_MASK                          0xF
#define MT6357_RG_VEFUSE_VOSEL_SHIFT                         8
#define MT6357_RG_VCAMD_VOSEL_ADDR                           \
	MT6357_VCAMD_ANA_CON0
#define MT6357_RG_VCAMD_VOSEL_MASK                           0xF
#define MT6357_RG_VCAMD_VOSEL_SHIFT                          8
#define MT6357_RG_VDRAM_VOSEL_ADDR                           \
	MT6357_VDRAM_ELR_2
#define MT6357_RG_VDRAM_VOSEL_MASK                           0x3
#define MT6357_RG_VDRAM_VOSEL_SHIFT                          8

#endif
