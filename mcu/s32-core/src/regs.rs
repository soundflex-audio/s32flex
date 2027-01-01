//! S32 FPGA-MCU SPI register map (mirrored in fpga/rtl/regs.vh).

pub const REG_ID_MAGIC: u32 = 0x5333_3202;
pub const REG_CAP_TRI_V1: u32 = 0x5452_4901; // "TRI\x01"

pub const REG_ID: u16 = 0x0000;
pub const REG_CTRL: u16 = 0x0001;
pub const REG_MAC_HI: u16 = 0x0002;
pub const REG_MAC_LO: u16 = 0x0003;
pub const REG_NCO_STEP: u16 = 0x0004;
pub const REG_TICK_LO: u16 = 0x0005;
pub const REG_TICK_HI: u16 = 0x0006;
pub const REG_ST_NOW: u16 = 0x0007;
pub const REG_ST_LOAD_TLO: u16 = 0x0008;
pub const REG_ST_LOAD_THI: u16 = 0x0009;
pub const REG_ST_LOAD_VAL: u16 = 0x000A;
pub const REG_BEACON_TRANS: u16 = 0x000B;
pub const REG_BEACON_VAL: u16 = 0x000C;
pub const REG_SHADOW_TOKEN: u16 = 0x000D;
pub const REG_ACT_ST: u16 = 0x000E;
pub const REG_ACT_CTRL: u16 = 0x000F;
pub const REG_GAIN_TARGET: u16 = 0x0010;
pub const REG_GAIN_COMMIT: u16 = 0x0011;
pub const REG_METER_CTRL: u16 = 0x0012;
pub const REG_PHY_MDIO: u16 = 0x0013;
pub const REG_RX_CTRL: u16 = 0x0014;
pub const REG_RX_TS_LO: u16 = 0x0015;
pub const REG_RX_TS_HI: u16 = 0x0016;
pub const REG_TX_CTRL: u16 = 0x0017;
pub const REG_RX_FILL: u16 = 0x0018;
pub const REG_ACTIVE_TOKEN: u16 = 0x0019;

pub const REG_CNT_BAD_A: u16 = 0x001A;
pub const REG_CNT_BAD_B: u16 = 0x001B;
pub const REG_CNT_DROP_A: u16 = 0x001C;
pub const REG_CNT_DROP_B: u16 = 0x001D;
pub const REG_CNT_RX_REJ: u16 = 0x001E;
pub const REG_CNT_RX_ACC: u16 = 0x001F;
pub const REG_CNT_TX_LOST_A: u16 = 0x0020;
pub const REG_CNT_TX_LOST_B: u16 = 0x0021;
pub const REG_CNT_CTRL_DROP: u16 = 0x0022;
pub const REG_CNT_MISSES: u16 = 0x0023;
pub const REG_SG_WINDOW: u16 = 0x0024;
pub const REG_SG_TOKEN_REJ: u16 = 0x0025;

// Tri-protocol, Smart Dual-Port, AES50 and AES67 registers (0x0040..0x0063)
pub const REG_TRI_CTRL: u16 = 0x0040;
pub const REG_TX_TS_LO: u16 = 0x0041;
pub const REG_TX_TS_HI: u16 = 0x0042;
pub const REG_SMART_STAT: u16 = 0x0043;
pub const REG_SMART_CLR: u16 = 0x0044;
pub const REG_AES50_FEC_CNT: u16 = 0x0045;
pub const REG_AES50_ERR_CNT: u16 = 0x0046;
pub const REG_AES50_AUX_TX: u16 = 0x0047;
pub const REG_AES50_AUX_RX: u16 = 0x0048;
pub const REG_SW_BCAST_DROP: u16 = 0x0049;
pub const REG_CAP_ID: u16 = 0x004A;
pub const REG_SMART_BCAST: u16 = 0x004B;
pub const REG_GAIN_EXEC: u16 = 0x004C;
pub const REG_AES67_TX_SH: u16 = 0x004D;
pub const REG_PORT_ACT: u16 = 0x004E;

pub const REG_AES67_SRC_IP: u16 = 0x0050;
pub const REG_AES67_TX_CFG: u16 = 0x0051;
pub const REG_AES67_TX_MCAST: u16 = 0x0052;
pub const REG_AES67_TX_PKTS: u16 = 0x0053;
pub const REG_AES67_RX_PKTS: u16 = 0x0054;
pub const REG_AES67_RX_DROP: u16 = 0x0055;
pub const REG_AES67_TX_PTP_OFF: u16 = 0x0056;
pub const REG_AES67_RX_PT: u16 = 0x0057;
pub const REG_AES67_RX_BASE: u16 = 0x0058; // 0x0058..0x005F (4 slots x 2 words)
pub const REG_AES67_RX_OFF0: u16 = 0x0060; // 0x0060..0x0063 (4 slots x 1 word)

pub const REG_TX_TABLE_BASE: u16 = 0x0100;
pub const REG_RX_TABLE_BASE: u16 = 0x0180;
pub const REG_METER_BASE: u16 = 0x0200;
pub const REG_RX_WIN_BASE: u16 = 0x0800;
pub const REG_TX_WIN_BASE: u16 = 0x1000;

pub const NCO_STEP_NOMINAL: u32 = 131_941_395;
pub const NCO_STEP_MIN: u32 = 131_915_007;
pub const NCO_STEP_MAX: u32 = 131_967_783;
pub const NCO_STEP_44K1: u32 = 121_221_157;
pub const NCO_STEP_44K1_MIN: u32 = 121_196_913;
pub const NCO_STEP_44K1_MAX: u32 = 121_245_401;

// REG_CTRL bit positions
pub const CTRL_BEACON_EN: u32 = 1 << 0;
pub const CTRL_BEACON_VLAN: u32 = 1 << 1;
pub const CTRL_BEACON_PORT_B: u32 = 1 << 2;
pub const CTRL_CODEC_NRST: u32 = 1 << 3;
pub const CTRL_A_TX: u32 = 1 << 4;
pub const CTRL_B_TX: u32 = 1 << 5;
pub const CTRL_A_RX: u32 = 1 << 6;
pub const CTRL_B_RX: u32 = 1 << 7;
pub const CTRL_STAT_CS2000_DONE: u32 = 1 << 16;
pub const CTRL_STAT_PLL_LOCK: u32 = 1 << 17;
pub const CTRL_STAT_PLL_AUX: u32 = 1 << 18;

// REG_ACT_CTRL bit positions
pub const ACT_CTRL_ARM: u32 = 1 << 0;
pub const ACT_CTRL_SWAP_NOW: u32 = 1 << 1;
pub const ACT_CTRL_APPLY_AES67: u32 = 1 << 2;

// REG_GAIN_COMMIT bit positions
pub const GAIN_COMMIT_STAGED: u32 = 1 << 29;

// REG_GAIN_EXEC bit positions
pub const GAIN_EXEC_ARM_B0: u32 = 1 << 16;
pub const GAIN_EXEC_ARM_B1: u32 = 1 << 17;

// REG_TX_CTRL bit positions
pub const TX_CTRL_PORT_B: u32 = 1 << 11;
pub const TX_CTRL_PATCH_EN: u32 = 1 << 15;
pub const TX_CTRL_TS_ARM: u32 = 1 << 27;
pub const TX_CTRL_STAT_SENDING: u32 = 1 << 0;
pub const TX_CTRL_STAT_ABORTED: u32 = 1 << 1;

// REG_TRI_CTRL bit positions
pub const TRI_PRIMARY_MASK: u32 = 0x3;
pub const TRI_PRIMARY_SG: u32 = 0;
pub const TRI_PRIMARY_AES67: u32 = 1;
pub const TRI_PRIMARY_AES50: u32 = 2;
pub const TRI_AES50_EN: u32 = 1 << 2;
pub const TRI_AES67_TX_EN: u32 = 1 << 3;
pub const TRI_SWITCH_FWD_EN: u32 = 1 << 4;
pub const TRI_CLK_SRC_AES50: u32 = 1 << 5;
pub const TRI_AES50_MODE_SHIFT: u32 = 6;
pub const TRI_AES50_MODE_SLAVE: u32 = 0 << 6;
pub const TRI_AES50_MODE_MASTER: u32 = 1 << 6;
pub const TRI_IP_CTRL_RX_EN: u32 = 1 << 8;
pub const TRI_AES50_CLK_RX_EN: u32 = 1 << 9;
pub const TRI_AES50_PORT_B: u32 = 1 << 10;
pub const TRI_DIG_MUTE: u32 = 1 << 11;
pub const TRI_RING_CLR_REQ: u32 = 1 << 12;
pub const TRI_PLL_AUX_INV: u32 = 1 << 13;
pub const TRI_A50A_PROBE_CLK_EN: u32 = 1 << 14;
pub const TRI_A50B_PROBE_CLK_EN: u32 = 1 << 15;
pub const TRI_A50_PROBE_PAIR: u32 = 1 << 16;
pub const TRI_SG_RX_MASK_A: u32 = 1 << 17;
pub const TRI_SG_RX_MASK_B: u32 = 1 << 18;
pub const TRI_FADE_OUT: u32 = 1 << 22;
pub const TRI_IN_MUTE: u32 = 1 << 19;
pub const TRI_RATE_DBL: u32 = 1 << 20;
pub const TRI_RATE_44K1: u32 = 1 << 21;

// REG_SMART_STAT bit positions
pub const SMART_SW_FLAP_ALERT: u32 = 1 << 0;
pub const SMART_DUP_BCAST_ALERT: u32 = 1 << 1;
pub const SMART_A50A_CLK_48K: u32 = 1 << 2;
pub const SMART_A50B_CLK_48K: u32 = 1 << 3;
pub const SMART_A50_RX_OK: u32 = 1 << 4;
pub const SMART_A50_AES_OK: u32 = 1 << 5;
pub const SMART_A50_TX_STARTED: u32 = 1 << 6;
pub const SMART_A50_RX_ASSM_STICKY: u32 = 1 << 7;
pub const SMART_A50_FMT_SHIFT: u32 = 8;
pub const SMART_A50_USER_SHIFT: u32 = 16;
pub const SMART_AUX_TX_BUSY: u32 = 1 << 24;
pub const SMART_AUX_RX_AVAIL: u32 = 1 << 25;
pub const SMART_AUX_RX_OVF: u32 = 1 << 26;
pub const SMART_TX_TS_VALID: u32 = 1 << 27;
pub const SMART_TX_TS_PORT_B: u32 = 1 << 28;
pub const SMART_PLL_LOCKED: u32 = 1 << 29;
pub const SMART_CLK_ACTIVE_AES50: u32 = 1 << 30;
pub const SMART_RING_CLEARING: u32 = 1 << 31;

// REG_SMART_CLR write-1-to-clear bits
pub const SMART_CLR_SW_FLAP: u32 = 1 << 0;
pub const SMART_CLR_DUP_BCAST: u32 = 1 << 1;
pub const SMART_CLR_A50_ERR: u32 = 1 << 2;
pub const SMART_CLR_TX_TS: u32 = 1 << 3;
pub const SMART_CLR_AUX_OVF: u32 = 1 << 4;
pub const SMART_CLR_TX_ABORT: u32 = 1 << 5;
pub const SMART_CLR_BCAST_TBL: u32 = 1 << 6;
pub const SMART_CLR_PROBE_ECHO: u32 = 1 << 7;
pub const SMART_CLR_ETH_SEEN_A: u32 = 1 << 8;
pub const SMART_CLR_ETH_SEEN_B: u32 = 1 << 9;
pub const SMART_CLR_A50_CAND: u32 = 1 << 10;
pub const SMART_CLR_PLL_UNLOCK: u32 = 1 << 11;

// REG_SMART_BCAST bit positions
pub const BCAST_UNIQ_A_MASK: u32 = 0xFF;
pub const BCAST_UNIQ_B_SHIFT: u32 = 8;
pub const BCAST_PROBE_ECHO_LOCK: u32 = 1 << 16;
pub const BCAST_AES50_ACTIVE: u32 = 1 << 17;
pub const BCAST_BANK_BUSY: u32 = 1 << 18;
pub const BCAST_AES50_PORT_B: u32 = 1 << 19;
pub const BCAST_A50A_CLK1_48K: u32 = 1 << 20;
pub const BCAST_A50A_CLK2_48K: u32 = 1 << 21;
pub const BCAST_A50B_CLK1_48K: u32 = 1 << 22;
pub const BCAST_A50B_CLK2_48K: u32 = 1 << 23;
pub const BCAST_BRIDGE_IDLE: u32 = 1 << 24;
pub const BCAST_ETH_SEEN_A: u32 = 1 << 25;
pub const BCAST_ETH_SEEN_B: u32 = 1 << 26;
pub const BCAST_A50_CAND_A: u32 = 1 << 27;
pub const BCAST_A50_CAND_B: u32 = 1 << 28;
pub const BCAST_A50_FRESH_OK: u32 = 1 << 29;
pub const BCAST_PLL_UNLOCK_STICKY: u32 = 1 << 30;
pub const BCAST_CUTOVER_BUSY: u32 = 1 << 31;

// REG_AES50_AUX_TX bit positions
pub const AUX_TX_COMMIT: u32 = 1 << 8;
pub const AUX_TX_ABORT: u32 = 1 << 9;

// REG_AES50_AUX_RX bit positions
pub const AUX_RX_VALID: u32 = 1 << 16;
pub const AUX_RX_GAP_STICKY: u32 = 1 << 17;
