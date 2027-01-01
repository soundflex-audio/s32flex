// S32 FPGA-MCU SPI register map (mirrored in mcu/s32-core/src/regs.rs)
localparam [31:0] REG_ID_MAGIC       = 32'h53333202;
localparam [31:0] REG_CAP_TRI_V1     = 32'h54524901; // "TRI\x01"

localparam [14:0] REG_ID             = 15'h0000;
localparam [14:0] REG_CTRL           = 15'h0001;
localparam [14:0] REG_MAC_HI         = 15'h0002;
localparam [14:0] REG_MAC_LO         = 15'h0003;
localparam [14:0] REG_NCO_STEP       = 15'h0004;
localparam [14:0] REG_TICK_LO        = 15'h0005;
localparam [14:0] REG_TICK_HI        = 15'h0006;
localparam [14:0] REG_ST_NOW         = 15'h0007;
localparam [14:0] REG_ST_LOAD_TLO    = 15'h0008;
localparam [14:0] REG_ST_LOAD_THI    = 15'h0009;
localparam [14:0] REG_ST_LOAD_VAL    = 15'h000A;
localparam [14:0] REG_BEACON_TRANS   = 15'h000B;
localparam [14:0] REG_BEACON_VAL     = 15'h000C;
localparam [14:0] REG_SHADOW_TOKEN   = 15'h000D;
localparam [14:0] REG_ACT_ST         = 15'h000E;
localparam [14:0] REG_ACT_CTRL       = 15'h000F;
localparam [14:0] REG_GAIN_TARGET    = 15'h0010;
localparam [14:0] REG_GAIN_COMMIT    = 15'h0011;
localparam [14:0] REG_METER_CTRL     = 15'h0012;
localparam [14:0] REG_PHY_MDIO       = 15'h0013;
localparam [14:0] REG_RX_CTRL        = 15'h0014;
localparam [14:0] REG_RX_TS_LO       = 15'h0015;
localparam [14:0] REG_RX_TS_HI       = 15'h0016;
localparam [14:0] REG_TX_CTRL        = 15'h0017;
localparam [14:0] REG_RX_FILL        = 15'h0018;
localparam [14:0] REG_ACTIVE_TOKEN   = 15'h0019;

localparam [14:0] REG_CNT_BAD_A      = 15'h001A;
localparam [14:0] REG_CNT_BAD_B      = 15'h001B;
localparam [14:0] REG_CNT_DROP_A     = 15'h001C;
localparam [14:0] REG_CNT_DROP_B     = 15'h001D;
localparam [14:0] REG_CNT_RX_REJ     = 15'h001E;
localparam [14:0] REG_CNT_RX_ACC     = 15'h001F;
localparam [14:0] REG_CNT_TX_LOST_A  = 15'h0020;
localparam [14:0] REG_CNT_TX_LOST_B  = 15'h0021;
localparam [14:0] REG_CNT_CTRL_DROP  = 15'h0022;
localparam [14:0] REG_CNT_MISSES     = 15'h0023;
localparam [14:0] REG_SG_WINDOW      = 15'h0024;
localparam [14:0] REG_SG_TOKEN_REJ   = 15'h0025;

// Tri-protocol, Smart Dual-Port, AES50 and AES67 registers (0x0040..0x0063)
localparam [14:0] REG_TRI_CTRL       = 15'h0040;
localparam [14:0] REG_TX_TS_LO       = 15'h0041;
localparam [14:0] REG_TX_TS_HI       = 15'h0042;
localparam [14:0] REG_SMART_STAT     = 15'h0043;
localparam [14:0] REG_SMART_CLR      = 15'h0044;
localparam [14:0] REG_AES50_FEC_CNT  = 15'h0045;
localparam [14:0] REG_AES50_ERR_CNT  = 15'h0046;
localparam [14:0] REG_AES50_AUX_TX   = 15'h0047;
localparam [14:0] REG_AES50_AUX_RX   = 15'h0048;
localparam [14:0] REG_SW_BCAST_DROP  = 15'h0049;
localparam [14:0] REG_CAP_ID         = 15'h004A;
localparam [14:0] REG_SMART_BCAST    = 15'h004B;
localparam [14:0] REG_GAIN_EXEC      = 15'h004C;
localparam [14:0] REG_AES67_TX_SH    = 15'h004D;
localparam [14:0] REG_PORT_ACT       = 15'h004E;

localparam [14:0] REG_AES67_SRC_IP   = 15'h0050;
localparam [14:0] REG_AES67_TX_CFG   = 15'h0051;
localparam [14:0] REG_AES67_TX_MCAST = 15'h0052;
localparam [14:0] REG_AES67_TX_PKTS  = 15'h0053;
localparam [14:0] REG_AES67_RX_PKTS  = 15'h0054;
localparam [14:0] REG_AES67_RX_DROP  = 15'h0055;
localparam [14:0] REG_AES67_TX_PTP_OFF = 15'h0056;
localparam [14:0] REG_AES67_RX_PT    = 15'h0057;
localparam [14:0] REG_AES67_RX_BASE  = 15'h0058; // 0x0058..0x005F (4 slots x 2 words)
localparam [14:0] REG_AES67_RX_OFF0  = 15'h0060; // 0x0060..0x0063 (4 slots x 1 word)

localparam [14:0] REG_TX_TABLE_BASE  = 15'h0100;
localparam [14:0] REG_RX_TABLE_BASE  = 15'h0180;
localparam [14:0] REG_METER_BASE     = 15'h0200;
localparam [14:0] REG_RX_WIN_BASE    = 15'h0800;
localparam [14:0] REG_TX_WIN_BASE    = 15'h1000;

localparam [31:0] NCO_STEP_NOMINAL   = 32'd131941395;
localparam [31:0] NCO_STEP_MIN       = 32'd131915007;
localparam [31:0] NCO_STEP_MAX       = 32'd131967783;
localparam [31:0] NCO_STEP_44K1      = 32'd121221157;
localparam [31:0] NCO_STEP_44K1_MIN  = 32'd121196913;
localparam [31:0] NCO_STEP_44K1_MAX  = 32'd121245401;
