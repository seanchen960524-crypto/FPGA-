# ============================================================================
#  i2c_pins.xdc  —  ZedBoard / XC7Z020-CLG484-1  I2C 自動掃描器（Pmod JC）
# ----------------------------------------------------------------------------
#  腳位來源：Digilent 官方 Zedboard-Master.xdc（Pmod JC，Bank 13，3.3 V）
#     jc[0] = AB6 (JC1_N)    jc[1] = AB7 (JC1_P)
#     jc[2] = AA4 (JC2_N)    jc[3] = Y4  (JC2_P)
#     jc[4] = T6  (JC3_N)    jc[5] = R6  (JC3_P)
#     jc[6] = U4  (JC4_N)    jc[7] = T4  (JC4_P)
#     GCLK  = Y9 (100 MHz)
#     LD0..LD7 = T22 T21 U22 U21 V22 W22 U19 U14
#
#  8 根訊號腳全部設成雙向，韌體自動兩兩配對掃描（含 SCL/SDA 對調），
#  所以線插在 JC 的哪一對、有沒有接反都可以，不用改 XDC。
# ============================================================================

# ---------------------------------------------------------------------------
# 組態（ZedBoard 為 3.3 V 組態電壓）
# ---------------------------------------------------------------------------
set_property CFGBVS VCCO       [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]

# ---------------------------------------------------------------------------
# 系統時鐘 100 MHz（Y9）
# ---------------------------------------------------------------------------
set_property -dict {PACKAGE_PIN Y9  IOSTANDARD LVCMOS33} [get_ports clk]
create_clock -period 10.000 -name sys_clk [get_ports clk]

# ---------------------------------------------------------------------------
# Pmod JC 八根訊號腳（雙向、開汲極；內部上拉只是備援）
# ---------------------------------------------------------------------------
set_property -dict {PACKAGE_PIN AB6 IOSTANDARD LVCMOS33 PULLTYPE PULLUP SLEW SLOW DRIVE 8} [get_ports {jc[0]}]
set_property -dict {PACKAGE_PIN AB7 IOSTANDARD LVCMOS33 PULLTYPE PULLUP SLEW SLOW DRIVE 8} [get_ports {jc[1]}]
set_property -dict {PACKAGE_PIN AA4 IOSTANDARD LVCMOS33 PULLTYPE PULLUP SLEW SLOW DRIVE 8} [get_ports {jc[2]}]
set_property -dict {PACKAGE_PIN Y4  IOSTANDARD LVCMOS33 PULLTYPE PULLUP SLEW SLOW DRIVE 8} [get_ports {jc[3]}]
set_property -dict {PACKAGE_PIN T6  IOSTANDARD LVCMOS33 PULLTYPE PULLUP SLEW SLOW DRIVE 8} [get_ports {jc[4]}]
set_property -dict {PACKAGE_PIN R6  IOSTANDARD LVCMOS33 PULLTYPE PULLUP SLEW SLOW DRIVE 8} [get_ports {jc[5]}]
set_property -dict {PACKAGE_PIN U4  IOSTANDARD LVCMOS33 PULLTYPE PULLUP SLEW SLOW DRIVE 8} [get_ports {jc[6]}]
set_property -dict {PACKAGE_PIN T4  IOSTANDARD LVCMOS33 PULLTYPE PULLUP SLEW SLOW DRIVE 8} [get_ports {jc[7]}]

# ---------------------------------------------------------------------------
# OLED（Pmod JD）：JD2_P (V5) = SCL、JD2_N (V4) = SDA
# ---------------------------------------------------------------------------
set_property -dict {PACKAGE_PIN V5 IOSTANDARD LVCMOS33 PULLTYPE PULLUP SLEW SLOW DRIVE 8} [get_ports jd_scl]
set_property -dict {PACKAGE_PIN V4 IOSTANDARD LVCMOS33 PULLTYPE PULLUP SLEW SLOW DRIVE 8} [get_ports jd_sda]

# ---------------------------------------------------------------------------
# 狀態 LED
# ---------------------------------------------------------------------------
set_property -dict {PACKAGE_PIN T22 IOSTANDARD LVCMOS33} [get_ports {led[0]}]
set_property -dict {PACKAGE_PIN T21 IOSTANDARD LVCMOS33} [get_ports {led[1]}]
set_property -dict {PACKAGE_PIN U22 IOSTANDARD LVCMOS33} [get_ports {led[2]}]
set_property -dict {PACKAGE_PIN U21 IOSTANDARD LVCMOS33} [get_ports {led[3]}]
set_property -dict {PACKAGE_PIN V22 IOSTANDARD LVCMOS33} [get_ports {led[4]}]
set_property -dict {PACKAGE_PIN W22 IOSTANDARD LVCMOS33} [get_ports {led[5]}]
set_property -dict {PACKAGE_PIN U19 IOSTANDARD LVCMOS33} [get_ports {led[6]}]
set_property -dict {PACKAGE_PIN U14 IOSTANDARD LVCMOS33} [get_ports {led[7]}]
