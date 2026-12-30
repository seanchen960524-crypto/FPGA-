# I2C_PJ 模組地圖（ZedBoard / HUSKYLENS 2 / OLED）

專案已從單一 `i2c_top.v` 拆成 3 個檔案，各自獨立可編譯（檔頭都有 `` `timescale 1ns/1ps / `default_nettype none``）。

| 檔案 | 模組 | 責任 |
|---|---|---|
| `project_I2C.srcs/sources_1/new/i2c_bit.v` | `i2c_bit` | 開汲極 I2C byte 引擎：START / RSTART / WR / RD / STOP / RECOVER，支援 clock stretching、可調速 `qdiv` |
| `project_I2C.srcs/sources_1/new/i2c_top.v` | `i2c_top` | 頂層：腳位配對掃描、HUSKYLENS 2 命令/讀取 FSM、串流封包解析、座標縮放/平滑、LED 狀態、例化 `i2c_bit` 與 `oled_disp` |
| `project_I2C.srcs/sources_1/new/oled_disp.v` | `oled_disp` | SSD1306 128×64 驅動（I2C 0x3C）：初始化、framebuffer、1~4 隻手的完整手部渲染、視窗/寫回 |
| `project_I2C.srcs/constrs_1/imports/constr/i2c_pins.xdc` | — | 腳位約束：`clk`、`jc[0..7]`、`jd_scl/jd_sda`、`led[0..7]` |

> 舊的單檔版本備份：`i2c_top.v.prev10`（拆分前 81,656 B 完整單檔）。
> 專案檔備份：`D:\I2C_PJ\project_I2C.xpr.bak_before_split`。

---

## 常見修改位置

### 想改速度 / 時間參數 → `i2c_top.v` 檔頭（第 19-31 行）
| 參數 | 目前值 | 作用 |
|---|---|---|
| `DATA_SCL_FREQ_HZ` | 150_000 | 相機資料讀寫 SCL |
| `OLED_SCL_FREQ_HZ` | 150_000 | OLED I2C SCL（傳給 `oled_disp`） |
| `SCAN_SCL_FREQ_HZ` | 100_000 | 階段一掃描速度（找不到會自動 ×5 降速） |
| `SETTLE_MS` / `RETRY_MS` / `SHOW_MS` | 20 / 100 / 1000 | 上電等待 / 掃描失敗休息 / 找到後 LED 顯示秒數 |
| `READ_DELAY_MS` | 20 | 送 GET_RESULT 後等相機回應 |
| `POLL_MS` | 10 | 每輪讀取間隔 |
| `CLEAR_MS` | 5000 | 連續看不到完整手多久清屏 |
| `OLED_BOOT_MS` / `OLED_GAP_US` | 100 / 100 | OLED 上電等待 / 幀後冷卻 |

### 想改 I2C 掃描 / 配對
- `i2c_top.v`：`開機復位`（~57）、`宣告`（~62）、`腳位配對與開汲極`（~230 前段）、主流程 `T_CHECK / T_PROBE / T_RECOVER / T_NEXT / T_PAUSE`。

### 想改相機命令 / 讀取流程
- `i2c_top.v`：`T_SETALGO`（SET_ALGORITHM→Hand 8）、`T_CMD`（GET_RESULT 命令框 `00 55 AA 01 08 00 08`）、`T_RSPWAIT`、`T_RD`（每 chunk：`START addrW 00 RSTART addrR 讀32 STOP`）、`T_SCAN`（串流封包解析 0x1B/0x1C）、`T_FIN`（輸出 pose 給 OLED）。

### 想改座標計算 / 平滑
- `i2c_top.v`：`SC_SCALE_RD / SC_SCALE_SUB / SC_SCALE_MUL / SC_SCALE_OUT`（~615-690，定點縮放/EMA）。

### 想改 LED 顯示
- `i2c_top.v`：`LED` 區段（~252）`assign led = ...`；除錯位 `dbg_g1..g4 / dbg_sz` 宣告在 `宣告`（~62 附近）。

### 想改 OLED 初始化 / 圖形渲染
- `oled_disp.v`：
  - `init_cmd`（~120）：26 bytes SSD1306 初始化命令
  - `O_SEG` 起（~589）：手部骨架/完整手部繪圖
  - `O_WIN`（~725）、`O_DATA`（~748）：設定視窗與 framebuffer 寫回
  - 其他狀態：`O_BOOT / O_INIT / O_IDLE / O_CLR / O_DOT / O_GAP / O_ABORT`（依原始碼順序）

### 想改 I2C 時序（tick 數、重試、recover）
- `i2c_bit.v`：`localparam [2:0] OP_*`（~29）、狀態機 `S_*`、`qdiv` 用法、`STRETCH_LIMIT`（參數，第 10 行）。

### 想改腳位
- `i2c_pins.xdc`：`clk=Y9`、`jc[0..7]=AB6 AB7 AA4 Y4 T6 R6 U4 T4`、`jd_scl=V5`、`jd_sda=V4`、`led[0..7]=T22 T21 U22 U21 V22 W22 U19 U14`。

---

## 連線關係

```
i2c_top (top)
 ├─ u_bus  : i2c_bit          (I2C byte 引擎，jc[0..7] 動態配對 SCL/SDA)
 ├─ u_oled : oled_disp        (jd_scl / jd_sda → SSD1306)
 └─ uart?  : （此版本無 UART 回傳；UART/小手圖示在 .prev7 版本）
```
