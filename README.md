# ZedBoard I²C — HUSKYLENS 2 手部骨點掃描 / SSD1306 OLED 顯示

ZedBoard（XC7Z020-CLG484-1）上的純 PL（FPGA）專案：
用 Pmod JC 的 8 根腳自動掃描 I²C 並找到 HUSKYLENS 2 相機、讀取手部 21 點骨架（Hand Recognition, ALGO = 8）、
即時渲染到 Pmod JD 上的 SSD1306 128×64 OLED（支援 1~4 隻手動態分區畫面）。

> 目前版本：150 kHz I²C（相機 / OLED 皆為 150 kHz）、`READ_DELAY_MS = 20`、`POLL_MS = 10`、
> 含 LED 除錯狀態（`got_1c && !pose_seen` 時顯示 `dbg_g1..g4`、`size[7:5]`）。

## 目錄結構

```
.
├── README.md
├── MODULES.md                      ← 模組地圖與「常見修改位置」索引
├── .gitignore
├── project_I2C/
│   ├── project_I2C.xpr             ← Vivado 2026.1 專案檔（top = i2c_top）
│   └── project_I2C.srcs/
│       ├── constrs_1/imports/constr/i2c_pins.xdc
│       └── sources_1/new/
│           ├── i2c_bit.v           ← I²C byte 級引擎（可獨立移植到其他專案）
│           ├── i2c_top.v           ← 頂層：掃描 / HUSKYLENS 命令與解析 / 主 FSM
│           └── oled_disp.v         ← SSD1306 驅動與手部渲染
└── tools/                          ← 選用（需含 UART 回傳的實驗分支，本版 RTL 無 uart_tx）
    ├── pc_view.py                  ← 接收 UART 影像並在 PC 顯示（pyserial + Pillow）
    └── run_view.bat
```

模組責任、參數、各狀態位置請看 **[MODULES.md](MODULES.md)**。

## 硬體 / 腳位

| 訊號 | FPGA 腳位 | 說明 |
|---|---|---|
| `clk` | Y9 | 100 MHz 系統時鐘 |
| `jc[0..7]` | AB6, AB7, AA4, Y4, T6, R6, U4, T4 | Pmod JC，接 HUSKYLENS 2（任兩腳為 SCL/SDA，56 組配對含方向自動掃描） |
| `jd_scl` | V5 | Pmod JD2_P → OLED SCL |
| `jd_sda` | V4 | Pmod JD2_N → OLED SDA |
| `led[0..7]` | T22, T21, U22, U21, V22, W22, U19, U14 | 狀態／除錯 LED |

- JC 需外部上拉（XDC 已開內部上拉備援）；OLED I²C 位址 `0x3C`。
- 相機 I²C 位址由掃描自動取得，預設先試 `0x08`～`0x77`。

## 重建方式（Vivado）

1. 用 Vivado 2026.1 開啟 `project_I2C/project_I2C.xpr`（Board Part：ZedBoard）。
2. 執行 **Run Synthesis → Run Implementation → Generate Bitstream**。
3. 以 Hardware Manager 燒錄 `project_I2C.runs/impl_1/i2c_top.bit`。

> `runs/`、`.cache/`、`.gen/`、`.hw/`、`.sim/`、bitstream 等產物不進版本控制，请本地自行產生。
> 若用其他版本的 Vivado，開啟時照提示升級即可。

## 主要參數（`project_I2C.srcs/sources_1/new/i2c_top.v` 檔頭）

| 參數 | 值 | 說明 |
|---|---|---|
| `CLK_FREQ_HZ` | 100_000_000 | 板載時鐘 |
| `SCAN_SCL_FREQ_HZ` | 100_000 | 階段一掃描（找不到→自動 ×5 降速） |
| `DATA_SCL_FREQ_HZ` | 150_000 | 相機資料 I²C |
| `OLED_SCL_FREQ_HZ` | 150_000 | OLED I²C |
| `READ_DELAY_MS` | 20 | 送 GET_RESULT 後等待 |
| `POLL_MS` | 10 | 輪詢間隔 |
| `CLEAR_MS` | 5000 | 無完整手時清屏時間 |

## 行為摘要

1. **掃描**：`jc[0..7]` 任兩腳當 SCL/SDA（56 組雙向），掃 `0x08..0x77`；找到 ACK 後先顯示 LED `{1, addr}` 1 秒。
2. **演算法**：發 `SET_ALGORITHM(0x0A) → Hand Recognition(8)`，等 `ALGO_WAIT_MS`。
3. **讀取**：每輪 `GET_RESULT(0x01, ALGO=8)`，等 `READ_DELAY_MS`，讀 15×32 = 480 B 串流。
4. **解析**：`55 AA CMD ALGO SIZE content CK`；`0x1B RETURN_INFO → n_blocks`；`0x1C RETURN_BLOCK` 解析關鍵點（最多 4 隻手，依 X 排序），動態縮放置中。
5. **顯示**：只更新完整手；OLED 以 1/2/3/4 手動態分區（1A+2A+2C）渲染。

## 授權

尚未指定；若需開源請自行加上 LICENSE。
