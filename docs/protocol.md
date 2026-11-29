# Joy-Con 2 (JoyCon2) / Pro Controller 2 — Switch 2 コントローラー BLE GATT プロトコルリファレンス & 実機検証チェックリスト

- **対象デバイス**: Joy-Con 2 (L), Joy-Con 2 (R), Pro Controller 2
- **関連設計書**: [architecture.md](architecture.md)

---

## 1. 検証ステータス凡例と運用ルール

Switch 2 コントローラー（Joy-Con 2 / JoyCon2・Pro Controller 2）の BLE プロトコルは公式公開されておらず、本ドキュメントにはコミュニティによるリバースエンジニアリング知見をもとにした初期リファレンスを記載している。`libjoy2` の実装においては推測による誤デコードを防ぐため、各項目を以下のステータスで厳密に管理する。

- **`[コミュニティ知見・要実機検証]`**: コミュニティ公開資料から得られた初期値。Step 1-1 の `joy2-cli probe` による実機採取で確認するまで確定値として扱わない。
- **`[実機検証済み]`**: 手元の実機（Joy-Con 2 (L) / (R) / Pro Controller 2）から採取したパケットトレース（`fixtures/`）と突合し、一致を確認した仕様。

---

## 2. BLE アドバタイズ & デバイス識別 `[実機検証済み]`

| 項目 | 値 / パターン | 備考 |
|---|---|---|
| **Vendor ID** | `0x057E` | Nintendo Co., Ltd.（`0x0553` ペイロード内 `[3..5]` に LE `7e 05`） |
| **BLE Manufacturer Company ID** | `0x0553` (`1363`) | 実機アドバタイズの Manufacturer Data キー |
| **Joy-Con 2 (R) PID** | `0x2066` | 実機 `mfg_data`: `010003 7e05 6620 ...`（`local_name = "Joy-Con 2 (R)"`） |
| **Joy-Con 2 (L) PID** | `0x2067` | 実機 `mfg_data`: `010003 7e05 6720 ...`（`local_name = "Joy-Con 2 (L)"`） |
| **Pro Controller 2 PID** | `0x2069` | **`[実機検証済み]`** SPI Flash `0x00013000` 実機読み出しで `0x057E / 0x2069` を確定 |
| **標準 HOGP (`0x1812`)** | 非採用 | 標準 HID over GATT ではなく、ベンダー固有 GATT サービスを使用 |

> **実機確認済み（`0x0553` Manufacturer Data 構造）**: Switch 2 では初代 Switch と異なり **L/R の PID が逆順（`0x2066`=R, `0x2067`=L）** となっている。24 バイトの `0x0553` ペイロードではオフセット `0x03..=0x04` に Vendor ID（`7e 05` = `0x057E` LE）、`0x05..=0x06` に Product ID（`66 20` / `67 20` LE）が格納される。

### 2.1 アドバタイズ種別とターゲットホスト MAC `[実機検証済み]`

`0x0553` Manufacturer Data ペイロード（`btleplug` 取得時は先頭 Company ID `53 05` 除く 24 バイト）の後半には、コントローラーが **SYNC ペアリング待機中か、ホスト登録済みの通常ボタン押下再接続／Home ウェイク中か** を識別する領域が含まれる：

| ペイロード Offset | Size | フィールド | 内容 |
|---|---|---|---|
| `0x09` | 1 | **Wake Flag** | `0x00`=SYNC ペアリング / 通常ボタン再接続、`0x81`=Home ボタンによるウェイク |
| `0x0A..=0x0F` | 6 | **Target Host BT MAC** | **リトルエンディアン（逆バイト順）** の対象ホスト Bluetooth MAC。SYNC 長押し時は `00 00 00 00 00 00`、ボタン押下による再接続待機時はボンディング済みホスト MAC が格納される |

---

## 3. GATT サービス & キャラクタリスティック UUID リファレンス `[コミュニティ知見・要実機検証]`

### 3.1 Primary Service
- **Nintendo Controller Primary BLE Service**: `ab7de9be-89fe-49ad-828f-118f09df7fd0`

### 3.2 Input Characteristics（Notifications）

| 対象 | Report ID | Characteristic UUID | ステータス | 備考 |
|---|---|---|---|---|
| **Common Input Report** | `0x05` | `ab7de9be-89fe-49ad-828f-118f09df7fd2` | `[コミュニティ知見・要実機検証]` | センサー有効化時等に使用される拡張入力レポート |
| **Joy-Con 2 (L) Input** | `0x07` | `cc1bbbb5-7354-4d32-a716-a81cb241a32a` | **`[実機検証済み]`** | 63 bytes、約 33.3 Hz 通知（[第 4 節](#4-機種別-input-report-0x07--0x08--0x09実機検証済み)参照） |
| **Joy-Con 2 (R) Input** | `0x08` | `d5a9e01e-2ffc-4cca-b20c-8b67142bf442` | **`[実機検証済み]`** | 63 bytes、約 33.3 Hz 通知 |
| **Pro Controller 2 Input** | `0x09` | `7492866c-ec3e-4619-8258-32755ffcc0f8` | **`[実機検証済み]`** | 63 bytes、約 33.3 Hz 通知 |

### 3.3 Command & Output Characteristics（WriteWithoutResponse / Response Notify）

| 対象 | Characteristic UUID | プロパティ / ステータス | 用途 |
|---|---|---|---|
| **Command Channel** | `649d4ac9-8eb7-4e6c-af44-1ea54fe5f005` | `WriteWithoutResponse` **`[実機検証済み]`** | 機能マスク設定・LED・ハプティック・SPI 読み出し等 |
| **Command Response** | `c765a961-d9d8-4d36-a20a-5315b111836a` | `Notify` **`[実機検証済み (全3機種)]`** | コマンド応答 / SPI Flash 読み出し応答 (`0x02 0x01 0x01 0x04`) |
| **Large Command Write** | `4147423d-fdae-4df7-a4f7-d23e5df59f8d` | `WriteWithoutResponse` `[コミュニティ知見・GATT確認済み]` | 大容量コマンド / FW 更新チャネル |
| **Joy-Con 2 (L) Output** | `ce49a830-dced-48ae-931e-c8cf88aadbea` | `WriteWithoutResponse` `[コミュニティ知見・GATT確認済み]` | HD 振動 2 ＋ コマンド送信 |
| **Joy-Con 2 (L) Rumble** | `289326cb-a471-485d-a8f4-240c14f18241` | `WriteWithoutResponse` **`[実機検証済み (音楽再生確認)]`** | HD 振動 2 専用出力 (`0x0012`) |
| **Joy-Con 2 (R) Output** | `65a724b3-f1e7-4a61-8078-a342376b27ff` | `WriteWithoutResponse` | HD 振動 2 ＋ コマンド送信（LED 等） |
| **Joy-Con 2 (R) Rumble** | `fa19b0fb-cd1f-46a7-84a1-bbb09e00c149` | `WriteWithoutResponse` **`[実機検証済み (音楽再生確認)]`** | HD 振動 2 専用出力 (`0x0012`) |
| **Pro Controller 2 Output** | `3dacbc7e-6955-40b5-8eaf-6f9809e8b379` | `WriteWithoutResponse` | HD 振動 2 ＋ コマンド送信（LED 等） |
| **Pro Controller 2 Rumble** | `cc483f51-9258-427d-a939-630c31f72b05` | `WriteWithoutResponse` `[コミュニティ知見・要実機検証]` | HD 振動 2 専用出力 (`0x0012`) |
| **NSO GameCube Output** | `af95885e-44b3-4a24-9cf0-483cc129469a` | `WriteWithoutResponse` | HD 振動 2 ＋ コマンド送信 |
| **NSO GameCube Rumble** | `3f8fb670-ab25-45bf-b540-38c72834d064` | `WriteWithoutResponse` `[コミュニティ知見・要実機検証]` | Motor 出力 (`0x0012`) |

> ※ 初版リファレンスで Output UUID が 1 機種分ずれていたため修正し、`infer_kind_from_characteristics()` では `INPUT_*` UUID を最優先で判定するよう統一した。

---

## 4. 機種別 Input Report (`0x07` / `0x08` / `0x09`) `[実機検証済み]`

実機 3 機種（`captures/jc2l.jsonl` 873件、`captures/jc2r.jsonl` 851件、`captures/procon2.jsonl` 1678件）から取得した BLE 通知ペイロード（63 bytes、BLE 上では先頭 Report ID バイトが省略される）の確定レイアウト。

### 4.1 共通ヘッダ・電源情報（Bytes `0x00..=0x01`）

| Offset | Size | フィールド名 | 内容 |
|---|---|---|---|
| `0x00` | 1 | **Packet Counter** | `u8`（`0..=255` でサイクリックにインクリメント） |
| `0x01` | 1 | **PowerInfo** | `bit0`=外部電源, `bit1`=充電中, `bits2..=5`=バッテリー残量（`0..=9`）。実測例：JC2L/R=`0x0c`(残量3)、ProCon2=`0x18`(残量6) |

### 4.2 Joy-Con 2 (L) (`0x07` / `cc1bbbb5-...`)

- **最小長**: 8 bytes（実機通知は 63 bytes）
- **Byte `0x02`**: `0x01=DpadDown`, `0x02=DpadRight`, `0x04=DpadLeft`, `0x08=DpadUp`, `0x10=L`, `0x20=ZL`, `0x40=Minus`, `0x80=L3`
- **Byte `0x03`**: `0x01=Capture`, `0x40=SR`, `0x80=SL`（実機確認済み）
- **Byte `0x04`**: `0x07`（固定ステータス）
- **Bytes `0x05..=0x07`**: Left Stick（12-bit packed、縦持ち基準で `+X`=右 / `+Y`=上、実測稼働域 `X=[793..3252]`, `Y=[900..3352]`）

### 4.3 Joy-Con 2 (R) (`0x08` / `d5a9e01e-...`)

- **最小長**: 8 bytes（実機通知は 63 bytes）
- **Byte `0x02`**: `0x01=B`, `0x02=A`, `0x04=Y`, `0x08=X`, `0x10=R`, `0x20=ZR`, `0x40=Plus`, `0x80=R3`
- **Byte `0x03`**: `0x01=Home`, `0x10=C`, `0x40=SL`, `0x80=SR`
- **Byte `0x04`**: `0x07`（固定ステータス）
- **Bytes `0x05..=0x07`**: Right Stick（12-bit packed、縦持ち基準で `+X`=右 / `+Y`=上、実測稼働域 `X=[882..3337]`, `Y=[800..3228]`）

### 4.4 Pro Controller 2 (`0x09` / `7492866c-...`)

- **最小長**: 11 bytes（実機通知は 63 bytes）
- **Byte `0x02`（右半身）**: `0x01=B`, `0x02=A`, `0x04=Y`, `0x08=X`, `0x10=R`, `0x20=ZR`, `0x40=Plus`, `0x80=R3`
- **Byte `0x03`（左半身）**: `0x01=DpadDown`, `0x02=DpadRight`, `0x04=DpadLeft`, `0x08=DpadUp`, `0x10=L`, `0x20=ZL`, `0x40=Minus`, `0x80=L3`
- **Byte `0x04`（システム・背面）**: `0x01=Home`, `0x02=Capture`, `0x04=GR`, `0x08=GL`, `0x10=C`
- **Bytes `0x05..=0x07`**: Left Stick（12-bit packed、`+X`=右 / `+Y`=上、実測稼働域 `X=[536..3719]`, `Y=[665..3665]`）
- **Bytes `0x08..=0x0A`**: Right Stick（12-bit packed、`+X`=右 / `+Y`=上、実測稼働域 `X=[526..3594]`, `Y=[420..3656]`）

---

## 4A. Common Input Report (`0x05`) バイナリ構造 `[コミュニティ知見・要実機検証]`

### 4.1 バイトオフセットマップ（暫定）

| Offset (Hex) | Size (Bytes) | フィールド名 | 型 / エンディアン | 備考・有効条件 |
|---|---|---|---|---|
| `0x00` | 4 | **Packet Counter** | `u32` Little-Endian | パケットごとに `+1` インクリメント |
| `0x04` | 4 | **Buttons Bitfield** | 4-byte bitmask | 具体的な各ボタンのビット位置は Step 1-2 で全 3 機種実機確定 |
| `0x08` | 2 | *(予約 / 不明領域)* | — | 実機ダンプで変化有無を確認（`0x04`〜`0x09` のボタン拡張有無含む） |
| `0x0A` | 3 | **Left Stick Data** | 12-bit packed × 2 | L/ProCon2 で使用（L スティック） |
| `0x0D` | 3 | **Right Stick Data** | 12-bit packed × 2 | R/ProCon2 で使用（R スティック） |
| `0x10` | 8 | **Mouse Data** | 光学センサーデータ | Joy-Con 2 (L)/(R) 搭載。8 バイト内の `dx`/`dy`/接地状態等の配置は Phase 2（またはプローブ時）に実機確定 |
| `0x18` | 1 | *(予約 / 境界)* | — | 実機ダンプで確認 |
| `0x19` | 6 | **Magnetometer X / Y / Z** | `i16` × 3 Little-Endian | 機能ビット 7（`0x80`）有効時に更新 |
| `0x1F` | 2 | **Battery Voltage** | `u16` Little-Endian | 単位 `mV` 想定 |
| `0x21` | 1 | **Charging State** | `u8` | 充電状態フラグ |
| `0x22` | 2 | **Battery Current** | `u16` / `i16` LE | 機能ビット 5（`0x20`）有効時に更新 |
| `0x24` | 6 | *(予約 / 不明領域)* | — | 実機ダンプで確認 |
| `0x2A` | 18 | **Motion / IMU Block** | 下記 4.2 参照 | 機能ビット 2（`0x04`）有効時に更新（約 62Hz 報告） |

### 4.2 Motion / IMU Block 詳細（`0x2A` 以降 18 バイト・暫定）

| 相対オフセット | Size | フィールド名 | 型 / スケール目安 |
|---|---|---|---|
| `+0` (`0x2A`) | 4 | Motion Timestamp | `u32` LE（同期カウンタ） |
| `+4` (`0x2E`) | 2 | Temperature | `i16` LE（センサー温度） |
| `+6` (`0x30`) | 2 | Accel X | `i16` LE（`4096 = 1G` 目安） |
| `+8` (`0x32`) | 2 | Accel Y | `i16` LE |
| `+10` (`0x34`) | 2 | Accel Z | `i16` LE |
| `+12` (`0x36`) | 2 | Gyro X | `i16` LE |
| `+14` (`0x38`) | 2 | Gyro Y | `i16` LE |
| `+16` (`0x3A`) | 2 | Gyro Z | `i16` LE |

> ※ 機能別（`0x07` / `0x08` / `0x09`）レポートにおける `--enable-features 0xFF` 有効化時の光学マウス・IMU レイアウトは Phase 2 実機プローブで解析・確定済み（第 4B 節参照）。

### 4B. Phase 2 センサーデータ拡張（`0x07` / `0x08` / `0x09` 内のレイアウト）`[実機検証済み]`

`COMMAND_WRITE` (`649d4ac9-...`) へ `0x0C 0x91` シーケンス（`0xFF` 等）を送信すると、既存の 63 バイト通知内でセンサーフラグが変化し、後続バイトに光学マウス・3 サンプルパッキング IMU ブロックが格納される。

#### 4B.1 センサーアクティブフラグ・NFC ステータス・オフセット対照表（全 3 機種確定）

| 機種 / Report | Flag Byte | Idle → Active | 光学マウス (5B) | NFC Status (1B) | IMU 長 (`0x28`) / ブロック範囲 | 実機検証件数 |
|---|---|---|---|---|---|---|
| **Joy-Con 2 (L)** (`0x07`) | `0x08` | `0x30` → `0x38` | `0x09..=0x0D` | **なし** | **`0x0E`** / **`0x0F..=0x36`** (40B) | **`[実機検証済み (467件, 466/466 dt一致)]`** |
| **Joy-Con 2 (R)** (`0x08`) | `0x08` | `0x30` → `0x38` | `0x09..=0x0D` | `0x0E` (`0x00`) | **`0x0F`** / **`0x10..=0x37`** (40B) | **`[実機検証済み (292件, 291/291 dt一致)]`** |
| **Pro Controller 2** (`0x09`) | `0x0B` | `0x30` → `0x38` | なし (`0x0C` = 予約 `0x00`) | `0x0D` (`0x00`) | **`0x0E`** / **`0x0F..=0x36`** (40B) | **`[実機検証済み (281件, 280/280 dt一致)]`** |

> **実機検証で判明した左右の重要差分**: Joy-Con 2 (L) には NFC リーダーが搭載されていないため `0x0E` の NFC ステータス 1 バイトが存在せず、**IMU 長（`0x28`）および 40 バイト IMU ブロックの開始位置が Joy-Con 2 (R) より 1 バイト前に詰まる（`0x0E` / `0x0F..=0x36`）**。

#### 4B.2 Joy-Con 2 光学マウスセンサー（`0x09..=0x0D`, 5 bytes）`[実機検証済み (JC2L 467件 / JC2R 292件)]`

| 相対 Offset | Size | 型 / エンディアン | 内容・実測特性 |
|---|---|---|---|
| `+0` (`0x09..=0x0A`) | 2 | `i16` LE | 相対移動量 `dx`（**L/R とも** 机上右方向が `+dx` — IMU 相関 `r=+0.84` / `-0.90` で確定） |
| `+2` (`0x0B..=0x0C`) | 2 | `i16` LE | 相対移動量 `dy`（**L/R とも** 机上手前／画面下方向が `+dy` — IMU 相関 `r=-0.94` / `-0.92` で確定） |
| `+4` (`0x0D`) | 1 | `u8` | 路面距離 / クオリティ指標（机上接地・スライド時 `0x04..=0x26`、手近く宙浮き `0x4d..=0x5e`、空中離脱時 `0x76..=0xFF` のためデフォルト閾値 **`0x40`** を採用） |

- **机上（レール下向き）時の加速度基準（共通右手系座標 `+X=右, +Y=上, +Z=手前`）**:
  - Joy-Con 2 (L): レール（右側面）を下にして机に置くと `a2 ≈ [-4140, 0, 0]` (`-1G` X軸)
  - Joy-Con 2 (R): レール（左側面）を下にして机に置くと `a2 ≈ [+4061, 0, 0]` (`+1G` X軸)

#### 4B.3 40-byte (`0x28` = 320-bit) パックド Motion / IMU ブロック `[実機検証済み]`

全 3 機種・合計 `1,040` パケット（`delta_ms` 計 **1,037/1,037 完全一致**）で全 320 ビット（LSB-first ビットストリーム、隙間・重複なし）を突合確定：

| Bit 範囲 | ビット幅 | 型 | フィールド名 | 備考・スケール |
|---|---|---|---|---|
| `0..12` | 12 | `u16` | `timestamp_ms` | ラッピングする ms カウンタ（通常 +28〜29ms/pkt） |
| `12..24` | 12 | `u16` | `delta_ms` | 直前パケットとの経過 ms（欠落時も実経過と **280/280 完全一致**） |
| `24..32` | 8 | `u8` | `format` | `0x0F`（ブロック種別） |
| `32..37` | 5 | `u8` | `flags` | 実測 `{0x01, 0x02, 0x03, 0x07, 0x0b}` |
| `37..100` | 21 × 3 | `i32` (signed) | `gyro_integral[X,Y,Z]` | 約 4 サンプル分を積分したラッピング角変位積算値 |
| `100..142` | 14 × 3 | `i16` (signed) | **Sample 0 Accel XYZ** | `4096 = 1 G` |
| `142..190` | 16 × 3 | `i16` (signed) | **Sample 1 Gyro XYZ** | 暫定基準 `500/32768 dps/LSB`（90° 回転実測で最終確定予定） |
| `190..229` | 13 × 3 | `i16` (signed × 2) | **Sample 1 Accel XYZ** | 13-bit 符号付き値を `× 2` して `4096 = 1 G` |
| `229..277` | 16 × 3 | `i16` (signed) | **Sample 2 Gyro XYZ** | 最新ジャイロサンプル |
| `277..319` | 14 × 3 | `i16` (signed) | **Sample 2 Accel XYZ** | 最新加速度サンプル（`4096 = 1 G`） |
| `319` | 1 | padding | 予約ビット | 実測全パケットで `0` |

### 4A.3 12-bit パックドスティックのデコード式 `[実機検証済み]`

3 バイト `[b0, b1, b2]` から X / Y（各 12-bit 符号なし整数 `0..=4095`、中心約 `2048 = 0x800`）を取り出すパックド形式：

```rust
let x: u16 = (b0 as u16) | (((b1 as u16) & 0x0F) << 8);
let y: u16 = ((b1 as u16) >> 4) | ((b2 as u16) << 4);
```

実機 3 機種とも上式で `+X`=右、`+Y`=上 として整合することを確認済み。

### 4C. Pro Controller 2 3.5mm ヘッドセット・オーディオ拡張 (`7492866c-...0f9`) `[実機検証済み (入力/マイク側)]`

FW 2.0.0+ の Pro Controller 2 実機採取 (`491` パケット: マイク無し 3.5mm イヤホンの挿抜を 2 回実施し、1 回目は `0x05` `Headphones` 判定＋無音フレーム、2 回目は接触/検知状態によりハードウェア側が `0x07` `HeadsetWithMic` 判定へ遷移して挿抜時の電気的ポップノイズがライブエンコードされた状態) および `ffmpeg` デコード検証により、**入力通知のバイト配列・フラグ構造・音声コーデックを確定**した。なお実際の TRRS マイク付きヘッドセットでの肉声入力および出力（スピーカー再生・`00c5af5d-1964-4e30-8f51-1956f96bd280` サービス）は `[未確認・要実機検証]`。

| 項目 | 値 / オフセット | 内容 / 検証ステータス |
|---|---|---|
| **Headset Input UUID** | `7492866c-ec3e-4619-8258-32755ffcc0f9` | **`[実機検証済み]`** プラグ未接続/検出時は 15B (`len=0`)、挿抜完了後は 65B (`len=50`) を約 `30ms` 間隔で通知 |
| **Secondary Service** | `00c5af5d-1964-4e30-8f51-1956f96bd280` | `[GATT列挙確認済み / 機能未検証]` 特徴量 `281 (R)`, `282 (W)`, `283 (R)` |
| **Offset `0x0C` (1B)** | `NFC State` (`0x00..=0x07`) | `[コミュニティ知見・実機では0x00確認]` `0x00=Idle` |
| **Offset `0x0D` (1B)** | `Headset Audio State & Fragment Flag` | **`[実機検証済み]`** 下位 3bit (`raw & 0x07`): `0x00`=未接続, `0x04`=挿抜検出中 (`Detecting`), `0x05`=ヘッドホン (TRS), `0x07`=マイク付きヘッドセット (TRRS) / **bit 3 (`raw & 0x08`)**: Opus 2分割の先頭フラグ (`1`=Fragment 0, `0`=Fragment 1) |
| **Offset `0x0E` (1B)** | `Audio Data Length` (`0x00` or `0x32`) | **`[実機検証済み]`** 未接続/`0x04` 時は `0x00`、有効時は `0x32` (50 bytes) |
| **Offset `0x0F..`** | `Headset Audio Fragment` (50B × 2) | **`[実機検証済み]`** 連続する `packet_counter` (`Fragment 0` + `Fragment 1`) 2パケットを連結して **100B CBR RFC 6716 Opus (40 kbps / CELT-only / 48 kHz Mono / 20 ms = 960 samples / TOC=`0xF8`)** を構成。無音時は `F8 FF FE` + `0x00` パディング。macOS BLE 接続間隔 (約 30 ms) では 1 フラグメント/回のため 20ms 音声が実効約 60ms で転送される実測を確認（より短い CI が使われる本体/アダプタではリアルタイム転送想定） |
| **Speaker Output** | `00c5af5d-...282` 等 | `[未確定・要実機検証]` ホストからの出力・制御パケット書式は未解析 |

---

## 5. 制御コマンド & 出力レポート構造

### 5.1 機能有効化シーケンス（Feature Enable）`[実機検証済み]`

初期接続時は省電力のため光学マウス・IMU 等が無効化されている。`649d4ac9-8eb7-4e6c-af44-1ea54fe5f005` (`COMMAND_WRITE`) へ `WriteWithoutResponse` で以下を送信する（Joy-Con 2 (R) / Pro Controller 2 実機で確認済み）：

1. **Set Feature Mask**:
   ```text
   0C 91 01 02 00 04 00 00 <mask> 00 00 00
   ```
   - `<mask>` ビット定義: `0x01`=Buttons, `0x02`=Sticks, `0x04`=IMU, `0x10`=Mouse, `0x20`=Battery Current, `0x80`=Magnetometer, `0xFF`=All
2. **待機**: 約 `500 ms`
3. **Activate Features**:
   ```text
   0C 91 01 04 00 04 00 00 <mask> 00 00 00
   ```

### 5.2 `0x91` コマンドチャネル制御コマンド（`COMMAND_WRITE`）

| コマンド | 長さ | バイト列（`649d4ac9-...`, `WriteWithoutResponse`） | ステータス / 備考 |
|---|---|---|---|
| **Player LED** | 16B | `09 91 01 07 00 08 00 00 <led_mask> 00 00 00 00 00 00 00` | **`[実機検証済み]`** ビット `0..=3` で LED1〜4 点灯・点滅（JC2 L/R 実機確認済み） |
| **Haptic Preset** | 12B | `0A 91 01 02 00 04 00 00 <sample_id> 00 00 00` | **`[実機検証済み]`** 内蔵 HD 振動 2 プリセット再生（`0x03` 及び高レベルパターン再生） |
| **SPI Flash Read** | 16B | `02 91 01 04 00 08 00 00 <len> 7E 00 00 <addr_u32_le>` | **`[実機検証済み (全3機種)]`** 工場出荷デバイス情報 (`0x00013000`)・スティック校正 (`0x000130A8` / `0x000130E8`) 等、`c765a961-...` で応答通知 |

#### 5.2.1 SPI Flash 応答フレーム＆工場出荷データ構造 `[実機検証済み (全3機種)]`

`c765a961-d9d8-4d36-a20a-5315b111836a` (`COMMAND_RESPONSE`) へ返る応答パケット（長さ `16 + <len>` bytes）：

- **応答ヘッダ (`0x00..=0x0F`, 16 bytes)**:
  - `0x00..=0x03`: `02 01 01 04`（コマンド `0x02` / 応答 `0x01` / BLE `0x01` / サブコマンド `0x04`）
  - `0x04..=0x07`: ステータスヘッダ（実測 `10 78 00 00`）
  - `0x08..=0x0B`: 要求長 (`u32 LE`)
  - `0x0C..=0x0F`: 読み出し元 SPI アドレス (`u32 LE`)
- **`0x00013000` Factory Device Info**:
  - `+0x02..=0x11` (16B): ASCII シリアル番号（例: `"HBW00000000001"` / `"HCW00000000001"` / `"HEJ00000000001"`、終端 `0x00` / `0xFF`）
  - `+0x12..=0x13`: Vendor ID (`u16 LE`, `0x057E`) / `+0x14..=0x15`: Product ID (`u16 LE`)
  - `+0x16..=0x18`: ハードウェアフラグ (3 bytes)
  - `+0x19..=0x1B`: Body RGB / `+0x1C..=0x1E`: Button RGB / `+0x1F..=0x21`: Accent RGB / `+0x22..=0x24`: Secondary RGB

| 機種 | VID / PID | HW Flags | Body / Button / Accent / Secondary RGB | スティック校正 SPI アドレス |
|---|---|---|---|---|
| **Joy-Con 2 (L)** | `0x057E / 0x2067` | `[01, 08, 02]` | `#323232` / `#AAAAAA` / `#9BE1E6` / `#323232` | Left: `0x000130A8` |
| **Joy-Con 2 (R)** | `0x057E / 0x2066` | `[01, 08, 02]` | `#323232` / `#AAAAAA` / `#FF8C5F` / `#323232` | Right: `0x000130A8` (or `0x000130E8`) |
| **Pro Controller 2** | `0x057E / 0x2069` | `[01, 06, 01]` | `#232323` / `#A0A0A0` / `#E6E6E6` / `#323232` | Left: `0x000130A8` / Right: `0x000130E8` |

- **`0x000130A8` (Primary) / `0x000130E8` (Secondary) Factory Stick Calibration (9 bytes)**:
  - 各 3 バイトを `unpack_stick_12bit` で展開：`[0..3]=Center(X,Y)`, `[3..6]=MaxDelta(X,Y)`, `[6..9]=MinDelta(X,Y)`
  - 未使用領域は `0xFF` 埋め

### 5.3 Output Report 構造（HD 振動 2 連続波形）`[実機検証済み (Joy-Con 2 L/R 音楽再生確認)]`

#### 5.3.1 事前有効化コマンド (`0x0A 0x91 0x01 0x08`)

`COMMAND_WRITE` (`649d4ac9-...`) へ 28 bytes の有効化コマンドを送信することで、専用 Rumble Characteristic からの連続波形再生を有効化できる（Joy-Con 2 L/R 実機での連続波形・音楽再生を確認済み、ProCon 2 / NSO GC 向け UUID は `[コミュニティ知見・要実機検証]`）：

```text
0A 91 01 08 00 14 00 00 01 FF FF FF FF FF FF FF FF 35 00 46 00 00 00 00 00 00 00 00
```

#### 5.3.2 42-byte BLE HD 振動 2 パケット構造

`RUMBLE_JOYCON2_L` (`289326cb-...`) / `RUMBLE_JOYCON2_R` (`fa19b0fb-...`) / `RUMBLE_PROCON2` (`cc483f51-...`)（GATT Handle `0x0012`、`WriteWithoutResponse`）へ送信する 42 bytes パケット構造（`NS2Rumble.c` / `switch2-pico` / `switch2_controller_research`）：

| Byte Offset | Size | 内容 |
|---|---|---|
| `0x00` | 1 | Report / Connection Flag（BLE 接続時は `0x00`） |
| `0x01` – `0x10` | 16 | Primary（Joy-Con L/R 単体、または ProCon 2 Left LRA）ブロック |
| `0x11` – `0x20` | 16 | Secondary（ProCon 2 Right LRA 用ブロック、Joy-Con 単体は `0x00` 埋め） |
| `0x21` – `0x29` | 9 | 予約（`0x00` 埋め） |

各 16-byte LRA ブロックの構造：
- Byte `+0`: `[opcode | (seq & 0x0F)]`（鳴動時は `0x50 | seq`、無音・停止時は `0x10 | seq`）
- Bytes `+1..=5`（5 bytes = 40-bit Little-Endian、`+6..=10` / `+11..=15` は連続スロットまたは `0x00`）:
  - Bits `0..=9` (10-bit): Low Band Frequency code (`1 + 96 * log2(hz / 10)` 目安、`40..=1252 Hz`)
  - Bits `10..=19` (10-bit): Low Band Amplitude (`0..=1023`、安全上限 `450`)
  - Bits `20..=29` (10-bit): High Band Frequency code
  - Bits `30..=39` (10-bit): High Band Amplitude

なお `OUTPUT_*` (`0x0016`) チャネルを使用する場合は、Offset `0x11..`（ProCon 2 では `0x21..`）以降に `0x91` コマンドヘッダ＆ペイロードを連結可能とされる。

### 5.4 接続クールダウン仕様と緩和パラメータ

- **仕様**: 短時間に連続して BLE 接続・ペアリング要求を繰り返すと、コントローラー側が一時的に（数分間）接続要求を無視するクールダウンに入ることが報告されている。
- **対策方針**:
  - 自動再接続の最小リトライ間隔を `1,000 ms` 以上とし、指数バックオフ（例：`1s -> 2s -> 4s -> 8s -> 15s`、最大リトライ回数制限あり）を採用する。
  - ユーザーによる明示的な再スキャン／接続ボタン連打時もクールダウン状態のエラー（`Joy2Error::ConnectionCooldown`）を返せるよう接続試行履歴を保持する。

### 5.5 BLE スリープ・切断ライフサイクル

- 初代 Switch（Bluetooth Classic HID の `0x08` Shipping Mode サブコマンド）とは異なり、Switch 2 コントローラーの BLE プロトコルには確認済みの `0x91` ソフトウェア電源オフコマンドは存在しない。
- `libjoy2` の `sleep_and_disconnect()` は、アクティブなハプティクスシーケンスの停止・プレイヤー LED の消灯（`0x09 0x91` mask `0x00`）・入力フェイルセーフのフラッシュを実施した上で BLE GATT リンクを正常クローズし、コントローラーをハードウェア側のアイドルスリープ状態へ安全に移行させる。

### 5.6 NFC / amiibo プロトコル基盤（Joy-Con 2 (R) / Pro Controller 2）`[コミュニティ知見・要実機検証]`

- **入力レポート上の NFC 状態バイト**:
  - `Joy-Con 2 (R)` (`0x08`): Byte `0x0E`
  - `Pro Controller 2` (`0x09`): Byte `0x0D`（Headset 通知 `7492866c-...0f9` では Byte `0x0C`）
  - `0x00 = Idle`、`0x01..=0x07` = オンボード NFC プロセッサ（NXP PN7160/PN7161 系）動作状態と報告されている。
- **0x91 ベンダーコマンド汎用フレーム**: `[cmd, 0x91, 0x01, subcmd, 0x00, len_u16_le, 0x00, payload...]` で `649d4ac9-...` へ送信し、`c765a961-...` で応答を受信する（実機 NFC コマンド ID / subcmd 体系は `joy2-cli nfc` / `probe --raw-cmd` にて検証予定）。
- **NTAG215 / NDEF / amiibo データ形式（標準仕様準拠）**:
  - NTAG215 全 135 ページ × 4B = 540B（ユーザー領域ページ `4..=129` = 504B、UID 7B + BCC0/BCC1、AMIIDO モデル ID `0x54..=0x5B`、7B UID からの write password 算出、`Type 2 TLV 0x03/0xFE` および標準 `NDEF` テキスト・URI レコード）をサポート。

### 5.7 ホストボンディング / 擬似 OOB ペアリング (`0x15` コマンド) `[実機検証済み]`

Switch 2 コントローラーは標準 BLE SMP ペアリングをサポートせず、OS 設定画面からペアリングを試みると切断する。代わりに `COMMAND_WRITE` (`649d4ac9-...`) 経由で 4 段階の `0x15 0x91` 擬似 Out-of-Band (OOB) ボンディング手順を実行することで、ホスト Bluetooth MAC アドレスと LTK がコントローラー内部フラッシュへ永続保存される（完了後、次回からは SYNC ボタン長押しなしで任意のボタン押下により `0x0553` Reconnection アドバタイズを発信して自動再接続可能になる）。

| 順 | `cmd / subcmd` | 長さ | ペイロード構造（ヘッダ `15 91 01 <subcmd> 00 <len> 00 00` 後続） | 応答 (`COMMAND_RESPONSE` `c765a961-...`) |
|---|---|---|---|---|
| 1 | `0x15 / 0x01` (Exchange Addresses) | 22B | `00 02 <host_mac_le: 6B> <host_mac_le: 6B>` | `15 <dir> 01 01 <status: 4B> 01 .. 01 <ctrl_mac_le: 6B>` |
| 2 | `0x15 / 0x04` (Exchange Keys) | 25B | `00 <host_key1: 16B>` | `15 <dir> 01 04 <status: 4B> 01 <ctrl_key1: 16B>` |
| 3 | `0x15 / 0x02` (Confirm LTK) | 25B | `00 <host_key2: 16B>` | `15 <dir> 01 02 <status: 4B> 01 <aes_resp: 16B>` |
| 4 | `0x15 / 0x03` (Finalise Pairing) | 9B | `00` | `15 <dir> 01 03 <status: 4B> 01` |

> **制約（重要）**: コントローラーが記憶するアクティブなホスト先は原則 1 台のみ。実機の Nintendo Switch 2 本体に再接続すると本体側のホストアドレスで上書きされるため、再び PC / Mac でボタン押下再接続を使いたい場合は SYNC 長押しで再度 `0x15` ボンディングを実行する必要がある。

---

## 6. パケットキャプチャフォーマット仕様（`.jsonl`）

実機プローブツール `joy2-cli probe` の出力、および `ReplayTransport` / `joy2-protocol` 回帰テストの入力として、1 行 1 JSON オブジェクトの **JSON Lines (`.jsonl`)** 形式を採用する。

```json
{"timestamp_us":0,"device_kind":"JoyCon2Left","direction":"rx","characteristic":"ab7de9be-89fe-49ad-828f-118f09df7fd2","payload_hex":"01000000000000000000000880000880...","note":"idle baseline"}
{"timestamp_us":16120,"device_kind":"JoyCon2Left","direction":"rx","characteristic":"ab7de9be-89fe-49ad-828f-118f09df7fd2","payload_hex":"02000000010000000000000880000880...","note":"press L"}
```

| フィールド | 型 | 説明 |
|---|---|---|
| `timestamp_us` | `u64` | キャプチャ開始からの相対経過時間（マイクロ秒） |
| `device_kind` | `string` | `"JoyCon2Left"` / `"JoyCon2Right"` / `"ProController2"` / `"Unknown"` |
| `direction` | `string` | `"rx"`（デバイスからの通知・応答） / `"tx"`（ホストからの送信コマンド） |
| `characteristic` | `string` | 対象 GATT Characteristic UUID（小文字ハイフン付き） |
| `payload_hex` | `string` | 生バイト列の小文字 16 進文字列（スペースなし） |
| `note` | `string?` | 任意の操作メモ（どのボタンを押したか等、テスト注釈用） |

---

## 7. 実機 3 機種プローブ検証チェックリスト

Step 1-1 で `joy2-cli` をビルドした直後、以下の順で **Joy-Con 2 (L) / (R) / Pro Controller 2** の実機検証を実施し、確認した項目から本ドキュメントを `[実機検証済み]` へ更新する。

### 7.1 共通：スキャン & GATT 列挙（3 機種すべて）
- [x] OS Bluetooth 設定画面で未ペアリングの状態でシンクロボタン長押し
- [x] `joy2-cli scan` でアドバタイズ（Company ID `0x0553`, Manufacturer Data 全バイト, Local Name, RSSI）を取得（JC2R/L 確認済み）
- [x] `joy2-cli probe` で全 Service UUID / Characteristic UUID / Properties をダンプ

### 7.2 Input Report 構造 & ボタン/スティック確定（Step 1-1 〜 1-2）
- [x] **Joy-Con 2 (L)**:
  - [x] 無操作（Idle）状態・全 11 ボタン・左スティック 4 方向＆1 周回しを `captures/jc2l.jsonl` にて採取・確定
- [x] **Joy-Con 2 (R)**:
  - [x] 無操作（Idle）状態・全 12 ボタン・右スティック 4 方向＆1 周回しを `captures/jc2r.jsonl` にて採取・確定
- [x] **Pro Controller 2**:
  - [x] 無操作（Idle）状態・20 ボタン（GL/GR 含む）・左右スティック 4 方向＆1 周回しを `captures/procon2.jsonl` にて採取・確定
  - [x] Joy-Con 2 (L) の `SL`/`SR` 左右識別（`0x40=SR`, `0x80=SL`）を実機確認済み
  - [ ] ProCon 2 の `C` ボタン（`0x04.bit4 = 0x10` 想定）と Joy-Con 2 (R) の `SL`/`SR` 左右識別を `joy2-cli monitor` で実機押し分け確認

### 7.3 Phase 2 検証チェックリスト（Step 2-1 〜 Step 2-2）
- [x] Feature Enable コマンド (`0C 91 ... FF`) 送信と IMU / センサーアクティブフラグ (`0x30` → `0x38`) の確認（全 3 機種）
- [x] 40-byte (`0x28` = 320-bit) パックド IMU ブロック構造（`timestamp_ms`, `delta_ms` 計 1,037/1,037 一致, 3 サンプル加速度・2 サンプル角速度）確定
- [x] Joy-Con 2 (L) / (R) 光学マウス（`0x09..=0x0D` 5B、接地・宙浮き閾値 `0x40`、L の IMU オフセット `0x0E`/`0x0F`・R の NFC 1B 差分）確定
- [x] `joy2-cli monitor` ライブ実機確認（JC2 L/R 光学マウス・1D スライダー・IMU・`0x09 0x91` Player LED `0x01`・`0x0A 0x91` Haptic Preset `0x03`・`--factory-cal`）完了
- [x] 全 3 機種での `c765a961-...` 経由 `0x02 0x91` SPI Flash 応答（`0x00013000` シリアル/VID・PID/RGB色、`0x000130A8` / `0x000130E8` 工場スティック校正、`joy2-cli info`）実機検証完了
- [x] **HD 振動 2 生 5-byte LRA 連続波形 (`RUMBLE_JOYCON2_L` / `RUMBLE_JOYCON2_R`, `0x0A 91 01 08`, 42B パケット)** の実機音階再生検証完了（L+R ステレオ演奏含む）
- [x] **ホストボンディング (`0x15`) / ボタン押下再接続 (`0x0553`)** の実機検証完了
- [ ] **追加検証余地**: Pro Controller 2 / NSO GC 向け `RUMBLE_*` UUID の実機再生確認、90° 回転ベンチマークによるジャイロ `dps/LSB` 最終確認

### 7.4 Phase 3 (NFC / Experimental Audio) 実機プローブチェックリスト（Step 3-2）
以下は `[コミュニティ知見・要実機検証]` 項目の実機確認用チェックリストであり、実機プローブ完了後にのみ `[x]` / `[実機検証済み]` へ更新する。

- [ ] **NFC プロセッサ & `0x91` コマンドプローブ** (`Joy-Con 2 (R)` / `Pro Controller 2`):
  - [ ] `joy2-cli nfc --enable-features 0xFF`（または `0x40`）で入力レポートの `nfc_status` 変化（`Idle (0x00)` → `Active(0x01..=0x07)`）を実機確認
  - [ ] `joy2-cli nfc --send <CMD:SUBCMD[:HEX]>` および `joy2-cli probe --subscribe-all --raw-cmd <HEX>` で `COMMAND_RESPONSE` (`c765a961-...`) 応答フレーム形式と NFC ポーリング / NTAG215 読み取り用 `cmd`/`subcmd` を特定
  - [ ] 実機取得した amiibo / NFC タグの NTAG215 540B ダンプ（個人シリアル・実タグ固有データは除外）で `joy2-cli nfc --parse-dump <PATH>` 動作を確認
- [ ] **Experimental Headset Audio** (`Pro Controller 2` FW 2.0.0+):
  - [x] `7492866c-ec3e-4619-8258-32755ffcc0f9` 通知の実機確認および 3.5mm プラグ挿抜時のオフセット `0x0D` (`0x00`/`0x04`/`0x05`/`0x07` + `bit 3 = 0x08` フラグメント先頭ビット)・`0x0E` (`0x32` = 50B) を実機確定
  - [x] 採取フレーム (`0x07`/`0x0F` 検知時の挿抜ノイズ過渡応答) 50B×2 = 100B を **CBR 48 kHz Mono 20 ms RFC 6716 Opus (`TOC 0xF8`, 無音 `F8 FF FE`)** と特定し、`ffmpeg` デコードおよび `joy2-cli audio --record-opus` 実装完了（実際の TRRS マイク付きヘッドセットでの音声入力確認は未実施）
  - [ ] スピーカー出力側 (`00c5af5d-...` / `AudioOutputFrame`) の送信先および書式の実機解析
