# Switch 2 コントローラー BLE GATT プロトコルリファレンス & 実機検証チェックリスト

- **対象デバイス**: Joy-Con 2 (L), Joy-Con 2 (R), Pro Controller 2
- **関連設計書**: [architecture.md](file:///Users/aobahibino/orca/projects/libjoy2/docs/architecture.md)

---

## 1. 検証ステータス凡例と運用ルール

Switch 2 コントローラーの BLE プロトコルは公式公開されておらず、本ドキュメントにはコミュニティによるリバースエンジニアリング知見をもとにした初期リファレンスを記載している。`libjoy2` の実装においては推測による誤デコードを防ぐため、各項目を以下のステータスで厳密に管理する。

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
| **Pro Controller 2 PID** | `0x2069` | `[コミュニティ知見・scan時実機確認予定]` |
| **標準 HOGP (`0x1812`)** | 非採用 | 標準 HID over GATT ではなく、ベンダー固有 GATT サービスを使用 |

> **実機確認済み（`0x0553` Manufacturer Data 構造）**: Switch 2 では初代 Switch と異なり **L/R の PID が逆順（`0x2066`=R, `0x2067`=L）** となっている。24 バイトの `0x0553` ペイロードではオフセット `0x03..=0x04` に Vendor ID（`7e 05` = `0x057E` LE）、`0x05..=0x06` に Product ID（`66 20` / `67 20` LE）が格納される。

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

### 3.3 Command & Output Characteristics（WriteWithoutResponse 等）

| 対象 | Characteristic UUID | 書き込み方式（想定） | 用途 |
|---|---|---|---|
| **Command Channel** | `649d4ac9-8eb7-4e6c-af44-1ea54fe5f005` | `WriteWithoutResponse` | 機能マスク設定・センサー有効化等 |
| **Joy-Con 2 (R) Output** | `65a724b3-f1e7-4a61-8078-a342376b27ff` | `WriteWithoutResponse` | HD 振動 2 ＋ コマンド送信（LED 等） |
| **Pro Controller 2 Output** | `3dacbc7e-6955-40b5-8eaf-6f9809e8b379` | `WriteWithoutResponse` | HD 振動 2 ＋ コマンド送信（LED 等） |
| **NSO GameCube Output** | `af95885e-44b3-4a24-9cf0-483cc129469a` | `WriteWithoutResponse` | HD 振動 2 ＋ コマンド送信 |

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
- **Byte `0x03`**: `0x01=Capture`, `0x40=SL`, `0x80=SR`（※ `SL`/`SR` は `joy2-cli monitor` で実機押し分け最終確認可）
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

### 4A.3 12-bit パックドスティックのデコード式 `[実機検証済み]`

3 バイト `[b0, b1, b2]` から X / Y（各 12-bit 符号なし整数 `0..=4095`、中心約 `2048 = 0x800`）を取り出すパックド形式：

```rust
let x: u16 = (b0 as u16) | (((b1 as u16) & 0x0F) << 8);
let y: u16 = ((b1 as u16) >> 4) | ((b2 as u16) << 4);
```

実機 3 機種とも上式で `+X`=右、`+Y`=上 として整合することを確認済み。

---

## 5. 制御コマンド & 出力レポート構造 `[コミュニティ知見・要実機検証]`

### 5.1 機能有効化シーケンス（Feature Enable）

初期接続時は省電力のため IMU 等が無効化されている場合がある。`649d4ac9-8eb7-4e6c-af44-1ea54fe5f005` へ `WriteWithoutResponse` で以下を送信する（報告例）：

1. **Set Feature Mask**:
   ```text
   0C 91 01 02 00 04 00 00 <mask> 00 00 00
   ```
   - `<mask>` ビット候補: `0x04` = IMU、 `0x20` = Battery Current、 `0x80` = Magnetometer、 `0xFF` = All
2. **待機**: 約 `500 ms`
3. **Activate Features**:
   ```text
   0C 91 01 04 00 04 00 00 <mask> 00 00 00
   ```

### 5.2 Output Report 構造（Rumble + Command）

機種別の Output Characteristic へ送信する基本レイアウト（想定）：

| Byte Offset | Size | 内容 |
|---|---|---|
| `0x00` | 1 | Report ID（BLE 接続時は `0x00` 想定） |
| `0x01` – `0x10` | 16 | HD 振動 2 パラメータ（パックド LRA 振動データ） |
| `0x11` – `0x18` | 8 | コマンドヘッダ（プレイヤー LED、電源状態、SPI Flash 等サブコマンド） |
| `0x19`+ | 可変 | コマンドペイロード |

### 5.3 接続クールダウン仕様と緩和パラメータ

- **仕様**: 短時間に連続して BLE 接続・ペアリング要求を繰り返すと、コントローラー側が一時的に（数分間）接続要求を無視するクールダウンに入ることが報告されている。
- **対策方針**:
  - 自動再接続の最小リトライ間隔を `1,000 ms` 以上とし、指数バックオフ（例：`1s -> 2s -> 4s -> 8s -> 15s`、最大リトライ回数制限あり）を採用する。
  - ユーザーによる明示的な再スキャン／接続ボタン連打時もクールダウン状態のエラー（`Joy2Error::ConnectionCooldown`）を返せるよう接続試行履歴を保持する。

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
  - [ ] ProCon 2 の `C` ボタン（`0x04.bit4 = 0x10` 想定）と Joy-Con 2 の `SL`/`SR` 左右識別を `joy2-cli monitor` で実機押し分け確認

### 7.3 Phase 2 以降に向けた事前プローブ（任意で先行採取）
- [ ] Joy-Con 2 (L)/(R) を机面に置いた状態／浮かせてスライドさせた状態の `0x10..0x17`（Mouse Data 8B）変化採取
- [ ] Feature Enable コマンド送信前後の IMU (`0x2A..`)・地磁気 (`0x19..`)・バッテリー電圧/充電フラグの変化採取
- [ ] Output Characteristic へのプレイヤー LED・HD 振動 2 パケット送信試験
