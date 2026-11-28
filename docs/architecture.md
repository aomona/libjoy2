# `libjoy2` 基本設計・アーキテクチャ設計書（Joy-Con 2 / JoyCon2・Switch 2 BLE）

- **ドキュメントバージョン**: `1.0`
- **ベースライン要件**: [requirements.md](requirements.md) (`1.0 (Baseline Confirmed)`)
- **関連資料**: [protocol.md](protocol.md)
- **ライセンス**: `MIT OR Apache-2.0`

---

## 1. アーキテクチャ設計原則

1. **純粋コア層と OS / BLE トランスポート層の厳密分離**
   - パケットのバイナリデコード／エンコード（`joy2-protocol`）および汎用入力処理（`joy2-input`）は、OS・Bluetooth スタック・非同期ランタイム（`tokio`）に一切依存しない純粋な Rust クレートとして設計する。
   - これにより、Tier 1（macOS / Windows / Linux）の `btleplug` 実装を差し替え可能に保つとともに、将来の USB 有線トランスポート・WASM / Web Bluetooth・C ABI FFI 展開で同一のコアロジックを再利用できる。
2. **ホットパス低遅延・最小アロケーション**
   - BLE 通知は 60〜120Hz 以上の頻度で到着し得るため、入力レポートのデコードと状態更新ではヒープ確保を行わず、`bitflags` やスタック上の値型（`Copy`）を中心に扱う。
   - NFR-01（内部オーバーヘッド 2ms 未満）を満たすため、ロック保持時間を最小化し、スナップショット配信には `tokio::sync::watch` 等のロックフリーに近いプリミティブを用いる。
3. **フェイルセーフ第一（Stuck Input 防止）**
   - お絵描き左手デバイス用途において、装飾キー（Shift / Ctrl / Space 等）相当のボタン押下中に BLE 切断が発生すると OS 側でキーが押しっぱなしになり危険である。
   - プロトコル／トランスポート層から切断・再接続遷移・タイムアウトが通知された時点で、`FailsafeTracker` が直前までアクティブだった全ボタンおよびニュートラル外のスティック状態を確実にリセットする合成イベントを発行する。
4. **実機検証駆動・FFI レディ・Feature-Gated 拡張**
   - Switch 2 の BLE GATT 仕様には未確定部分やファームウェア差異のリスクがあるため、実機プローブツール（`joy2-cli`）によるパケットキャプチャとリプレイ回帰テストを設計の中心に据える。
   - 公開 API には `#[non_exhaustive]` と `Capabilities` 照会を導入し、Phase 2（マウス・IMU・HD 振動 2・LED 等）および Phase 3（NFC・オーディオ・マルチデバイス・FFI）を破壊的変更なく段階拡張できる構造とする。

---

## 2. Cargo Workspace クレート構成

### 2.1 ディレクトリ構成

```text
libjoy2/
├── Cargo.toml                  # Workspace 定義・共通依存・MIT OR Apache-2.0
├── docs/
│   ├── requirements.md         # 要件定義書
│   ├── architecture.md         # 本ドキュメント（基本設計）
│   └── protocol.md             # BLE GATT プロトコル仕様 & 実機検証チェックリスト
├── fixtures/                   # 実機採取パケットキャプチャ（.jsonl）と回帰テスト用ベクタ
└── crates/
    ├── joy2-protocol/          # [Core] 純粋プロトコル層（no_std + alloc 指向）
    │   └── src/
    │       ├── lib.rs
    │       ├── uuid.rs         # GATT Service / Characteristic UUID 定数
    │       ├── advertising.rs  # Company ID (0x0553) / PID 判定・デバイス識別
    │       ├── report.rs       # Input Report デコード（ボタン/スティック/Phase2拡張）
    │       ├── command.rs      # Output Report / サブコマンドエンコード
    │       └── capture.rs      # .jsonl キャプチャレコード型・シリアライズ
    ├── joy2-input/             # [Core] 汎用入力処理エンジン（仮想時刻駆動・純粋ロジック）
    │   └── src/
    │       ├── lib.rs
    │       ├── model.rs        # Button, Buttons(bitflags), Stick, Orientation, Capabilities
    │       ├── stick.rs        # キャリブレーション・デッドゾーン・カーブ・4/8方向・ダイヤル
    │       ├── gesture.rs      # 短押し/長押し/ダブルタップ/連打/デバウンス
    │       ├── chord.rs        # 修飾キー・同時押し（Chord / Layer）エンジン
    │       ├── failsafe.rs     # 切断時全入力リリース追跡（FailsafeTracker）
    │       └── pipeline.rs     # デコード済みスナップショット -> 各種入力イベント統合処理
    ├── libjoy2/                # [Facade] tokio 非同期ランタイム + Transport 実装 + 公開 API
    │   └── src/
    │       ├── lib.rs          # joy2-protocol / joy2-input の re-export と高レベル API
    │       ├── error.rs        # Joy2Error 構造化エラー型
    │       ├── manager.rs      # Joy2Manager（スキャン・デバイス管理・接続/クールダウン制御）
    │       ├── controller.rs   # Controller ハンドル（Snapshot + EventStream + コマンド送信）
    │       └── transport/
    │           ├── mod.rs           # Transport / BleScanner / BleConnection トレイト & DefaultTransport
    │           ├── corebluetooth.rs # macOS ネイティブ CoreBluetooth 実装（単一シリアル GCD キュー）
    │           ├── btleplug.rs      # Windows / Linux BLE 実装（macOS フォールバック兼比較用）
    │           └── mock.rs          # MockTransport / ReplayTransport（テスト・開発用）
    ├── joy2-cli/               # 実機検証・診断・デモ用 CLI
    │   └── src/
    │       └── main.rs         # scan / probe / monitor サブコマンド
    └── libjoy2-ffi/            # [Phase 3 予約] C ABI 公開クレート（cbindgen 連携）
```

### 2.2 クレート依存関係

```mermaid
flowchart TD
    CLI["joy2-cli (診断 / プローブ / デモ CLI)"] --> LIB["libjoy2 (公開ファサード & tokio Runtime)"]
    FFI["libjoy2-ffi [Phase 3] (C ABI)"] --> LIB
    LIB --> PROTO["joy2-protocol (GATT / バイナリエンコード・デコード)"]
    LIB --> INPUT["joy2-input (汎用入力処理 & フェイルセーフ)"]
    INPUT --> PROTO
    LIB --> BT["CoreBluetooth (macOS) / btleplug (Windows / Linux)"]
```

### 2.3 Cargo Feature Flags 設計（`libjoy2`）

| Feature 名 | デフォルト | 説明 | 導入フェーズ |
|---|---|---|---|
| `ble-corebluetooth` | **有効** | macOS ネイティブ CoreBluetooth BLE バックエンドを有効化（macOS の `DefaultTransport`） | Phase 1 |
| `ble-btleplug` | **有効** | `btleplug` による Windows / Linux BLE バックエンドを有効化（macOS フォールバック兼比較用） | Phase 1 |
| `mock` | 無効（`dev-dependencies` 等） | `MockTransport` および `.jsonl` `ReplayTransport` を公開 API として利用可能化 | Phase 1 |
| `serde` | 無効 | モデル型・キャリブレーション設定・`.jsonl` キャプチャ型の `Serialize`/`Deserialize` 実装 | Phase 1 |
| `mouse` | 無効 | 光学マウスセンサーデコードおよび軸ロック・スライダー補助処理 | Phase 2 |
| `imu` | 無効 | 6 軸 IMU（＋地磁気）デコード・物理単位変換・姿勢推定フィルタ | Phase 2 |
| `haptics` | 無効 | HD 振動 2 コマンド生成・プリセット波形・安全停止タイマー | Phase 2 |
| `nfc` | 無効 | NFC / amiibo ポーリングおよび読み書きコマンド | Phase 3 |
| `experimental-audio` | 無効 | Pro Controller 2 3.5mm オーディオ入出力の実験的サポート | Phase 3 |
| `usb` | 無効 | USB 有線トランスポートバックエンド | Phase 3 |

> ※ Phase 2 機能の安定化後は、`mouse` / `imu` / `haptics` をデフォルト有効（`default = ["ble-btleplug", "mouse", "imu", "haptics"]` 等）へ昇格するか、用途別最小ビルドのためオプトアウト可能に保つ。

---

## 3. 実行時データフローと並行モデル

### 3.1 入力パイプライン（Inbound Data Flow）

`Controller` 接続後、専用のバックグラウンドタスクが BLE 通知（および無入力時のジェスチャ判定用タイマーティック）を駆動し、入力処理結果を「最新状態スナップショット（`watch`）」と「イベントストリーム（`broadcast` / `mpsc`）」へ分配する。

```mermaid
flowchart LR
    BLE["BLE Notification (GATT Input)"] --> DEC["joy2-protocol::decode"]
    DEC --> FS["FailsafeTracker (状態記録)"]
    TMR["内部タイマーティック (無入力時 LongPress/Repeat 確定)"] --> PIPE["InputPipeline (joy2-input)"]
    FS --> PIPE
    DIS["切断 / エラー検知"] -->|"flush_all_releases()"| PIPE
    PIPE --> SNAP["Snapshot (tokio::sync::watch)"]
    PIPE --> EVT["EventStream (tokio::sync::mpsc / broadcast)"]
```

#### 内部タイマーティックの重要性
- 「ボタンを押し続けて 500ms 経過した瞬間」に `LongPressed` を発火させたり、一定間隔で `Repeated`（AutoRepeat）を発火させたりするには、コントローラーからボタン変化が来ない間（または通知が途切れた場合）も時間経過を評価する必要がある。
- `InputPipeline` は `step_at(now_us, Option<&RawInputState>)` の形で設計し、BLE 通知到着時とタイマー満了時（次回期限までの動的スリープ `next_deadline()` を計算）の双方から同じ関数を呼び出す。これにより、ビジネスロジック側で `tokio::time` に直接依存せず決定的なテストが可能になる。

### 3.2 出力・コマンドパイプライン（Outbound Control Flow）

- **Command Queue（直列化・レート制御）**:
  - 複数の呼び出し元から同時に LED 変更・機能有効化・振動コマンドが送られても GATT 書き込み順が壊れないよう、単一の送信タスク（`mpsc` チャネル）へ集約する。
  - `WriteWithoutResponse`（`649d4ac9-...` や振動出力キャラクタリスティック）と `WriteWithResponse` をコマンド種別ごとに明確に使い分ける。
  - Feature Enable シーケンスの待機時間（例：Mask 設定後の約 500ms ウェイト）や、Phase 2 の振動タイムアウト自動停止も送信タスク側で安全に管理する。

### 3.3 接続ライフサイクルとフェイルセーフ状態遷移

```mermaid
stateDiagram-v2
    [*] --> Disconnected
    Disconnected --> Connecting: "connect()"
    Connecting --> Initializing: "BLE 接続 & サービス探索完了"
    Connecting --> CooldownWait: "接続失敗 (クールダウン配慮)"
    Initializing --> Connected: "通知購読 & ハンドシェイク完了"
    Initializing --> FailsafeFlush: "初期化失敗 / 切断"
    Connected --> FailsafeFlush: "切断検知 / disconnect()"
    FailsafeFlush --> Disconnected: "全入力リリース発行完了 (手動切断)"
    FailsafeFlush --> Reconnecting: "全入力リリース発行完了 (自動再接続有効)"
    CooldownWait --> Reconnecting: "指数バックオフ待機完了"
    Reconnecting --> Connecting: "再接続試行"
    Reconnecting --> Disconnected: "リトライ上限到達 / キャンセル"
```

- **接続クールダウン対策**: Joy-Con 2 は短時間に連続で接続試行すると数分間応答を無視する挙動が報告されているため、再接続ポリシー（`ReconnectPolicy`）では初期待機時間・乗数・最大待機時間・ジッター・最大試行回数を規定し、無制限の高速リトライループを防ぐ。

---

## 4. コアデータモデル & 公開 Rust API 設計

### 4.1 デバイス種別・能力・持ち方（`joy2-input::model`）

```rust
use bitflags::bitflags;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum DeviceKind {
    JoyCon2Left,
    JoyCon2Right,
    ProController2,
    Unknown,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Orientation {
    /// 縦持ち（右手/左手デバイス標準: SL/SR を内側・スティックを上側にした向き等）
    Vertical,
    /// 横持ち（おすそわけ持ち: Joy-Con 2 を 90 度回転させて持つ向き）
    Horizontal,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capabilities {
    pub buttons: Buttons,
    pub has_left_stick: bool,
    pub has_right_stick: bool,
    pub has_mouse_sensor: bool,
    pub has_imu: bool,
    pub has_magnetometer: bool,
    pub has_haptics: bool,
    pub player_led_count: u8,
    pub has_nfc: bool,
    pub has_audio_jack: bool,
}
```

### 4.2 ボタン定義（全物理ボタン網羅 & ゼロアロケーション集合）

```rust
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
#[non_exhaustive]
pub enum Button {
    DpadUp,
    DpadDown,
    DpadLeft,
    DpadRight,
    A,
    B,
    X,
    Y,
    L,
    ZL,
    R,
    ZR,
    SL,
    SR,
    Minus,
    Plus,
    Home,
    Capture,
    C,
    L3,
    R3,
    GL,
    GR,
}

bitflags! {
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
    pub struct Buttons: u32 {
        const DPAD_UP    = 1 << 0;
        const DPAD_DOWN  = 1 << 1;
        const DPAD_LEFT  = 1 << 2;
        const DPAD_RIGHT = 1 << 3;
        const A          = 1 << 4;
        const B          = 1 << 5;
        const X          = 1 << 6;
        const Y          = 1 << 7;
        const L          = 1 << 8;
        const ZL         = 1 << 9;
        const R          = 1 << 10;
        const ZR         = 1 << 11;
        const SL         = 1 << 12;
        const SR         = 1 << 13;
        const MINUS      = 1 << 14;
        const PLUS       = 1 << 15;
        const HOME       = 1 << 16;
        const CAPTURE    = 1 << 17;
        const C          = 1 << 18;
        const L3         = 1 << 19;
        const R3         = 1 << 20;
        const GL         = 1 << 21;
        const GR         = 1 << 22;
    }
}
```

### 4.3 アナログスティック・ダイヤルモデル（`joy2-input::stick`）

```rust
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct StickRaw {
    pub x: u16, // 12-bit: 0..=4095
    pub y: u16, // 12-bit: 0..=4095
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct StickNormalized {
    pub x: f32, // [-1.0, 1.0]
    pub y: f32, // [-1.0, 1.0]
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct StickPolar {
    /// ラジアン（-PI..=PI、上または右基準は規約をドキュメントで統一）
    pub angle_rad: f32,
    /// 正規化大きさ [0.0, 1.0]
    pub magnitude: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StickCalibration {
    pub center_x: u16,
    pub center_y: u16,
    pub min_x: u16,
    pub max_x: u16,
    pub min_y: u16,
    pub max_y: u16,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeadzoneConfig {
    pub inner_radial: f32,
    pub outer_radial: f32,
    pub axial_x: f32,
    pub axial_y: f32,
    pub response_exponent: f32, // 1.0 = 線形
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Direction4 { Neutral, Up, Down, Left, Right }

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Direction8 {
    Neutral, Up, UpRight, Right, DownRight, Down, DownLeft, Left, UpLeft,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DialEvent {
    pub stick: StickSide,
    /// 連続回転角度差分（ラジアン、時計回り正 / 反時計回り負を規約化）
    pub delta_rad: f32,
    /// 設定済みノッチ角ごとの整数ステップ数（+1 / -1 等）
    pub notch_steps: i32,
}
```

### 4.4 ジェスチャ・同時押しモデル（`joy2-input::gesture` / `chord`）

```rust
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GestureConfig {
    pub debounce_ms: u32,
    pub long_press_ms: u32,
    pub double_tap_window_ms: u32,
    pub repeat_initial_delay_ms: u32,
    pub repeat_interval_ms: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ButtonGestureKind {
    Pressed,
    Released,
    ShortPressed,
    LongPressed,
    DoubleTapped,
    Repeated { count: u32 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChordMode {
    /// トリガー押下直後に発火（修飾消費が必要な用途は DelayedOnRelease を推奨）
    Immediate,
    /// 修飾キー単独離上時にのみ単押しを確定し、同時押しとの誤爆を防ぐ
    DelayedOnRelease,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ChordRule {
    pub id: u32,
    pub modifiers: Buttons,
    pub trigger: Button,
    pub mode: ChordMode,
}
```

### 4.5 統合スナップショット & イベントモデル

```rust
#[derive(Debug, Clone, PartialEq)]
pub struct ControllerSnapshot {
    pub kind: DeviceKind,
    pub connection_state: ConnectionState,
    pub packet_counter: u32,
    pub buttons: Buttons,
    pub left_stick: Option<StickState>,
    pub right_stick: Option<StickState>,
    pub left_dir8: Option<Direction8>,
    pub right_dir8: Option<Direction8>,
    // Phase 2 以降で機能別データ（Option / feature-gated）を追加可能な構造
}

#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum ControllerEvent {
    ConnectionStateChanged {
        from: ConnectionState,
        to: ConnectionState,
    },
    ButtonGesture {
        button: Button,
        gesture: ButtonGestureKind,
        active_modifiers: Buttons,
        timestamp_us: u64,
    },
    ChordTriggered {
        rule_id: u32,
        modifiers: Buttons,
        trigger: Button,
        timestamp_us: u64,
    },
    StickMoved {
        side: StickSide,
        state: StickState,
    },
    StickDirection8Changed {
        side: StickSide,
        previous: Direction8,
        current: Direction8,
    },
    StickDial {
        event: DialEvent,
        timestamp_us: u64,
    },
    /// 通信切断等により全ボタン/スティックが安全リセットされたことを通知
    FailsafeReset {
        released_buttons: Buttons,
        timestamp_us: u64,
    },
    /// デバッグ・プローブ用途（設定で有効時のみ発火可能）
    RawReport {
        report_id: u8,
        payload_len: usize,
        timestamp_us: u64,
    },
    // Phase 2 拡張予定バリアント（#[non_exhaustive] により非破壊追加）:
    // MouseMoved { dx, dy, surface_contact, ... }
    // ImuUpdated { accel, gyro, orientation_quat, ... }
    // BatteryUpdated { voltage_mv, charging, level_pct, ... }
}
```

### 4.6 Transport 抽象トレイト（`libjoy2::transport`）

OS 固有バックエンド（`btleplug`、将来的な raw L2CAP / USB / WebBT）とテスト用 `MockTransport` / `ReplayTransport` を同一インターフェースで扱う。

```rust
#[async_trait::async_trait]
pub trait Transport: Send + Sync + 'static {
    type Scanner: BleScanner;
    async fn scanner(&self) -> Result<Self::Scanner, Joy2Error>;
}

#[async_trait::async_trait]
pub trait BleScanner: Send + Sync + 'static {
    async fn start_scan(&mut self, filter: ScanFilter) -> Result<(), Joy2Error>;
    async fn stop_scan(&mut self) -> Result<(), Joy2Error>;
    async fn discover(&mut self, timeout: Duration) -> Result<Vec<DiscoveredDevice>, Joy2Error>;
    async fn connect(&self, id: &DeviceId) -> Result<Box<dyn BleConnection>, Joy2Error>;
}

#[async_trait::async_trait]
pub trait BleConnection: Send + Sync + 'static {
    async fn discover_gatt(&mut self) -> Result<GattProfile, Joy2Error>;
    async fn subscribe(&mut self, char_uuid: Uuid) -> Result<NotificationStream, Joy2Error>;
    async fn write(&mut self, char_uuid: Uuid, data: &[u8], mode: WriteMode) -> Result<(), Joy2Error>;
    async fn disconnect(&mut self) -> Result<(), Joy2Error>;
}
```

### 4.7 構造化エラー型（`Joy2Error`）

```rust
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum Joy2Error {
    #[error("Bluetooth adapter not found or powered off")]
    AdapterUnavailable,
    #[error("Bluetooth permission denied by OS (check macOS Bluetooth privacy settings)")]
    PermissionDenied,
    #[error("device not found: {0}")]
    DeviceNotFound(String),
    #[error("controller is in connection cooldown; retry after {retry_after_ms} ms")]
    ConnectionCooldown { retry_after_ms: u64 },
    #[error("GATT handshake or characteristic discovery failed: {0}")]
    HandshakeFailed(String),
    #[error("connection lost: {0}")]
    Disconnected(String),
    #[error("invalid or unsupported packet (report_id={report_id:#04x}): {reason}")]
    ProtocolDecode { report_id: u8, reason: String },
    #[error("feature not supported by this controller ({0:?})")]
    UnsupportedCapability(&'static str),
    #[error("transport error: {0}")]
    Transport(String),
}
```

### 4.8 アプリケーション側の利用イメージ（左手デバイス例）

```rust
use libjoy2::{
    Button, ButtonGestureKind, Buttons, ChordMode, ChordRule, ControllerConfig,
    ControllerEvent, Joy2Manager, Orientation, StickSide,
};
use std::time::Duration;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let manager = Joy2Manager::new().await?;
    let found = manager.scan(Duration::from_secs(5)).await?;
    let target = found.into_iter().next().expect("Joy-Con 2 not found");

    let config = ControllerConfig::default()
        .with_orientation(Orientation::Vertical)
        .with_chord_rule(ChordRule {
            id: 1,
            modifiers: Buttons::ZL,
            trigger: Button::DpadUp,
            mode: ChordMode::DelayedOnRelease,
        });

    let controller = manager.connect(&target.id, config).await?;
    let mut events = controller.subscribe_events();

    while let Some(ev) = events.recv().await {
        match ev {
            ControllerEvent::ButtonGesture { button, gesture: ButtonGestureKind::LongPressed, .. } => {
                println!("LongPress -> レイヤー/ツール切替: {button:?}");
            }
            ControllerEvent::ChordTriggered { rule_id: 1, .. } => {
                println!("ZL + DpadUp -> キャンバス拡大");
            }
            ControllerEvent::StickDial { event, .. } if event.notch_steps != 0 => {
                println!("Dial notch ({:?}): {}", event.stick, event.notch_steps);
            }
            ControllerEvent::FailsafeReset { released_buttons, .. } => {
                println!("切断フェイルセーフ: キー解放 {released_buttons:?}");
            }
            _ => {}
        }
    }
    Ok(())
}
```

### 4.9 Phase 2 / Phase 3 拡張互換性の方針
- `ControllerEvent`, `DeviceKind`, `Button`, `Joy2Error` に `#[non_exhaustive]` を付与し、新センサー・新機能追加時のセマンティックバージョニング破壊を防ぐ。
- デバイス固有コマンド（Phase 2 の `set_player_leds()`, `play_haptics()`, `enable_imu()`, `enable_mouse_sensor()`, Phase 3 の `nfc()` 等）は、`Capabilities` で対応有無を判定できるメソッド群として `Controller` に追加し、非対応機種では明示的に `Joy2Error::UnsupportedCapability` を返す設計とする。

---

## 5. テスト戦略と実機検証ワークフロー

1. **仮想クロックによる決定的ユニットテスト（`joy2-input`）**:
   - `tokio::time` を用いず `u64` マイクロ秒または `Duration` デルタで状態機械を進めるため、デバウンス（例：20ms）・長押し（500ms）・ダブルタップ（280ms）・オートリピート（初期 400ms / 間隔 80ms）・ダイヤル連続回転・`FailsafeTracker` を数ミリ秒で高速かつ 100% 決定的にテストする。
2. **実機キャプチャ `.jsonl` 回帰テスト（`joy2-protocol` + `ReplayTransport`）**:
   - `joy2-cli probe` で Joy-Con 2 (L) / (R) / Pro Controller 2 から採取した生パケット列を `fixtures/` に保存（PII や固有シリアルはマスク可能）。
   - `ReplayTransport` で実機と同じ時間間隔・バイト列を再現し、デコーダおよび `libjoy2` の結合テストを実機未接続の CI 環境でも自動実行する。
3. **macOS 環境での実機実行上の注意点**:
   - コマンドライン実行時は、実行元のターミナルアプリ（または IDE）に対して macOS の「システム設定 ＞ プライバシーとセキュリティ ＞ Bluetooth」の許可が必要。GUI バンドル化する場合は `Info.plist` の `NSBluetoothAlwaysUsageDescription` が必須。
   - **OS 標準 Bluetooth 設定での事前ペアリング禁止**: macOS / Windows のシステム設定画面から Joy-Con 2 や Pro Controller 2 を先にペアリングすると独自 GATT 通信に失敗する場合があるため、コントローラーのシンクロボタンでペアリング待機状態にしたうえで `joy2-cli` / `libjoy2` から直接スキャン・接続する。

---

## 6. Phase 1 実装ロードマップ（Step 1-1 〜 Step 1-4）

手元に **Joy-Con 2 (L) / (R) / Pro Controller 2 の全 3 機種** があるため、推測でビット配置を決め打ちせず、最初に最小の計測器を作って実機から仕様を確定させる進め方を採る。

| ステップ | 内容 | 完了の目安 |
|---|---|---|
| **Step 1-1** | **Cargo Workspace 構築 ＋ `joy2-cli scan` / `probe` 実装** | 実機 3 機種のアドバタイズ情報・全 GATT サービス/キャラクタリスティック UUID・通知レポートの生バイト列を `.jsonl` で採取し、`docs/protocol.md` を確定版に更新 |
| **Step 1-2** | **3 機種プロトコルデコーダ確定（`joy2-protocol`）** | 実機採取データからボタンビットマスク（SL/SR, C, GL/GR 含む）と 12-bit スティックデコードを確定し、`fixtures/` のリプレイ単体テストが全件パス |
| **Step 1-3** | **汎用入力処理エンジン（`joy2-input`）実装** | Orientation 軸変換、キャリブレーション、デッドゾーン、4/8 方向、ダイヤル回転、ジェスチャ、修飾同時押し、フェイルセーフを実装し、仮想クロック単体テストが全件パス |
| **Step 1-4** | **`libjoy2` 高レベル API & `joy2-cli monitor` 仕上げ** | `Joy2Manager`, `Controller`, 指数バックオフ再接続, Snapshot + EventStream を統合し、実機 3 機種での `monitor` デモ動作確認＆README/ドキュメント整備 |
