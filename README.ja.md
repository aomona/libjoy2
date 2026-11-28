[English](README.md) | **日本語**

# `libjoy2` — Joy-Con 2 (JoyCon2) / Switch 2 コントローラー向け Rust BLE ライブラリ

[![Crates.io](https://img.shields.io/crates/v/libjoy2.svg)](https://crates.io/crates/libjoy2)
[![Docs.rs](https://docs.rs/libjoy2/badge.svg)](https://docs.rs/libjoy2)
[![CI](https://github.com/aomona/libjoy2/actions/workflows/ci.yml/badge.svg)](https://github.com/aomona/libjoy2/actions/workflows/ci.yml)
[![License](https://img.shields.io/crates/l/libjoy2.svg)](LICENSE-MIT)

Nintendo Switch 2 の **Joy-Con 2**（**JoyCon2** (L) / (R)、ジョイコン2）および **Pro Controller 2** と Bluetooth Low Energy (BLE) で通信し、デスクトップ／クリエイティブツール（お絵描き左手デバイス等）やユーティリティ向けに統一された入力イベント、光学マウス・6 軸 IMU センサーデータ、HD 振動 2 などの出力制御を提供するクロスプラットフォーム Rust ライブラリ＆診断 CLI です。

> **免責・商標について**: 本プロジェクトは非公式のオープンソース実装であり、任天堂株式会社とは一切関係ありません。Nintendo Switch・Joy-Con・Pro Controller は任天堂株式会社の商標または登録商標です。

---

## 機能サマリーとハードウェア検証ステータス

| 機能カテゴリ | Joy-Con 2 (L) | Joy-Con 2 (R) | Pro Controller 2 | 実装・実機検証ステータス |
|---|---|---|---|---|
| **ボタン & 12-bit スティック** (`SL`/`SR`, `C`, `GL`/`GR` 含む) | 対応 | 対応 | 対応 | `[実機検証済み]` |
| **左手デバイス入力エンジン**（長押し・ダブルタップ・連打・修飾同時押し・ダイヤル回転・縦横持ち・切断フェイルセーフ） | 対応 | 対応 | 対応 | `[実機検証済み / 仮想クロックテスト済み]` |
| **光学マウスセンサー** (`dx, dy`, 接地/宙浮き判定, 軸ロック, 1D スライダー) | 対応 | 対応 | 非搭載 | `[実機検証済み]` |
| **6 軸 IMU**（加速度・ジャイロ物理単位、クォータニオン / オイラー角、リセンター、ひねり・シェイク検出） | 対応 | 対応 | 対応 | `[実機検証済み]` |
| **プレイヤー LED**（点灯・点滅パターン、`0x09 0x91`） | 対応 | 対応 | 対応 | `[実機検証済み]` |
| **HD 振動 2（プリセット & 連続生 LRA 波形）** | 対応 | 対応 | 対応 | プリセット `0x0A 0x91` `[実機検証済み]` / 連続生 LRA 波形 (`42B` + 自動停止リース API) `[実機検証済み (JC2 L/R 音楽再生確認)]` |
| **SPI Flash**（デバイス情報・本体/ボタン RGB 色・工場スティック校正読み出し `0x02 0x91`） | 対応 | 対応 | 対応 | `[実機検証済み]` |
| **複数台同時接続 & L+R 仮想ペア統合** (`ControllerHub`, `PairedJoyCon2`, クロスハンドコード, 片側切断フェイルセーフ) | 対応 | 対応 | 対応 | `[実機検証済み / モック結合テスト済み]` |
| **即時 BLE 検知接続 & ホストボンディング / ボタン起動再接続 (`0x15`)** | 対応 | 対応 | 対応 | `[実機検証済み]` |
| **NFC / amiibo (`nfc` feature)** | 非搭載 | 状態監視・汎用フレーム | 状態監視・汎用フレーム | `[プロトコル基盤実装済み / 実機 NFC 読み書きコマンド未確定]` |
| **3.5mm ヘッドセット音声 (`experimental-audio` feature)** | 非搭載 | 非搭載 | FW 2.0.0+ 入力対応 | **入力 (ジャック判定・48kHz Mono 20ms CBR Opus 録音) `[実機検証済み]`** / **出力側・TRRS 肉声 `[未検証]`** |

プロトコルのバイト配列や実機検証チェックリストの詳細は [docs/protocol.md](docs/protocol.md) を参照してください。

---

## クレート構成（Cargo Workspace）

| クレート | パス | 役割 |
|---|---|---|
| `joy2-protocol` | [crates/joy2-protocol](crates/joy2-protocol) | `tokio` / OS BLE 非依存の純粋プロトコル層（UUID・アドバタイズ識別・バイナリデコーダ・コマンドビルダー・SPI/NFC/Opus・`.jsonl` キャプチャ） |
| `joy2-input` | [crates/joy2-input](crates/joy2-input) | ランタイム非依存の汎用入力処理エンジン（スティック校正・デッドゾーン・ダイヤル・ジェスチャ・コード・光学マウススライダー・IMU 姿勢推定・フェイルセーフ） |
| `libjoy2` | [crates/libjoy2](crates/libjoy2) | `tokio` 非同期ランタイム、`Transport` トレイト、macOS ネイティブ `CoreBluetooth` / `btleplug` / `Mock` バックエンド、`Joy2Manager` / `Controller` / `ControllerHub` / `PairedJoyCon2` 公開ファサード |
| `joy2-cli` | [crates/joy2-cli](crates/joy2-cli) | スキャン・GATT ダンプ・`.jsonl` キャプチャ・ライブモニター・SPI Flash 参照・ペア接続・NFC/Audio プローブ用 CLI |

### `libjoy2` Cargo Feature Flags

| Feature | デフォルト | 説明 |
|---|---|---|
| `ble-corebluetooth` | **有効** | 単一シリアル dispatch queue で動作する macOS ネイティブ CoreBluetooth バックエンド（macOS の `DefaultTransport`） |
| `ble-btleplug` | **有効** | `btleplug` による Windows / Linux BLE バックエンド（macOS でもフォールバック比較用に利用可） |
| `serde` | 無効 | モデル・設定・プロファイル・キャプチャ型の `Serialize` / `Deserialize` |
| `mock` | 無効 | `ReplayTransport` / `MultiReplayTransport` を公開テスト API として有効化 |
| `nfc` | 無効 | NFC プロセッサ状態監視、`Ntag215Image` / `NdefRecord`、`Controller::nfc()` を有効化 |
| `experimental-audio` | 無効 | Pro Controller 2 ヘッドセットジャック検知・50B×2 Opus 再構成・`Controller::audio()` を有効化 |

---

## クイックスタート

### 依存関係（crates.io）

```bash
cargo add libjoy2
cargo add tokio --features full
```

または `Cargo.toml` に直接追記します（プロトコル層・入力処理エンジンだけを単独で使いたい場合は `joy2-protocol = "0.1"` / `joy2-input = "0.1"` も指定できます）：

```toml
[dependencies]
libjoy2 = "0.1"
tokio = { version = "1", features = ["full"] }
```

### 最小コード例（左手デバイス向けイベント購読）

```rust
use libjoy2::{
    Button, Buttons, ChordMode, ChordRule, ControllerConfig, ControllerEvent, InputEvent,
    Joy2Manager, Orientation, PlayerLedMask, ScanFilter,
};
use std::time::Duration;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let manager = Joy2Manager::new().await?;

    let config = ControllerConfig::default()
        .with_orientation(Orientation::Vertical)
        .with_all_sensors()
        // デスクトップ用途では、無操作時の自動スリープを防ぐため `.with_keepalive(...)` の設定を推奨します。
        .with_keepalive(PlayerLedMask::LED_1, Duration::from_secs(30))
        .with_chord_rule(ChordRule {
            id: 1,
            modifiers: Buttons::ZL,
            trigger: Button::DpadUp,
            mode: ChordMode::DelayedOnRelease,
        });

    let (target, controller, mut events) = manager
        .connect_first(ScanFilter::default(), Duration::from_secs(10), config)
        .await?;
    println!("Connected immediately to {} [{}]", target.id, controller.kind());
    let _ = controller.apply_factory_stick_calibration().await;

    while let Ok(ev) = events.recv().await {
        if let ControllerEvent::Input(InputEvent::ChordTriggered(chord)) = ev {
            println!("Chord triggered: rule#{}", chord.rule_id);
        }
    }
    Ok(())
}
```

### サンプルプログラムの実行

```bash
# 実機レスのモックリプレイ動作確認（修飾コード + 切断フェイルセーフ）
cargo run -p libjoy2 --no-default-features --features mock --example offline_replay

# 実機 1 台で左手デバイス動作確認（シンクロボタン長押し後に実行）
cargo run -p libjoy2 --example left_hand_device

# 実機 Joy-Con 2 (L)+(R) 同時ペア接続サンプル
cargo run -p libjoy2 --example paired_joycon
```

### `joy2-cli` 診断ツール

```bash
# crates.io からインストール
cargo install joy2-cli
```

リポジトリから直接試す場合は `joy2-cli` の代わりに `cargo run -p joy2-cli --` を使えます。

```bash
# スキャン・GATT プローブ・`.jsonl` 採取
joy2-cli scan
joy2-cli probe --subscribe-all --output captures/trace.jsonl --duration 10

# 工場出荷デバイス情報・RGB カラー・スティック校正参照
joy2-cli info

# ライブモニター（IMU・光学マウス 1D スライダー・工場校正・LED・振動確認）
joy2-cli monitor --factory-cal --sensors --mouse-slider --leds 0x01 --rumble-preset 0x03

# 一度だけホスト登録（次回から SYNC 不要・任意のボタン押下で再接続可能）
joy2-cli bond
joy2-cli bond --pair

# Joy-Con 2 (L)+(R) ペアモニター（--bond で接続時に自動登録も可能）
joy2-cli pair --sensors --factory-cal --leds 0x01 --double-tap-rumble

# Pro Controller 2 ヘッドセット音声 (.opus 録音) / NTAG215 ダンプ解析
joy2-cli audio --record-opus captures/mic.opus --duration 10
joy2-cli nfc --parse-dump path/to/tag.bin
```

---

## OS 別 Bluetooth セットアップ & 注意点

> **重要（全 OS 共通）: OS の Bluetooth 設定画面で事前にペアリングしないでください。**
> macOS / Windows のシステム設定から先にペアリングすると、Switch 2 コントローラーの独自 GATT サービス通信が不安定または接続不可になります。初回は **コントローラーのシンクロボタンを長押しして LED が点滅している状態** で `joy2-cli` / `libjoy2` から直接スキャン・接続してください。
>
> **次回から SYNC 長押し不要にするには（ホストボンディング / ボタン押下再接続）:**
> `joy2-cli bond`（ペア L+R は `--pair`）を初回だけ実行すると、コントローラーにこの PC の Bluetooth アドレスが登録され（macOS / Linux / Windows でローカル Bluetooth MAC を自動検出し、`--host-mac` での手動上書きも可）、以降は **A ボタンなど任意のボタンを押すだけ** で再接続待機に入りそのまま繋がります（Switch 2 本体に繋ぎ直した場合は上書きされるため、戻す際に再度 `bond` が必要です）。

- **macOS**:
  - 初回実行時に「システム設定 ＞ プライバシーとセキュリティ ＞ Bluetooth」で使用中のターミナルまたは IDE を許可する必要があります。
  - GUI アプリ (.app バンドル) に組み込む場合は `Info.plist` に `NSBluetoothAlwaysUsageDescription` が必須です。
  - CoreBluetooth の仕様上、最短 BLE 接続間隔に制限（実測約 30ms 前後）がある場合があります。
- **Windows 10 / 11**:
  - WinRT BLE バックエンドを使用します。Bluetooth が有効で、コントローラーが未ペアリングのシンクロ状態であることを確認してください（`joy2-cli bond` / `detect_local_bluetooth_address()` は PowerShell 経由でローカルアダプタの MAC を自動取得します）。
- **Linux**:
  - ビルド時に BlueZ D-Bus 開発ヘッダ（Debian / Ubuntu 系では `libdbus-1-dev` と `pkg-config`）が必要です。
  - BlueZ の権限設定および他デーモンとの干渉に注意してください。

---

## 開発・テスト用コマンド

```bash
# フォーマット・全テスト・feature 組み合わせチェック
cargo fmt --all -- --check
cargo test --workspace
cargo test --workspace --all-features

# feature 個別検証・Clippy・Rustdoc・パッケージ検証
cargo check -p libjoy2 --no-default-features --all-targets
cargo check -p libjoy2 --no-default-features --features nfc --all-targets
cargo check -p libjoy2 --no-default-features --features experimental-audio --all-targets
cargo clippy --workspace --all-targets --all-features -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps --all-features
cargo publish --workspace --dry-run
```

---

## ドキュメント

- API リファレンス（docs.rs）:
  - [`libjoy2`](https://docs.rs/libjoy2)
  - [`joy2-protocol`](https://docs.rs/joy2-protocol)
  - [`joy2-input`](https://docs.rs/joy2-input)
- 要件定義書: [docs/requirements.md](docs/requirements.md)
- アーキテクチャ設計書: [docs/architecture.md](docs/architecture.md)
- BLE GATT プロトコル仕様 & 実機検証チェックリスト: [docs/protocol.md](docs/protocol.md)

---

## ライセンス

Dual-licensed under either of:

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT License ([LICENSE-MIT](LICENSE-MIT))

at your option.
