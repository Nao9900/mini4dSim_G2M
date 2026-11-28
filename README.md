# mini4dSim（Genesis × MATLAB / Simulink ミニ四駆シミュレータ）

Windows 上で物理エンジン **Genesis** と **MATLAB / Simulink** を **1:1 ロックステップ時刻同期（TCP_NODELAY）＋実時間ペーシング** で連成させる、ミニ四駆シミュレーション環境です。

- **Phase 1（足掛かりモデル）**: 4輪シンプルカート（左右差動・S字旋回）＋再利用可能な Simulink カスタムライブラリ (`mini4dSim_lib.slx`)
- **Phase 2（ミニ四駆モデル）**:
  - **車体**: タミヤ **MA シャーシ**（ホイールベース 80 mm、φ26 mm 4WD タイヤ、φ19 mm ガイドローラー×4、全幅 104 mm）
  - **コース**: タミヤ **オーバルホームサーキット 立体レーンチェンジタイプ（94893）** 取り込み済み 3D CAD モデル（屋根なし立体 LC ＋精密コリジョン）
  - **制御・電装モデル**: [`keimyojizai/mini4wd-motor-driver`](https://github.com/keimyojizai/mini4wd-motor-driver/) ＋ **Seeed Studio XIAO MG24 Sense** 相当（正転専用 PWM ＋ Pch MOSFET ショートブレーキ ＋ 6軸 IMU センサ出力）

---

## 1. 動作要件

| 項目 | 要件・推奨 |
| :--- | :--- |
| **OS** | Windows 10 / 11 (64-bit) |
| **GPU / PyTorch 構成** | お使いの PC 環境に合わせて以下の 3 種類から選択できます：<br>• **`cu128`**: NVIDIA **RTX 50 シリーズ**（Blackwell）またはドライバ **570 以上**<br>• **`cu126`**: NVIDIA **RTX 20 / 30 / 40 シリーズ**等でドライバ **560〜569**<br>• **`cpu`**: NVIDIA GPU なし PC（Intel/AMD 内蔵 GPU 含む、ダウンロード小・起動時は `--backend cpu` 指定） |
| **MATLAB / Simulink** | MATLAB / Simulink R2022b 以降（標準 `tcpclient` 使用のため追加通信ツールボックス不要。R2025b でビルド済み） |

---

## 2. 初回環境構築手順（バッチ自動 ／ 完全手動）

まず本アーカイブを、**日本語・全角文字やスペースを含まない短いパス**（例：`C:\mini4dSim`）へ展開してください。

### 事前準備：お使いの PC の GPU とドライバを確認する
PowerShell またはコマンドプロンプトで以下を実行します：

```powershell
nvidia-smi
```

- コマンドが見つからない／エラーになる場合 → **`cpu`** を選択
- GPU 名が `RTX 50xx`、または右上の `Driver Version` が `570.xx` 以上 → **`cu128`** を選択
- `Driver Version` が `560.xx 〜 569.xx` → **`cu126`** を選択（ドライバを最新に更新すれば `cu128` も可）

---

### 方法 A：バッチファイルで自動判別・構築する（一番簡単）

1. PowerShell でパッケージマネージャ `uv` をインストール（未導入の場合のみ）：
   ```powershell
   powershell -ExecutionPolicy ByPass -c "irm https://astral.sh/uv/install.ps1 | iex"
   ```
   インストール後、PowerShell を一度閉じて開き直してください。
2. 展開したフォルダの **`setup_env.bat`** をダブルクリックします（`nvidia-smi` を自動判別して `cpu` / `cu126` / `cu128` を選び、`uv sync` を実行します）。
   - 明示的に指定したい場合：`setup_env.bat cu128` / `setup_env.bat cu126` / `setup_env.bat cpu`

---

### 方法 B：`uv` を使ってコマンドで手動構築する（バッチが動かない場合）

バッチ実行が会社ポリシー等でブロックされる場合は、PowerShell で以下の手順を手動実行してください。

1. `uv` を導入（未導入の場合）：
   ```powershell
   powershell -ExecutionPolicy ByPass -c "irm https://astral.sh/uv/install.ps1 | iex"
   ```
   （※プロキシ環境や実行ポリシーで止まる場合は `winget install --id=astral-sh.uv -e` または `pip install uv` でも導入できます）
2. PowerShell を開き直し、展開フォルダへ移動してお使いの環境に応じたプロファイルを 1 つだけ同期します：
   ```powershell
   cd C:\mini4dSim

   # ▼ 以下のいずれか 1 つを実行
   uv sync --extra cu128   # RTX 50系 または ドライバ 570以上
   uv sync --extra cu126   # RTX 20/30/40系 (ドライバ 560〜569)
   uv sync --extra cpu     # NVIDIA GPU なし環境 (約200MBで軽量)
   ```
3. 動作確認：
   ```powershell
   .venv\Scripts\python.exe -c "import torch, genesis as gs; print('torch:', torch.__version__, 'cuda:', torch.cuda.is_available()); print('genesis:', gs.__version__)"
   ```

---

### 方法 C：`uv` を使わずに Python 標準 `venv` + `pip` で完全手動構築する

`uv` 自体が導入できない環境では、Python 公式インストーラ（**Python 3.12 系**）と `pip` で構築できます。

1. [python.org](https://www.python.org/downloads/) 等から **Python 3.12.x（64-bit）** をインストールします（`genesis-world` は Python `3.10〜3.13` 対応、Python `3.14` 以降は非対応）。
2. PowerShell で展開フォルダに移動し、仮想環境を作成・有効化します：
   ```powershell
   cd C:\mini4dSim
   py -3.12 -m venv .venv
   .\.venv\Scripts\Activate.ps1
   python -m pip install --upgrade pip
   ```
   （※`Activate.ps1` が実行ポリシーで弾かれる場合は cmd で `.venv\Scripts\activate.bat` を実行してください）
3. 環境に合った PyTorch をインストールします（**いずれか 1 つ**）：
   ```powershell
   # cu128 (RTX 50系 / ドライバ 570以上)
   pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu128

   # cu126 (RTX 20/30/40系 / ドライバ 560〜569)
   pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu126

   # cpu (NVIDIA GPU なし)
   pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cpu
   ```
4. 本パッケージおよび `genesis-world` 等をインストールします：
   ```powershell
   pip install -e .
   ```
5. 動作確認：
   ```powershell
   .venv\Scripts\python.exe -c "import torch, genesis as gs; print('torch:', torch.__version__, 'cuda:', torch.cuda.is_available()); print('genesis:', gs.__version__)"
   ```

---

### Step 4（MATLAB が R2025b 以外の場合のみ）：Simulink モデルを再生成する
同梱の `.slx` は MATLAB R2025b で保存されています。**R2024b 以前など別バージョンの MATLAB で開く場合**は、MATLAB のカレントフォルダを展開先（例：`C:\mini4dSim`）にしたうえで以下を 1 回実行してください：

```matlab
run('matlab/rebuild_all_models.m')
```

---

## 3. 基本的な使い方（Phase 2：ミニ四駆シミュレータ）

> **重要**: `uv run` を引数なしで使うと指定した `--extra`（CUDA 版 PyTorch 等）が書き換わるのを防ぐため、起動には **`start_mini4wd.bat`**、**`.venv\Scripts\python.exe`**、または **`uv run --no-sync python`** を使用してください。

### ① Genesis ミニ四駆サーバを起動する
**`start_mini4wd.bat`** をダブルクリックするか、PowerShell で以下を実行します：

```powershell
cd C:\mini4dSim

# GPU 環境の場合
.venv\Scripts\python.exe scripts\run_mini4wd_server.py --viewer --port 5556

# CPU のみ環境の場合
.venv\Scripts\python.exe scripts\run_mini4wd_server.py --viewer --port 5556 --backend cpu
```

数秒〜十数秒後に 3D ビューアが開き、ターミナルに **`READY 127.0.0.1:5556`** と表示されれば待機完了です。

#### 主な起動オプション
| オプション | 既定値 | 説明 |
| :--- | :--- | :--- |
| `--viewer` / `--headless` | `--viewer` | 3D 追従カメラビューアの表示／非表示 |
| `--backend cuda\|cpu` | `cuda` | GPU 計算（CUDA）または CPU 計算 |
| `--motor normal\|torque_tuned\|light_dash\|hyper_dash` | `torque_tuned` | モーター特性プリセットの切替 |
| `--course cad\|procedural` | `cad` | CAD コース（既定）またはプロシージャルコース |
| `--port` | `5556` | 待受 TCP ポート番号 |

### ② MATLAB / Simulink でモデルを開いて実行する
1. MATLAB のカレントフォルダを展開先（例：`C:\mini4dSim`）に変更します。
2. コマンドウィンドウで以下を実行します：

```matlab
run('matlab/setup_path.m')
open_system('mini4wd_control')
```

3. Simulink ツールバーの **実行（Run）** ボタンを押すと、12 秒間のシミュレーションが始まります。
   - Genesis 3D ビューア上で、追従カメラ越しにミニ四駆が **外レーン → 立体 LC 上段 → 内レーン → 立体 LC 下段 → 外レーン** を走行します。
   - **停止（Stop）** 後に再度 **実行（Run）** を押すと、Genesis サーバを再起動せずにスタート地点から自動でやり直せます。

### 確認できる Scope
- **`IMU Scope`**: 横加速度 `ay`・ピッチ角速度 `gy`・ヨー角速度 `gz`（コーナー・LC 坂での反応を確認）
- **`Control & Speed Scope`**: `pwm_duty`・`brake_en`・車輪速度 `wheel_speed`
- **`Sync Diagnostics Scope`**: `time_error`（ロックステップ時刻誤差＝通常 `0`）・1 ステップ処理時間 `step_time_ms`・`overrun`

> **💡 動きの見た目がカクついて見える場合**: 物理演算と時刻同期は Genesis 側で厳密に計算されています（`time_error = 0`）。バッチ検証等で最速実行したい場合は、`RealTimeSyncPacer` ブロックの `EnablePacing` をオフにしてください。

---

## 4. 応用：高速コースアウト検証（屋根なし立体 LC）

本シミュレータの立体 LC には飛び出し防止屋根がありません。高出力モーターで減速せずに突入させたとき、コースアウトするかを検証できます。

1. PowerShell で **`hyper_dash`** モーターを指定して起動します：

```powershell
cd C:\mini4dSim
.venv\Scripts\python.exe scripts\run_mini4wd_server.py --viewer --port 5556 --motor hyper_dash
```

2. MATLAB コマンドウィンドウで以下を実行し、PWM 全開・ショートブレーキ無効に設定してから Simulink の **実行（Run）** を押します：

```matlab
run('matlab/setup_path.m')
open_system('mini4wd_control')

set_param('mini4wd_control/Const_Cruise',   'Value', '1.0');
set_param('mini4wd_control/Const_Corner',   'Value', '1.0');
set_param('mini4wd_control/Const_Slope',    'Value', '1.0');
set_param('mini4wd_control/Const_BrakePwm', 'Value', '1.0');
set_param('mini4wd_control/IsLcFast',       'const', '999');
```

#### 元の IMU 自動減速・ショートブレーキ制御に戻すコマンド
```matlab
set_param('mini4wd_control/Const_Cruise',   'Value', '0.72');
set_param('mini4wd_control/Const_Corner',   'Value', '0.55');
set_param('mini4wd_control/Const_Slope',    'Value', '0.50');
set_param('mini4wd_control/Const_BrakePwm', 'Value', '0.0');
set_param('mini4wd_control/IsLcFast',       'const', '2.0');
```

---

## 5. カスタムブロック（`mini4dSim_lib.slx`）の再利用

`run('matlab/setup_path.m')` を実行した状態で `open_system('mini4dSim_lib')`（または Simulink ライブラリブラウザの `Mini4dSim Custom Blocks`）を開くと、以下のカスタムブロックを自分の制御モデルへドラッグ＆ドロップして使い回せます。

| ブロック名 | 入力ポート | 出力ポート | 役割 |
| :--- | :--- | :--- | :--- |
| **`Mini4wdTcpBridge`** | `pwm_duty` (0..1)<br>`brake_en` (0/1) | `sim_time`, `imu_acc` (3x1), `imu_gyro` (3x1), `v_batt`, `motor_rpm`, `wheel_speed`, `pos` (3x1), `rpy` (3x1) | ミニ四駆用 1:1 ロックステップ通信（非直達・代数ループなし・既定ポート `5556`） |
| **`RealTimeSyncPacer`** | `ext_sim_time` | `time_error`, `step_time_ms`, `overrun` | 外部物理時刻との同期誤差監視＋実時間ペーシング（`EnablePacing` / `PacingRate`） |
| **`GenesisTcpBridge`** | `cmd_left`, `cmd_right` | `sim_time`, `pos_x`, `pos_y`, `pos_z`, `yaw`, `vel_x`, `vel_y`, `yaw_rate` | Phase 1 カート用ロックステップ通信（既定ポート `5555`） |

---

## 6. Phase 1（シンプルカート制御）の実行方法

```powershell
# PowerShell
cd C:\mini4dSim
.venv\Scripts\python.exe scripts\run_cart_server.py --viewer --port 5555
```

```matlab
% MATLAB
run('matlab/setup_path.m')
open_system('cart_control')
```

---

## 7. 自動テストの実行

```powershell
# Python 単体・物理結合テスト (CPU 環境の場合は一部 CUDA テストをスキップ)
cd C:\mini4dSim
.venv\Scripts\python.exe -m pytest -v -s
```

Simulink を含めた自動 E2E テストを実行する場合は、別ターミナルで `--headless` サーバを起動した状態で MATLAB から実行します：

```powershell
# ターミナル 1
.venv\Scripts\python.exe scripts\run_mini4wd_server.py --headless --port 5556
```

```powershell
# ターミナル 2
matlab -batch "run('matlab/tests/run_mini4wd_e2e_test.m')"
```

---

## 8. フォルダ構成

```text
mini4dSim/
├── setup_env.bat                         # GPU 自動判別つき Python 環境構築スクリプト
├── start_mini4wd.bat                     # ミニ四駆サーバ簡単起動バッチ
├── pyproject.toml / uv.lock              # Python 3.12 + PyTorch (cpu/cu126/cu128) + Genesis 定義
├── assets/
│   ├── mini4wd_ma.urdf                   # MA シャーシ (4WDタイヤ + ガイドローラー4個)
│   ├── simple_cart.urdf                  # Phase 1 4輪カート
│   └── courses/
│       ├── oval_home_cad.obj / .mtl      # Blender CAD 94893 コース (表示用)
│       ├── oval_home_cad_floor_col.urdf  # CAD 路面・LC コリジョン
│       └── oval_home_cad_walls_col.urdf  # CAD 壁・仕切りコリジョン
├── src/mini4dsim/
│   ├── assets_gen/                       # CAD インポータ & プロシージャルコース生成
│   ├── bridge/                           # TCP_NODELAY ロックステップ通信層 (将来 ROS 2 差し替え可)
│   └── sim/                              # モーター/ブレーキモデル・Genesis 物理コア
├── scripts/
│   ├── run_mini4wd_server.py             # Phase 2 ミニ四駆サーバ CLI
│   └── run_cart_server.py                # Phase 1 カートサーバ CLI
├── matlab/
│   ├── setup_path.m                      # パス設定
│   ├── rebuild_all_models.m              # 全 .slx 一括再生成スクリプト
│   ├── blocks/                           # 再利用可能 matlab.System カスタムブロック
│   ├── lib/                              # mini4dSim_lib.slx & slblocks.m
│   ├── models/                           # build_mini4wd_model.m / build_cart_model.m / .slx
│   └── tests/                            # run_mini4wd_e2e_test.m / run_e2e_test.m
└── tests/                                # pytest 単体・結合テスト
```

---

## 9. トラブルシューティング

- **Simulink が `接続できません / Timeout` エラーになる**
  - 先に PowerShell で `run_mini4wd_server.py` を起動し、`READY 127.0.0.1:5556` が表示されてから Simulink を実行してください。
  - Windows Defender ファイアウォールで Python / MATLAB のローカル通信許可を求められた場合は許可してください。
- **MATLAB で `.slx` を開くとバージョン警告やエラーが出る**
  - MATLAB 上で `run('matlab/rebuild_all_models.m')` を実行して `.slx` を再生成してください。
- **間違えて `uv run` を引数なしで実行して CUDA が動かなくなった**
  - `uv sync --extra cu128`（または `cu126`）を再実行すれば元に戻ります。
- **`No kernel image is available`（RTX 50 シリーズ GPU の場合）**
  - 最新の NVIDIA ドライバ（570 以上 / CUDA 12.8 対応）へ更新したうえで `uv sync --extra cu128` を実行してください。
- **GPU がない環境やノート PC で OpenGL / CUDA エラーが出る**
  - `--backend cpu` を指定して起動してください。

---

## 10. クレジット・著作権表示（Credits & Third-Party Notices）

- **3D コースモデル（`assets/courses/oval_home_cad.obj` / `.mtl` および派生コリジョン）**
  - 作品名：ミニ四駆 オーバルホームサーキット3Dモデル
  - 制作者：ぜる 氏
  - 配布元：ニコニ立体 ([https://3d.nicovideo.jp/works/td86890](https://3d.nicovideo.jp/works/td86890), `td86890`)
  - 物理シミュレータ用に座標変換・三角面化・コリジョン抽出を行って利用しています。
- **参考ハードウェア仕様**：[`keimyojizai/mini4wd-motor-driver`](https://github.com/keimyojizai/mini4wd-motor-driver/)
- **商標注記**：「ミニ四駆」「オーバルホームサーキット」「MA シャーシ」等は株式会社タミヤの登録商標・製品です。詳細は [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) をご覧ください。
