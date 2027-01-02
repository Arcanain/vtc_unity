# vtc_unity (ROS 2 Humble 対応版)

[![vtc_unity](.image/vtc.gif)](https://youtu.be/iVK--llmc00)
![kashiwanoha](.image/kashiwanoha.gif)

つくばチャレンジの環境を Unity 上で再現したシミュレータです。

本リポジトリは [Field-Robotics-Japan/vtc_unity](https://github.com/Field-Robotics-Japan/vtc_unity) の派生版で、
**ROS 2 Humble で動作させるための修正と、2D LiDAR / GNSS センサーの追加**を行っています。

オリジナルの [Virtual Tsukuba Challenge (Unreal Engine 版)](https://github.com/furo-org/VTC) は [fuRo](https://www.furo.org/) によって開発されました。

利用している上流パッケージ:

- [vtc_world_unity](https://github.com/Field-Robotics-Japan/vtc_world_unity) : つくばチャレンジの環境モデル
- [kashiwanoha_world_unity](https://github.com/Field-Robotics-Japan/kashiwanoha_world_unity) : 柏の葉キャンパスの環境モデル
- [unit04_unity](https://github.com/Field-Robotics-Japan/unit04_unity) : ロボット (unit04) モデル
- [sensors_unity](https://github.com/Field-Robotics-Japan/sensors_unity) : センサーモデル

---

## 動作環境

以下のバージョンで動作を確認しています。

| 項目 | バージョン |
|---|---|
| OS | Ubuntu 22.04.5 LTS |
| ROS | ROS 2 Humble Hawksbill |
| Unity Editor | **2021.3.45f1** |
| Git LFS | 3.0.2 |

### 必要な ROS 2 パッケージ

| パッケージ | 確認バージョン | 用途 |
|---|---|---|
| `ros-humble-rosbridge-suite` | 2.0.0 | Unity との WebSocket 通信 |
| `ros-humble-velodyne-msgs` | 2.5.1 | Velodyne パケット型 |
| `ros-humble-velodyne-pointcloud` | 2.5.1 | パケット → 点群 変換 |
| `ros-humble-tf2-ros` | 0.25.12 | 静的 TF の配信 |
| `ros-humble-rviz2` | 11.2.16 | 可視化 |
| `ros-humble-teleop-twist-keyboard` | 2.4.0 | キーボード操作 |

```bash
sudo apt install ros-humble-rosbridge-suite ros-humble-velodyne \
                 ros-humble-tf2-ros ros-humble-rviz2 ros-humble-teleop-twist-keyboard
```

> **注意**: 上流の README は ROS 1 (`roslaunch`, `rosbridge_websocket.launch`) を前提としています。
> 本リポジトリでは ROS 2 用の手順に置き換わっています。

---

## 本リポジトリでの変更点

### 0. 実機寸法のロボット (`arcanain_robot`)

`VirtualTsukubaChallenge.unity` では、unit04 の代わりに実機の寸法に合わせた `arcanain_robot` を使います
（unit04 は無効化してシーンに残しています）。形状は [arumi_chan_cad](https://github.com/Arcanain/arumi_chan_cad) を参考にしています。

| トピック | 向き | 内容 |
|---|---|---|
| `/cmd_vel` | 購読 | 0.5 秒途絶えると停止 |
| `/odrive_odom` | 配信 20 Hz | 車輪の回転から計算。実機と同じ直径 0.215 m を仮定するため約 1.2 % 長く出る。旋回角は実機に合わせて約 1.9 % 多い |
| `/sim/ground_truth` | 配信 20 Hz | 真値。**評価専用** |
| `/scan`、`/ublox_gps_node/fix`、`/imu` | 配信 | センサー |

センサーの誤差は、静止中と旋回中の実機の記録（2026年11月）に合わせています。Inspector で変えられ、0 にすると誤差なしになります。

| 場所 | 項目 | 値 | 内容 |
|---|---|---|---|
| `LrfScanPublisher` | `NoiseSigma`、`NoiseSigmaPerMeter` | 0.002、0.0004 | 距離のばらつき（15 m で 8 mm） |
| | `MeasuredRangeMax`、`DropoutRate` | 55、0.01 | 届く距離 [m]、ランダムに消える点の割合 |
| `GnssPublisher` | `RtkFixedSampleSigma` | 0.004 | 1回ごとの雑音 [m] |
| | `RtkFixedDriftSigma` | 0.004 | ゆっくり動くずれ [m]。**建物の近くを試すときは 0.04** |
| `DiffDriveController` | `CommandDelaySeconds` | 0.14 | 指令が効き始めるまでの追加の遅れ [秒] |
| `WheelOdometryPublisher` | `TurnErrorMean`、`TurnErrorSigma` | 0.007、0.01 | 旋回角の回りすぎと、そのばらつき |

```bash
ros2 launch ros2/launch/arcanain_robot_tf.launch.xml                  # TF
ros2 launch ros2/launch/arcanain_robot_tf.launch.xml laser_tf:=false  # emcl2_origin.py と一緒に使うとき
```

寸法や重さを変えるときは `Assets/arcanain_robot/Editor/ArcanainRobotBuilder.cs` の値を直し、
Unity のメニュー **Arcanain → Rebuild robot prefab** を実行します。

### 1. ROS 2 対応 (`header.seq` 問題の解消)

本プロジェクトの Unity 側通信は **ROS# (RosSharp)** が担っており、ROS 1 形式のヘッダを送信します。
ROS 1 の `std_msgs/Header` には `seq` フィールドがありますが、**ROS 2 には存在しません**。
そのため rosbridge がヘッダ付きメッセージを全て拒否し、以下のエラーで**センサーデータが一切流れませんでした**。

```
[ERROR] [rosbridge_websocket]: [id: /imu] publish:
        Message type sensor_msgs/Imu does not have a field header.seq
```

対策として、**`seq` のみを無視する** rosbridge のパッチを用意しました (`ros2/setup_rosbridge_patch.sh`)。
`seq` 以外の未知フィールドは従来どおりエラーになるため、他の不具合を隠すことはありません。
`/opt/ros` は変更せず、パッチ済みコピーを `PYTHONPATH` で優先させる方式です。

なお、タイムスタンプ形式 (`secs`/`nsecs` ↔ `sec`/`nanosec`) は rosbridge 側が変換に対応済みのため問題になりません。
ただし **タイムスタンプは rosbridge の受信時刻で上書き**されます。

### 2. 2D LiDAR の追加

`Assets/unit04_unity/Scripts/LiDAR/LrfScanPublisher.cs` を新規追加し、
`front_lrf_link` / `rear_lrf_link` に取り付けました。`sensor_msgs/LaserScan` を配信します。

**前方は実機 (RPLIDAR S2 / `sllidar_ros2`) の出力形式に合わせてあります。**
トピック名・`frame_id`・視野角・点数・未計測値の表現まで実測値に揃えているため、
**実機の LiDAR ノードとそのまま差し替えられます**。

| 項目 | 前方 (`/scan`) | 後方 (`/rear_lrf/scan`) |
|---|---|---|
| `frame_id` | `laser` | `rear_lrf_link` |
| 視野角 | 360° (−180〜+180) | 同左（既定値を継承） |
| 点数 | 3240 | 同左 |
| 角度分解能 | 0.1111° | 同左 |
| `range_min` / `range_max` | 0.05 / 30.0 m | 同左 |
| レート | 10 Hz | 同左 |
| 未計測値 | `inf` | 同左 |
| `intensities` | 有効点 47.0 / 無効点 0.0 | 同左 |

#### 実機実測値との対応

実走行ログ (2026-09-14、`/scan` 229 件 / 22.9 秒) を解析し、既定値をこれに合わせています。
`angle_increment` は実機も `(angle_max - angle_min) / (点数 - 1)` で算出しており、
`time_increment` は `scan_time / 点数` (3.065e-5 s) で一致することを確認しました。

`intensities` は実機では**完全な二値**でした (97,200 点を調査、例外なし)。
RPLIDAR S2 のドライバが品質値を固定で返すためで、有効点 47.0・無効点 0.0 をそのまま再現しています。

#### 未計測値と JSON の制約

実機は未計測のレイを `inf` で表します。ただし `Infinity` は標準 JSON ではないため、
ROS# が既定で出力する文字列 `"Infinity"` は rosbridge に弾かれます
(`TypeError: must be real number, not str`)。

そこで `Assets/unit04_unity/Scripts/RosSharpJsonSettings.cs` を追加し、
Newtonsoft の `FloatFormatHandling` を `Symbol` に設定してシンボルとして出力させています。
rosbridge 側は Python の json で解析するためこれを受理します。

この設定が効かない環境では、Inspector の **`UseInfinityForInvalid` を外す**と
従来どおり `range_max + 1` を返します (ROS 仕様上も無効値として扱われます)。

> ROS# 付属の `LaserScanPublisher` + `LaserScanReader` も存在しますが、そちらは未計測のレイを `0` のままにし、
> `samples` と `angle_increment` を手動で整合させる必要があるため、別実装としています。

#### 実機との既知の差異

- **取り付け位置**: 実機は `base_link` → `laser` を (0, 0, 0.2) と簡略化していますが、
  本シミュレータは prefab の実寸 (x 0.2215 m, z 0.0468 m) を使っています。
- **後方 LiDAR**: 実機には存在しません。前方が 360° をカバーするため冗長です。
  負荷が気になる場合は無効化してください (「センサーの有効 / 無効を切り替える」節を参照)。

### 3. GNSS (RTK) の追加

`Assets/unit04_unity/Scripts/GNSS/GnssPublisher.cs` を新規追加し、`gps_link` に取り付けました。
`sensor_msgs/NavSatFix` を `/ublox_gps_node/fix` に配信します。

**実機 (u-blox) の実走行データに合わせてあります。** トピック名・`frame_id`・`status` の割り当て・
精度のいずれも実測値に揃えているため、**実機の GNSS ノードとそのまま差し替えられます**。

| モード | `status` | 水平σ | 垂直σ | 想定状況 |
|---|---|---|---|---|
| `RtkFixed` (既定) | **2** (GBAS) | 0.014 m | 0.017 m | 上空が開けた場所 |
| `RtkFloat` | **0** (FIX) | 0.188 m | 0.207 m | 樹木・建物の近く |
| `Single` | 0 (FIX) | 1.50 m | 3.00 m | 補正データ途絶 |
| `NoFix` | -1 | - | - | 測位不能 |

`status` の割り当ては u-blox ドライバの実装
(`ublox_gps/include/ublox_gps/ublox_firmware7plus.hpp`) に従っています。
**`STATUS_GBAS_FIX` (2) は搬送波位相が Fix したときのみ**で、RTK Float は単独測位と同じ
`STATUS_FIX` (0) になります。Float と Single の区別は共分散で表現されます。

Inspector から**実行中でも**モードを切り替えられます。

#### 実機実測値との対応

つくばでの実走行ログ (2024-10-26、`/ublox_gps_node/fix` 2376 件 / 522 秒) を解析した結果です。
上表の既定σはこの中央値を採用しています。

| 状態 | 割合 | σ_h 中央値 | σ_h 範囲 |
|---|---|---|---|
| RTK Fixed (status 2) | 70.0 % | 1.40 cm | 1.40 – 5.70 cm |
| RTK Float (status 0) | 30.0 % | 18.80 cm | 4.10 – 237.10 cm |

**実環境では 30 % の時間で RTK が外れ、約 87 秒に 1 回状態が遷移していました。**
既定の `RtkFixed` 固定は楽観的なので、自己位置推定の評価では `RtkFloat` に切り替えた
条件でも確認することを推奨します。

#### 座標変換

Unity 座標から WGS84 の緯度経度への変換は、原点まわりの平面近似 (楕円体の曲率半径を使用) で行います。

- `ForwardBearing` : Unity の +z が向く方位 [deg] (北から時計回り)。つくばのシーンは **+z がほぼ南、+x がほぼ西**で、
  既定値は 181.54 です。
- `OriginLatitude` / `OriginLongitude` : Unity 原点 (0,0,0) に対応する実座標。市役所の柱を公開点群
  (JGD2024) に合わせて求め、航空写真に重ねて確認した値です。測量値ではありません。
- 上の3つは再生を始めたときに読み込みます。`KashiwaNoHa.unity` の向きと原点は未設定で、つくばの値のままです。
- `OriginAltitude` : 既定 40.0。シーンの Y 軸が実標高 (m) を持つため、
  つくば周辺のジオイド高を加算して **WGS84 楕円体高** (u-blox が出力する基準) に合わせています。
  実測の 66.09 m に対しシミュレータは 65.72 m で、0.4 m 差で一致することを確認済みです。

#### 実機との既知の差異

- **原点座標**: 実走行ログの開始点 (36.0829026 / 140.0769908) と `VirtualTsukubaChallenge.unity` の
  ロボット初期位置は約 20 m 離れています。点群は JGD2024 なので、実機の測位とは基準の時期の違いによるずれもあります。
- **アンテナオフセット**: 実機は `base_link` → `gps` を並進ゼロで定義していますが、
  本シミュレータは prefab の実寸 (x -0.062 m, z 0.421 m) を使っています。
- **共分散**: 実機は毎メッセージ連続的に変化しますが、シミュレータはモードごとの固定値です。

### 4. `gps_link` の有効化

`unit04.prefab` の `gps_link` は `m_IsActive: 0` (無効) だったため `Start()` が呼ばれず、
GNSS が advertise されませんでした。有効化しています (質量 0.25 kg・重力無効・FixedJoint 固定のため挙動への影響はありません)。

### 5. 静的 TF の追加

Unity 側は TF を配信しないため、rviz2 が全センサーのメッセージを破棄していました
(`Message Filter dropping message ... queue is full`)。
prefab から実際のリンク位置を読み取り、静的 TF として配信する launch を追加しています (`ros2/launch/unit04_tf.launch.xml`)。

---

## セットアップ

### 1. クローン (Git LFS 必須)

テクスチャとモデルは Git LFS で管理されています。**LFS を入れずに clone すると、テクスチャが
ポインタファイルのままになり、環境が白黒で表示されます。**

```bash
sudo apt install git-lfs
git lfs install
git clone <this-repository>
cd vtc_unity
git lfs pull          # 約 840 MB
```

既に clone 済みで白黒になっている場合:

```bash
git lfs pull
rm -rf Library/       # インポート結果のキャッシュを破棄 (再インポートに 10-20 分)
```

`Library/` は生成物なので削除して問題ありません。

### 2. Unity Editor のインストール

Unity Hub から **2021.3.45f1** をインストールします。

```bash
# Unity Hub (未導入の場合)
sudo apt install unityhub
```

Unity Hub でプロジェクト (`vtc_unity` ディレクトリ) を開きます。初回のインポートには時間がかかります。

### 3. rosbridge のパッチ適用 (初回のみ)

```bash
source /opt/ros/humble/setup.bash
./ros2/setup_rosbridge_patch.sh
```

`ros2/rosbridge_patched/` にパッチ済みの `rosbridge_library` が生成されます (Git 管理外)。

---

## 実行手順

### 1. rosbridge を起動 (端末 1)

```bash
cd ~/vtc_unity
./ros2/run_rosbridge.sh
```

> **必ずこのスクリプトを使ってください。** 素の `ros2 launch rosbridge_server rosbridge_websocket_launch.xml`
> で起動すると `header.seq` エラーで全センサーが止まります。

### 2. Unity で Play

`Assets/vtc_unity/Scenes/VirtualTsukubaChallenge.unity` を開き、▶ を押します。
(柏の葉キャンパスは `Assets/vtc_unity/Scenes/KashiwaNoHa.unity`)
市役所の屋根下区間は、別に作るシーンを使います。作り方は [tools/city_hall/README.md](tools/city_hall/README.md)。

> rosbridge を再起動した場合は、**Unity の Play を停止 → 再開**してください。ROS# は自動再接続しません。

接続確認:

```bash
ros2 topic echo /client_count --once   # 1 以上なら接続済み
```

### 3. 静的 TF を起動 (端末 2)

`arcanain_robot`（つくばのシーン）では `arcanain_robot_tf.launch.xml` を、unit04 では次を使います。

```bash
ros2 launch ros2/launch/unit04_tf.launch.xml
```

### 4. 点群への変換 (端末 3、Velodyne を使う場合)

Unity が配信するのは生パケットなので、変換ノードが必要です。

```bash
ros2 launch velodyne_pointcloud velodyne_transform_node-VLP16-launch.py
```

### 5. ロボットの操作 (端末 4)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r /cmd_vel:=/diff_drive_controller/cmd_vel
```

unit04 では**リマップが必須です** (`/cmd_vel` を購読していません)。`arcanain_robot` では不要です。

### 6. 実機と同じノードで自律走行 (`arcanain_robot`)

歩道の約 50 m を、実機と同じ emcl2 と pure pursuit で走ります。Unity と rosbridge を起動してから実行します。
実機のワークスペースのビルドが必要です。`arcanain_robot_tf.launch.xml` は中で起動するので、別に起動しません。

```bash
source ~/ros2_ws_dev/install/setup.bash
ros2 launch ros2/launch/walkway_autorun.launch.py            # 端末 2
ros2 run decision_controller decision_control_node           # 端末 3（スペースキーで停止・再開）
```

真値と比べて誤差を記録しながら、自動で繰り返すこともできます。

```bash
ros2/tools/run_trials.sh 5 ~/sim_results/walkway             # 5 回。結果は CSV
ros2/tools/return_to_start.py                                # スタート地点へ戻すだけ
```

pure pursuit はゴールの 0.1 m 以内に入らないと止まらず、周りを回り続けます。評価はゴールを通過した時点で終わります。

別の場所の地図と経路は、`/scan` と `/sim/ground_truth` の rosbag から作れます。
地図の原点は `ros2/maps/*_origin.yaml` に書きます。

```bash
ros2/tools/make_map.py <bag> <origin.yaml> <地図の名前> <経路.csv>
```

### 7. 可視化

```bash
rviz2
```

**Fixed Frame は `base_footprint`** に設定してください。

---

## トピック一覧

| 方向 | トピック | 型 | frame_id |
|---|---|---|---|
| ROS → Unity | `/diff_drive_controller/cmd_vel` | `geometry_msgs/Twist` | - |
| Unity → ROS | `velodyne_packets` | `velodyne_msgs/VelodyneScan` | `velodyne` |
| Unity → ROS | `/scan` | `sensor_msgs/LaserScan` | `laser` |
| Unity → ROS | `/rear_lrf/scan` | `sensor_msgs/LaserScan` | `rear_lrf_link` |
| Unity → ROS | `/ublox_gps_node/fix` | `sensor_msgs/NavSatFix` | `gps` |
| Unity → ROS | `/imu` | `sensor_msgs/Imu` | `Unity` |
| Unity → ROS | `/camera0/compressed` | `sensor_msgs/CompressedImage` | `Camera` |

ロボットは差動二輪 (車輪半径 0.20316 m / トレッド 0.43515 m) で、`cmd_vel` を左右ホイールの速度に変換して走行します。

> IMU とカメラの `frame_id` は上流由来で `Unity` / `Camera` という汎用名のままです。

---

## 負荷の調整

重い場合は以下を調整してください (いずれも Inspector から変更できます)。

| 対象 | 設定項目 | 既定値 | 備考 |
|---|---|---|---|
| Unity 全体 | Quality Settings | - | `Edit > Project Settings > Quality` を下げるのが最も手軽 |
| Velodyne | `Lidar.numberOfIncrements` | 3600 | **1800 で負荷が半減**。24 の倍数にすること (パケット構造の制約) |
| 2D LiDAR | `LrfScanPublisher.NumberOfRays` | 3240 | 実機準拠。810 (0.44度刻み) で 1/4 に |
| 2D LiDAR | `LrfScanPublisher.ScanRateHz` | 10 | 実機準拠。`FixedUpdate` (50 Hz) の約数にすると設定どおり出ます |
| 2D LiDAR | 後方の `LrfScanPublisher` | 有効 | 実機に無いセンサー。無効化で LiDAR 負荷が半減します |
| カメラ | `CameraSensor` | - | レート制限が無く毎フレーム JPEG 圧縮するため、未使用なら無効化 |

Raycast 数の目安: Velodyne が 16 × 3600 × 10 Hz = 576,000 本/秒、2D LiDAR が 1081 × 40 Hz = 43,240 本/秒 (1台あたり)。

---

## センサーの有効 / 無効を切り替える

使わないセンサーは止めると軽くなります。**特にカメラは負荷が大きい**ので、画像を使わない場合は止めることを推奨します。

### カメラを無効化する

カメラは毎フレーム `ReadPixels`（GPU→CPU の同期読み戻し）と JPEG 圧縮を行うため、
レンダリングパイプラインがストールし、**カクつきの主要因**になります。

1. **Play を停止する**（`Ctrl + P`）
2. Hierarchy で `unit04 > base_footprint > base_link > **RGB Camera**` を選択
3. Inspector **最上部、オブジェクト名の左にあるチェックボックス**を外す
4. **`Ctrl + S` でシーンを保存する**

> **注意 1: `Camera Sensor` コンポーネントのチェックを外すだけでは止まりません。**
> `CameraSensor.cs` は `Start()` で `Camera.onPostRender += UpdateImage` を登録しますが、
> `OnDisable()` での解除がありません。そのためコンポーネントを無効にしても
> イベントが呼ばれ続けます。**GameObject ごと**無効化してください。

> **注意 2: Play 中に無効化しても効きません。** 既にイベント登録が済んでいるためです。
> 必ず Play を停止してから操作してください。

> **注意 3: 保存しないと元に戻ります。** Play 中の変更は保存されません。
> Hierarchy 上での変更はシーンの override になるため、`Ctrl + S` が必要です。

### カメラを再び有効化する

Play を停止した状態で、同じチェックボックスを**入れ直し**、`Ctrl + S` で保存します。

### 効果の確認

Play したうえで、ROS 側から確認できます。

```bash
ros2 topic hz /camera0/compressed   # 無反応なら停止、値が出れば動作中
ros2 topic hz /scan                 # 比較用。こちらは動いているはず
```

### 他のセンサー

同じ手順で、以下も個別に無効化できます。

| センサー | Hierarchy 上のパス | 無効化の方法 |
|---|---|---|
| カメラ | `base_link > RGB Camera` | **GameObject ごと** |
| Velodyne (3D LiDAR) | `base_link > Puck (VLP16)` | **GameObject ごと** |
| 前方 2D LiDAR | `base_link > front_lrf_link` | コンポーネントのチェックで可 |
| 後方 2D LiDAR | `base_link > rear_lrf_link` | コンポーネントのチェックで可 |
| GNSS | `base_link > gps_link` | コンポーネントのチェックで可 |
| IMU | `base_link > IMU` | コンポーネントのチェックで可 |

**GameObject ごとの無効化が必要なもの**

- **カメラ**: `Start()` で登録した `Camera.onPostRender` を `OnDisable()` で解除しないため
- **Velodyne**: `StartCoroutine("Process")` で駆動しており、Unity では
  `MonoBehaviour.enabled = false` にしても**コルーチンは停止しない**ため
  （停止するのは GameObject を非アクティブにしたときのみ）

**コンポーネントのチェックで止まるもの**

2D LiDAR・GNSS・IMU はいずれも `FixedUpdate()` 駆動なので、
コンポーネントを無効にすれば呼ばれなくなります。


## トラブルシューティング

### 環境が白黒 / テクスチャが表示されない

Git LFS のファイルがポインタのままです。

```bash
git lfs pull
rm -rf Library/
```

`Library/` を削除して開き直すと、**シーンが読み込まれず空の状態で起動します**。
Project ウィンドウからシーンファイルを開き直してください。

### センサーのトピックは出るがデータが流れない

素の rosbridge が起動している可能性があります。

```bash
grep -c "header.seq" $(ls -t ~/.ros/log/python3_*.log | head -1)   # 0 なら正常
pgrep -c -f "lib/rosbridge_server/rosbridge_websocket"             # 1 なら正常
```

`./ros2/run_rosbridge.sh` で起動し直してください。

### rviz2 に何も表示されない

`Message Filter dropping message ... queue is full` が出る場合は TF がありません。
`ros2 launch ros2/launch/unit04_tf.launch.xml` を起動し、Fixed Frame を `base_footprint` にしてください。

### Unity で Play しても接続されない

```bash
ss -ltn | grep 9090                    # rosbridge が待ち受けているか
ros2 topic echo /client_count --once   # 0 なら Unity が未接続
```

rosbridge の再起動後は Unity の Play を停止 → 再開してください。

---

## 既知の制限

- **オドメトリと TF が Unity から配信されません。** そのため rviz2 上でロボットは移動しません
  (`odom → base_footprint` が存在しないため)。センサーはロボット座標系で正しく表示されます。
- **タイムスタンプは rosbridge の受信時刻**であり、Unity のシミュレーション時刻ではありません。
- GNSS の原点と向きは、公開点群から求めた値です (測量値ではありません)。柏の葉のシーンには合っていません。
- `Packages/manifest.json` に ROS-TCP-Connector と UnitySensors が含まれていますが、
  **シーンでは使用していません** (通信は全て ROS# 経由)。

# LICENSE Dependencies
- [Stencil2 PointCloud data](https://github.com/Field-Robotics-Japan/vtc_world_unity/tree/master/Assets/PointCloud) : [Apache2.0](http://www.apache.org/licenses/LICENSE-2.0
) by 防衛大学校ソフトウェア工学講座  
  This data is referenced to create the world model.
- [City Hall.fbx](./Assets/Rawdata) : [Apache2.0](http://www.apache.org/licenses/LICENSE-2.0
) by [Tomoaki Yoshida](https://github.com/furo-org/VTC)  
  [City Hall.prefab](./Assets/Prefab) is modified from above FBX model.
- [FBX data for Kashiwa No Ha Campus](https://github.com/Field-Robotics-Japan/kashiwanoha_world_unity/Assets/kashiwanoha_world_unity/FBX) : [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) by [National Institute of Advanced Industrial Science and Technology （AIST）](https://www.aist.go.jp/)  
  
### From Unity Asset store
We utilize following Assets from Unity Asset Store.  
Every package are Free now (2020/05/13).
We partly modify and utilize those Assets.
- [RosSharp](https://github.com/siemens/ros-sharp) : [Apache2.0](http://www.apache.org/licenses/LICENSE-2.0)
- [Realistic Tree 9](https://assetstore.unity.com/packages/3d/vegetation/trees/realistic-tree-9-rainbow-tree-54622)
- [Mobile Tree Package](https://assetstore.unity.com/packages/3d/vegetation/trees/mobile-tree-package-18866)
- [Yughues Free Bushes](https://assetstore.unity.com/packages/3d/vegetation/plants/yughues-free-bushes-13168)
- [Yughues Free Ground Materials](https://assetstore.unity.com/packages/2d/textures-materials/floors/yughues-free-ground-materials-13001)
- [PBR Tile Texture Floor](https://assetstore.unity.com/packages/2d/textures-materials/pbr-tile-texture-floor-36243)
- [Birch Tree Pack vol. 1](https://assetstore.unity.com/packages/3d/vegetation/trees/birch-tree-pack-vol-1-49093)
- [Forester Pro Sycamore](https://assetstore.unity.com/packages/3d/vegetation/trees/forester-pro-sycamore-5980)
- [Asphalt materials](https://assetstore.unity.com/packages/2d/textures-materials/roads/asphalt-materials-141036)
- [Easy Grass Substance](https://assetstore.unity.com/packages/2d/textures-materials/floors/easy-grass-substance-82272)
- [First Person All-in-One](https://assetstore.unity.com/packages/tools/input-management/first-person-all-in-one-135316)
- [Simple Cars Pack](https://assetstore.unity.com/packages/3d/vehicles/land/simple-cars-pack-97669)
- [UAA - City Props - Vehicles](https://assetstore.unity.com/packages/3d/vehicles/land/uaa-city-props-vehicles-120339)
- [Stylized Vehicles Pack - FREE](https://assetstore.unity.com/packages/3d/vehicles/land/stylized-vehicles-pack-free-150318)

# LICENSE
Copyright [2020] Ryodo Tanaka groadpg@gmail.com

Licensed under the Apache License, Version 2.0 (the "License"); you may not use this file except in compliance with the License. You may obtain a copy of the License at

http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software distributed under the License is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the License for the specific language governing permissions and limitations under the License.
