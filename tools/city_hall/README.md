# 市役所（屋根下区間）のシーンの作り方

市役所の建物と、その北側・東側の地面を、公開点群から測った寸法で再現します。
できるシーンは `Assets/vtc_unity/Local/CityHallScan.unity` です。元のシーン `VirtualTsukubaChallenge.unity` は変わりません。

## シーンを作る
1. Unity のメニュー **Arcanain > Build city hall scan scene**（20〜30 秒）
2. `Assets/vtc_unity/Local/CityHallScan.unity` を開いて再生

形のデータ `Assets/vtc_unity/CityHall/city_hall.bytes` はリポジトリに入っています。
路面と生け垣の画像（`Local/ground_texture.png`、`Local/hedge.png`）は入っていません。無いときは無地になります。
画像はチームの動画から作ったものなので、必要なら作った人から受け取ります。

再生すると、ロボットは実機のスタート地点に立ちます。実機の地図座標とシミュレータの座標の対応は
`Local/city_hall_origin.yaml` に書き出されます。

## 形と画像を作り直す
`tools/city_hall/make_all.sh 点群.pcd 動画1 動画2 作業フォルダー`

- 点群：つくばチャレンジ 2026 の ISE Robotics の点群（`cleaned_dense_2p5cm_tsukuba_jgd2024_intensity.pcd`、約 2 GB）
- 動画：確認走行の動画 2 本（チーム内で受け渡し。公開しない）
- Python 3：numpy、scipy、opencv、matplotlib、PyYAML。メモリは約 8 GB
- `~/ros2_ws` の `emcl2/config/gnss_reset.param.yaml`（実機の地図と緯度経度の対応）

## 分かっている違い
- **元のシーンは +z が南、+x が西です**（鉄道の高架と大きな駐車場が +z 側）。緯度経度の向きは `GnssPublisher` の `ForwardBearing` で合わせています。
- 元のシーンの地面は市役所に沿って約 4.5 m の坂になっていますが、点群ではほぼ平らです。点群に合わせたので、東の端に最大約 1 m、建物の西の端に約 4 m の高さの差があります。
- 市役所の北側は、元のシーンに地面がありません。作った範囲（建物から約 30 m）の先は何もない空間です。
- オレンジ線、鋼板のスロープ、植え込みの木、標識、駐車車両はまだありません。
- タイルの大きさ（約 20 cm）、点字ブロックの位置、窓枠、壁の色、建物の西の壁は推定です。

## 使用条件
`Assets/vtc_unity/CityHall/` の形のデータは **CC BY-NC-SA 4.0** です（リポジトリのほかの部分の Apache 2.0 とは別）。
出典の表示、非営利、同じ条件での共有が必要です。くわしくは [LICENSE.md](../../Assets/vtc_unity/CityHall/LICENSE.md)。
このデータから作ったシーンや路面の画像も同じ条件になります。
