# waypoint_editor

ROS なしで動く、[waypoint_manager](https://github.com/orne-box2/waypoint_manager) (waypoint_server) 用のオフライン waypoint エディタです。
地図（map_server 形式の yaml + pgm）の上に waypoint / route を表示し、ブラウザで配置・修正して保存します。

RViz が使えない PC（ROS1 が入っていない PC など）で waypoint を手作業で直すためのツールです。

## 必要なもの

- Python 3
- PyYAML、Pillow（`pip install pyyaml pillow`）
- ブラウザ
- git（reconfigure の設定を `git:<ref>:<path>` で読む場合）

## 起動

catkin ワークスペースの `src/` 直下に置き、引数なしで起動します（ワークスペースの名前は問いません）。

```
python3 waypoint_editor.py
```

ブラウザで http://127.0.0.1:8765/ が開きます。終了はターミナルで Ctrl+C です。

### 開くファイルの決まり方

**実際にロボットを動かすときと同じファイル**を開くように、launch と設定ファイルから読み取ります（`$(find ...)` / `$(arg ...)` / `$(eval ...)` は roslaunch と同じように解決します）。

| 項目 | 読み取り元 | 上書きする引数 |
|---|---|---|
| 地図 | `orne_box_navigation_executor/launch/play_waypoints_nav_box.launch` の arg `map_file`（+ `.yaml`） | `--map`（launch は `--nav-launch`） |
| waypoint / route | `waypoint_server/launch/waypoint_server_options.launch` の arg `config_file`（waypoint_server.yaml）の `waypoints_file` / `route_file` | `--waypoints` / `--route`（launch は `--wp-launch`） |
| reconfigure 設定 | 同 launch の arg `reconfig_file` | `--reconfig`（ファイルパスか `git:<ref>:<path>`。空文字で無効） |
| 保存先 | 読み込んだファイルと同じ | `--out-waypoints` / `--out-route` |
| 「名前を付けて保存」・バックアップの場所 | waypoint_server.yaml があるディレクトリ | `--config-dir` |
| map_changer 設定 | `<ws-src>/map_changer/config/*.yaml` | `--map-changer-dir`（空文字で無効） |
| ワークスペースの src | このリポジトリの親ディレクトリ | `--ws-src` |

起動時に、それぞれのファイルをどこから決めたかを表示します。

例: launch とは違う地図で開く

```
python3 waypoint_editor.py --map ../orne-box/orne_box_navigation_executor/maps/tsukuba_res0.5.yaml
```

## 操作

| 操作 | 内容 |
|---|---|
| ドラッグ（空白） / ホイール | スクロール / 拡大縮小 |
| クリック / 点をドラッグ | 選択 / 移動 |
| Shift+ドラッグ | 選択中の点の向きを変える |
| N | 追加モードの ON/OFF。ON の間は空白クリックで、選択中の点の直後に点を追加 |
| Ctrl+クリック / Alt+クリック | 選択中の点の直後に追加 / route の線の上に追加 |
| Shift+クリック（点） | 範囲のもう一方の端を指定 |
| L / Shift+Del | 範囲を直線化 / 範囲を削除 |
| A / S / Del | 向きを次の点へ合わせる / stop の切り替え / 削除 |
| [ / ] | route の前 / 次の点 |
| Ctrl+Z / Ctrl+Y / Ctrl+S | 元に戻す / やり直し / 保存 |

右パネルでは、座標・向き・goal_radius の数値入力、route 上の順番の変更、「名前を付けて保存」ができます。

## 安全のための仕組み

- **座標変換**: waypoint ファイル先頭の `scale` / `position` / `euler_angles` を、waypoint_server（`map.cpp` の geometricConverter）と同じ式で適用して地図座標で表示します。保存時は逆変換してファイル座標に戻します。
- **バックアップ**: 保存のたびに、上書きする前のファイルを `<config-dir>/backup/<日時>/` に残します。
- **自動保存**: 編集中は 20 秒ごとに `<config-dir>/backup/autosave/` へ書き込みます（fsync まで行うので電源断にも耐えます）。次に起動したとき、未保存の編集があれば復元するか聞きます。
- **保護する点**（削除や route 上の並び替えができません。保存時にもサーバー側で確認します）
  - waypoint_reconfigure の queue_wait 区間: route 上の「start の 2 つ手前〜end」。この中には点を追加することもできません。
  - waypoint_reconfigure のその他の区間: start / end の点
  - map_changer の地図切り替え点（地図上ではオレンジの四角で表示）

`backup/` は手元用なので、waypoint_manager 側で git に入れないようにしてください（例: `.git/info/exclude` に `waypoint_server/config/backup/` を追加）。
