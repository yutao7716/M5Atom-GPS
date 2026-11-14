# M5Atom-GPS 計測システム

M5Atom Matrix + Atomic GPS Base(SD付き) + Unit CAN で、走行位置・CAN信号・IMUをSDカードへ保存し、BLEでPC/スマホのブラウザへ配信して地図上で分析する。

## 構成
- `firmware/` PlatformIO (Arduino)
- `viewer/index.html` Chrome/Edge 用ビューア（Web Bluetooth + MapLibre/Leaflet）。ビルド不要
- `samples/` 動作確認用 `sample.log`、`sample_signals.json`

## 配線・ピン（`main.cpp` 冒頭の #define で変更可）
| 機能 | ピン | 備考 |
|---|---|---|
| GPS (Atomic GPS Base) | G22 受信のみ | 9600bps。本体→GPSの送信は不可（G19はSDのMOSI） |
| SDカード (GPS Base内) | SCK=G23 / MISO=G33 / MOSI=G19 | FAT32、CSはハード固定 |
| IMU (内蔵MPU6886) | SDA=G25 / SCL=G21 | 50Hzで記録(±8g, ±2000dps) |
| ボタン(画面) | G39 | 長押し(1秒)=記録の開始/停止、短押し=イベントマーカー(記録中のみ) |
| Unit CAN (Grove) | G26 / G32 | `ENABLE_CAN 1` で有効。通信できなければ入れ替え |

## ログ（SD）
- `/M5LOG/S0001.log`、記録開始(長押し)のたびに連番で新規作成。起動直後は待機状態でSDには書かない。1秒ごとにflush（電源断でも最大1秒分の損失）
- 行形式（BLE配信と共通。ビューアの「ログ読込」でそのまま開ける）
  - `G,ms,lat,lon,km/h,方位,衛星数,HDOP,yymmddhhmmss(UTC)`
  - `I,ms,ax,ay,az[g],gx,gy,gz[dps]`（SDは全サンプル、BLEは10Hz）
  - `E,ms,通番`（イベントマーカー）
  - `C,ms,ID(hex),ext,DLC,データhex`（CAN。SDは全フレーム、BLEは各IDの最新値のみ）
- 行の順序が前後することがあるが、ビューアは読込時に時刻で整列する
- msは本体の起動からの経過時間。絶対時刻はG行のUTCを使う

## LED表示（Atom Matrix 上段5個）
1.GPS: 赤=データなし(配線) / 黄=未測位 / 緑=測位　2.BLE: 白=待機 / 青=接続中　3.CAN: 消灯=無効 / 赤=未受信 / 緑=受信　4.SD: 黄=待機 / 緑=記録中 / 赤=異常　最下段が赤点滅=SD記録中　5.IMU: 緑/赤。長押しで開始=全面緑・停止=全面赤、イベント=全面白が一瞬光る。ビューア上部に「● REC 記録中 mm:ss / ■ 待機中」を表示

## 使い方
1. SDカード（FAT32）をGPS Baseに挿す → `cd firmware && pio run -t upload`
2. シリアルモニタ(115200)で `SD: OK /M5LOG/S000x.log` と `IMU: OK` を確認
3. `viewer/index.html` をChromeで開き「BLE接続」→ `M5Atom-GPS` を選択
4. 走行開始時にAtomの画面を1秒長押しで記録開始(停止も長押し)。走行中に気になる場面で短く押す → 地図とグラフにイベント番号が出る
5. 走行後、SDカードの `.log` をPCに読み込み、ビューアの「ログ読込」で解析

## ビューアの機能
- 地図: OpenFreeMap(Liberty等)・航空写真・地理院。経路を信号値で色分け、イベントのピン表示
- グラフ: GPS速度、CAN信号、IMU（「その他のチャンネル」で選択）、イベント線。クリックで時刻カーソル
- 停止しきい値(既定0.3km/h未満は停止扱い)、DBC読込/手動信号定義、CSV出力

## スマホで使う
Web BluetoothはHTTPSのページでのみ動作。ビューアをHTTPS(GitHub Pages等)で公開し、Androidはそのまま、iPhoneは「Bluefy」アプリで開く。AtomのBLEは同時1台のみ。公開リポジトリに車両固有のDBC・信号定義を置かないこと。

## 注意
- GPSはAtomic GPS Base(M8030-KT)。出力周波数は本体から変更できない
- CAN有効時、SD書込み(最大数十ms停止)を避けるためCAN受信は専用タスク＋キュー(2048件)で処理。取りこぼしはシリアルの `canDrop` で確認

## SDカードを抜かずにログを取り出す(BLE)
1. Atomの記録を停止(長押し)し、ビューアでBLE接続します。
2. 右側「SDカードのログ」→「一覧取得」→取りたいログの「取得」を押します。
3. 取得したログはPCのダウンロードフォルダに保存され、そのまま地図・グラフに表示されます。
- 転送速度は環境により約40〜80KB/s(ウィンドウ制御付き)。転送中はLEDの最下段が青になり、その間は記録を開始できません。
- 記録中は取得できません。受信サイズが本体のファイルサイズと合わない場合は警告を出します(再取得してください)。

## スマホ/他PCで開く(GitHub Pages)
`docs/index.html` は `viewer/index.html` のコピーです(Pagesが `docs` フォルダを公開するため)。ビューアを更新したら `cp viewer/index.html docs/index.html` で反映してからpushします。
公開URL: https://yutao7716.github.io/M5Atom-GPS/
- Android: Chromeで開く / iPhone: 「Bluefy」アプリで開く(BLE接続にはHTTPSが必要)
