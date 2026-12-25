# ロボットのコードの案内

実機ではまだ一度も動かしていない。PCでのビルド、単体テスト、シムだけで確かめた。
**実機を触る人は [実機の手順](実機の手順.md) を上から順に行う。** 作業は30個で、組み立ての時の設定から、Autoまで入っている。

## 最初に読むファイル

`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` の中。この順に読むと全体が分かる。

| 順 | ファイル | 書いてあること |
|---|---|---|
| 1 | `opmode/HokageTeleOp.java` | ボタンの割り当てと、手動操縦の1周 |
| 2 | `robot/HokageRobot.java` | ロボット全体。読む → 決める → 動かす |
| 3 | `robot/RobotConstants.java` | 実機で合わせる値の全部 |
| 4 | `robot/AutoPlan.java`、`AutoChoice.java` | Autoの順番と場所、選べる項目 |

## 直したい時に見る場所

| したいこと | ファイル |
|---|---|
| 名前、向き、速さ、モーターの調整値、タレットの範囲を変える | `robot/RobotConstants.java` |
| 回収と給弾のどちらがモーターを使うかを変える | `robot/IntakeFeedMotor.java` |
| 撃ち始める条件、撃つのを待つ条件を変える | `biobuzz27/shoot/LauncherSubsystem.java` |
| 回転数の保ち方、球で落ちた後の待ち方を変える | `biobuzz27/shoot/FlywheelPower.java`、`BallDropWatch.java`（考え方は[シューターの落ち込み](シューターの落ち込み.md)） |
| タレットの動き、固着の判断を変える | `biobuzz27/turret/TurretSubsystem.java` |
| 撃つ間に押されても戻る動きを変える | `biobuzz27/drive/PositionHold.java`（値は `RobotConstants.Hold`） |
| 距離から回転数とフードを決める計算を変える | `biobuzz27/aim/BallisticSolver.java`。球の飛び方と空気抵抗は `BallFlight.java` |
| HIVEの傾きの決め方を変える | `biobuzz27/localization/HiveSide.java`、`HiveTagLayout.java` |
| 位置の計算を変える | `biobuzz27/localization/PoseEstimator.java` |
| Autoの進み方（次へ進む条件、壁に当てた時）を変える | `biobuzz27/auto/AutoCycleCommand.java` |
| 場の寸法、タグ、CELLの場所を変える | `robot/FieldMap.java` |
| 位置を見失った時の探し方を変える | `biobuzz27/localization/PositionSearch.java` |
| 向きの予備（IMU）の扱いを変える | `robot/BackupHeading.java` |

`biobuzz27/` は計算と判断だけで、シムと共用する。実物の部品にさわるコードは `robot/` と `opmode/` にだけある。

読まなくてよいもの: `99_old/`。前の版と実験用のコードで、アプリには入らない。

## Driver Stationでの名前

| 名前 | 使う時 |
|---|---|
| Hokage Auto RED / BLUE 1 強い場所、2 味方と被りにくい、3 選んで変える | 自動操縦。違いは[実機の手順](実機の手順.md)の作業29。終わると同じ色のTeleOpが選ばれる |
| Hokage TeleOp RED / BLUE | 手動操縦 |
| Hokage 点検 | 部品を1個ずつ動かして名前と向きを確かめる |

## 操作

コントローラーは**1台だけ**（1人で操縦する）。2台目は読まない。

| 操作 | 動き |
|---|---|
| 左スティック | 移動。上 = 操縦者から見て奥 |
| 右スティック左右 | 旋回 |
| LT | 低速（押している間） |
| LB | 発射（押している間）。準備がそろうと撃ち始める。タグが写らない向きなら、機体が自動で少し回る。押している間は、押されても元の位置へ戻る（RTも同じ）。スティックが優先 |
| RT | 強制発射（押している間）。準備の確認をとばす |
| RB | インテーク ON / OFF |
| B | 逆転（押している間） |
| Y | 腕の上げ下げ（TeleOpのSTARTで、1回だけ自動で上がる） |
| 十字 左右 / 上下 | 狙いを1°ずらす / 回転数を50ずつ変える |
| A | 撃つ側（HIVEの傾き）を反対にする。STARTを押すまで手動のまま |
| START | 撃つ側をタグの判断に戻す |
| X | 止まって、HIVEのタグ2枚から位置と向きを取り直す |

**BACKを押している間だけ変わる操作（準備と補助）**

| 操作 | 動き |
|---|---|
| BACK + X | 今の向きをタレットの正面にする。INITの間もできる |
| BACK + RB | 自分の角に置いた位置に合わせ直す（赤は左手前、青は右奥。前と右を壁につける）。INITの間もできる |
| BACK + 十字 左右 | タレットをゆっくり回す（押している間）。離してもその向きのまま |
| BACK + A | タレットを自動に戻す |
| BACK + Y | 固定撃ち ON / OFF |
| BACK + B | 狙いの補正を0に戻す（逆転はしない） |

スティック、LT、LB、RTは、BACKの間もいつもと同じ。STARTは組み合わせに使わない（START+AとSTART+Bは、Driver Stationがパッドの登録に使う）。
手動の最高速は1.5 m/s（斜めも同じ）。変える所は `RobotConstants.Drive.MANUAL_SPEED_MPS` の1か所。

**床の球は、腕を上げてから回収する。** 腕を下げるのはFLOWERの時。RBを押しても腕は動かない。

移動・回収・発射・腕は同時に操作できる。ただし回収と給弾は同じモーターなので、発射の間は回収が休む。
スティックの上は、赤なら場の+X、青なら-X。シムの画面（観客席から見た向き）とは違う。`RED_DRIVER_FACES_DEG` で変えられる。

## HIVEの傾きの決め方

1. 自分のHIVEのタグの高さを、前と後ろのカメラで見る。上がった側は約1.27 m、下がった側は約0.90 m。
2. 続けて2枚の画像で同じなら、その傾きに決める。途中の高さのタグは使わない。
3. タグが見えない間は、最後に決めた側を狙い続ける。止めない。
4. Autoでは、1回目を撃った後にタグで確かめられなければ、予定どおり反対へ傾いたと考える。
5. 違っていたら、操縦者がAで反対にする。

## PCで確かめる

```
./gradlew --offline :TeamCode:testDebugUnitTest :TeamCode:assembleDebug -x :FtcRobotController:extractDebugAnnotations
```

このMacではオフラインだと `extractDebugAnnotations` の部品が無いので外している。Android Studioから普通に入れる時は関係ない。
