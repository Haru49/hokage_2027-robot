# 99_old：使っていないコードの置き場

前の版と実験用のコード。消さずに残してある。**ビルドには入らない**ので、Driver Stationにも出ない。
フォルダ名が数字で始まるとJavaのパッケージ名にできないため、`TeamCode/src` の外に置いた。中の並びは元と同じ。

| 場所 | 中身 |
|---|---|
| `main/.../teleop` `commands` `subsystems` `hardware` `constants` `calc` | 前のTeleOp（「旧 Command TeleOp（走行だけ）」）とその部品 |
| `main/.../TeamTest.java` | フードのサーボだけを動かす実験。今は「Hokage 点検」で同じことができる |
| `main/.../biobuzz27` | シムと実験だけが使う3ファイル（`AutoCommand`、`LegacyMotorCommands`、`HiveTiltExperiment`） |
| `test/` | 上の単体テスト |

もう一度使う時は、ファイルを `TeamCode/src/main/java/` の同じ並びの場所へ `git mv` で戻す。
シム（FTC-sim）の古い確認用の道具は、このフォルダを直接読む。
