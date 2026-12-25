# 送信用スナップショット

FTC SDK 12.0.0。必要なSDK資産は公開v12.0とGit blobが一致。署名用キーストアは含まれていません。既存の署名設定でビルドする場合は公式SDK v12.0の libs/ftc.debug.keystore を手元だけに置いてください。公式版との照合は git hash-object で行えます（a7204e66d948で始まるblob）。
https://github.com/FIRST-Tech-Challenge/FtcRobotController/tree/v12.0

## この版の変更

- **直したこと:** 撃つボタンで位置を保持している間にPinpointが0から数え直すと、それまでのタグ補正の分だけ機体が動いていた。数え直した周に、今の場所を新しい目標にする（`PoseEstimator.odometryRestarts`、`PositionHold`）。
- シムで確認: 始めの位置を15.6 cmずらした場面で、機体の動きが15.5 cm → 0.0 cm。50 Nで0.5秒押した時は、前と同じく1.5 cm以内へ戻る。
- 単体試験165件とassembleDebugは成功。足した再現試験は、直す前のコードで失敗する。
- **残っていること:** Pinpointの車輪がすべって値がずれると、その分だけ機体が動く（28 cmのすべりで27 cm）。実機でのずれの大きさは試験票の4-2で先に測る。
- 実機では未確認。出力は無効のまま。
