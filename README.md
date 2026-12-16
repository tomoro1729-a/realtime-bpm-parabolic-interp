# 放物線補間を用いたリアルタイムBPM推定システム

千葉工業大学「クリティカル・エンジニアリング」最終課題リポジトリ。

## 概要
4bit / 22.05kHz・Spectral Flux自己相関による基本システムをベースに、自己相関ピークへの放物線補間（Parabolic Interpolation）を導入してBPM推定精度を向上させる。

## 提出ファイル構成
- `arduino/CE25G1137/CE25G1137.ino`
- `processing/CE25G1137/CE25G1137.pde`
- `report/CE25G1137.pdf`
- `media/CE25G1137.mp4`（Git管理外）

## 提出前チェックリスト
- [ ] ファイル名をすべて `CE25G1137.xxx` に統一
- [ ] `.pde` の `filePath` を `/Users/saba/Documents/Processing/CE_Files/Sounds/StratoM.wav` 等の指定パスへ変更
- [ ] 動画ファイルが音付きかつ 50MB 以下
- [ ] 報告書タイトルに工夫がわかるシステム名を設定
