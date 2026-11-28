# Third-Party Notices & Attributions

本リポジトリには、以下の第三者作成アセットおよび参考仕様が含まれています。

---

## 1. オーバルホームサーキット 3D モデル

- **対象ファイル**:
  - `assets/courses/oval_home_cad.obj`
  - `assets/courses/oval_home_cad.mtl`
  - `assets/courses/oval_home_cad_floor_col.urdf`（上記メッシュより抽出・生成したコリジョン定義）
  - `assets/courses/oval_home_cad_walls_col.urdf`（上記メッシュより抽出・生成したコリジョン定義）
- **原作品名**: ミニ四駆 オーバルホームサーキット3Dモデル
- **制作者**: ぜる 氏
- **配布元**: ニコニ立体 ([https://3d.nicovideo.jp/works/td86890](https://3d.nicovideo.jp/works/td86890), 作品 ID: `td86890`)
- **改変内容**:
  - 物理エンジン Genesis での利用のため、Y-up → Z-up 座標変換・原点補正・三角面化・ASCII マテリアル名/UTF-8 化、および路面・壁面のコリジョン用ボックス抽出を実施しています。
- **利用条件・注記**:
  - 配布元の利用条件（クレジット不要・コンテンツツリー登録不要、タミヤ公式へのリスペクトを忘れずに使用すること）を尊重しつつ、製作者様への敬意と出典明記のため本表記を記載しています。

---

## 2. 参考ハードウェア仕様

- **名称**: `mini4wd-motor-driver`（XIAO MG24 Sense 専用 ミニ四駆向け高電流モータードライバ基板）
- **制作・公開**: keimyojizai 氏 ([https://github.com/keimyojizai/mini4wd-motor-driver/](https://github.com/keimyojizai/mini4wd-motor-driver/))
- **利用範囲**: 正転専用 PWM 駆動・Pch MOSFET ショートブレーキ・6軸 IMU 連携といった電気・制御仕様を `src/mini4dsim/sim/motor_model.py` および Simulink モデルの設計参考としています。

---

## 3. 商標・権利に関する注記

- 「ミニ四駆」「オーバルホームサーキット」「MA シャーシ」および関連する製品名・寸法規格等は、**株式会社タミヤ（TAMIYA, INC.）** の登録商標または製品です。
- 本プロジェクトは教育・研究・開発検証を目的とした非公式のシミュレーション環境であり、株式会社タミヤ様および上記アセット制作者様とは一切関係ありません。
