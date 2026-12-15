# ROS 2からC2Eへ制御値を送るnodeの実装依頼

## 対象リポジトリ

- C2Eファームウェアと通信仕様: `../can2ethernet_fw`
- ROS 2側: `../snake`

`../snake`に、コントローラ入力から5モジュール分のサーボ・DC制御値を作り、C2EへUDP送信するROS 2 nodeを追加してください。C2Eは受信した制御packetをCAN frameに変換して送信します。

## 先に読むファイル

### C2E側

- `shared/protocols.h`: 制御データ型、packet type、packet size
- `shared/protocols.c`: packet encode/decodeと範囲チェック
- `pc/src/control_main.c`: PCからのUDP送信例
- `Core/Src/main.c`: UDP受信後の制御値decode、CAN送信
- `pc/README.md`: 実行方法と通信概要

### ROS 2側

- `src/snake_teleop/src/snake_controller.cpp`: `/joy`購読、steer/lift/wheel指令の計算、現行のシミュレータ向けpublish
- `src/snake_teleop/src/controller_mapping.txt`: controller axis/buttonの対応
- `src/snake_teleop/CMakeLists.txt`と`package.xml`: node追加時のbuild/dependency設定

既存のシミュレータ向けtopic出力は維持し、実機送信は独立nodeまたは独立した出力経路として追加してください。

## UDP制御packet

宛先は`192.168.1.107:5000`です。payloadは固定31 byteです。C構造体をメモリごと送らず、byte単位で組み立ててください。multi-byte値はlittle-endianです。

| Packet offset | 内容 |
|---:|---|
| 0 | Packet type `0x00` |
| 1–6 | Module 1のrecord |
| 7–12 | Module 2のrecord |
| 13–18 | Module 3のrecord |
| 19–24 | Module 4のrecord |
| 25–30 | Module 5のrecord |

各6-byte recordは次の順です。

| Record offset | 内容 | Wire上の値 |
|---:|---|---|
| 0 | Enable | `0`または`1` |
| 1 | PWM servo角度 | `0`〜`180`度、1 byte |
| 2–3 | STS角度 | `uint16`、little-endian |
| 4 | DC方向 | `0`または`1` |
| 5 | DC duty | `0`〜`100`%、1 byte |

C2EはModule 1〜5をCAN standard ID `0x101`〜`0x105`へ対応させ、各6 byte、Classic CANのDLC 6として送信します。CAN側のbyte順も上表と同じです。

## Nodeの動作要件

- `/joy`または既存controllerが計算した指令値を入力にする。
- Module 1〜5とsnake側のjoint/actuatorの対応を確認してからマッピングする。
- PWM servo角度の中立点・向き、STS角度の単位・範囲、DC方向の符号とduty変換を、実機仕様に基づいて決める。変換値や上限は定数またはROS parameterで調整可能にする。
- 5 module分すべてを含む31-byte packetを、一定周期で送信する。周期は既存controllerの33 ms周期などを基準にする。
- Joy配列長を確認し、入力値と変換後の角度/dutyを検証してから送信する。
- Joy timeout時は送信を止めるだけにせず、`enable=0`、`DC duty=0`の安全packetを送る。timeout値は既存`snake_controller`の`joy_timeout`（既定0.25秒）と整合させる。
- C2Eは受信したUDP payloadを送信元へechoする。必要に応じてechoを確認し、PCの送信完了とMCUの受信を区別する。
- UDPソケットを受信にも使う場合、C2EのechoとCAN snapshotを区別する。C2EはCAN snapshot（type `0x02`、46 byte）を送信元IPのUDP port `5001`へ送る。

## 完了条件

- 5 module分の値を正しい31-byte packetにencodeしてC2EへUDP送信できる。
- C2E echoで、送信内容が同じbyte列で返ることを確認できる。
- Joy timeout時に安全packetが送られる。
- 既存シミュレータ向け制御を維持する。
- module/joint対応、角度変換、DC方向/dutyの定義、buildと起動手順をREADMEに記載する。
- 実機で確認できていない事項は未確認として明記する。

## 注意

C2EはUDP制御値をCANへ流すところまでを担当し、snake側で最終的な制限・インターロック・安全動作を行ってください。特に起動時、通信断、Joy timeout時は、enableを落としDC出力を0にする動作を確認してください。
