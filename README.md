# FB.Finger

## 使い方

## 作り方

### 必要なもの

- 後述の制御基板
- ボディ（MDF板をFBFinger_body.svgでレーザーカット）
- 10mm角コーナーブロック x2
- 電池ボックス(UM4 x4)
- [M5Stack ToF Unit](https://www.switch-science.com/products/5219)
- サーボモータ(SG-90)
- ToF Unit固定用ねじ(M3x12 x2 + M3ナット x2) + 制御基板固定用ねじ + サーボ固定用ねじ

### 制御基板

FBFinger.kicad_pro（KiCAD形式）を製造・部品実装し、プログラム（FBFinger.ino）をArduinoIDE（CH55xduino）で書き込む。

### 組み立て

1. サーボモータをボディにねじどめして固定
1. ToF Unitをコーナーブロックでボディに固定
1. 制御基板をボディに固定
1. 電池ボックスをボディに両面テープで固定


## Author

Junichi Akita (@akita11, akita@ifdl.jp)