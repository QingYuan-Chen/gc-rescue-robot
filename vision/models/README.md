# Stage 6 视觉检测模型归档（YOLO11n & YOLO26n）

本目录归档基于 Stage 6 全人工复核数据集（1,330 张 `640×480` RGB 图像，Train 1,028 / Val 192 / Test 110，共 4,959 个目标框，零数据泄露）训练并导出转换的 **7 类检测模型**。

## 冻结类别表（`class_id` 0..6）

| `class_id` | 标签名 | 中文含义 |
| :---: | :--- | :--- |
| `0` | `green_cube` | 绿色立方体 |
| `1` | `blue_cube` | 蓝色立方体 |
| `2` | `orange_cube` | 橙色立方体 |
| `3` | `black_pyramid` | 黑色三棱锥 |
| `4` | `red_base` | 红色基地 |
| `5` | `blue_base` | 蓝色基地 |
| `6` | `base_divider` | 基地黑色隔板 |

## 模型文件清单与冻结测试集（110 张）指标

| 目录 | 模型 | 文件清单 | PyTorch Test `mAP50 / mAP50-95` | ONNX Test `mAP50` | INT8 量化仿真 `mAP50 / mAP50-95` | 推荐用途 |
| :--- | :--- | :--- | :---: | :---: | :---: | :--- |
| `yolo11n/` | **YOLO11n**（推荐上板） | `stage6_yolo11n_640.{pt,onnx,cvimodel,mud}` | `0.9761 / 0.7948` | `0.9738` | `0.9691 / 0.7847` | **MaixCAM Pro 正式部署**（量化损失最小） |
| `yolo26n/` | **YOLO26n**（备选对照） | `stage6_yolo26n_640.{pt,onnx,cvimodel,mud}` | `0.9701 / 0.8046` | `0.9751` | `0.9647 / 0.7682` | 备选权重与对比基准 |

- 两个 `.mud` 文件均已修正为同目录 `.cvimodel` 对应文件名，可直接连同 `.cvimodel` 拷贝至 MaixCAM Pro 的 `/root/models/gc/` 使用。
- MaixCAM Pro 部署程序与串口通信协议见 [vision/maixcam/README.md](../maixcam/README.md)。
