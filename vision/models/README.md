# 视觉检测模型归档（Stage 8 V2 正式版 & Stage 6 V1 基线）

本目录归档用于 MaixCAM Pro 的 **7 类视觉检测模型**（输入 `640×480` RGB 缩放至 `640×640`）。

## 冻结类别表（`class_id` 0..6）

| `class_id` | 标签名 | 中文含义 |
| :---: | :--- | :--- |
| `0` | `green_cube` | 绿色立方体 |
| `1` | `blue_cube` | 蓝色立方体 |
| `2` | `orange_cube` | 橙色立方体 |
| `3` | `black_pyramid` | 黑色三棱锥 |
| `4` | `red_base` | 红色基地（含紫色 3D 边框） |
| `5` | `blue_base` | 蓝色基地（含紫色 3D 边框） |
| `6` | `base_divider` | 基地黑色隔板 |

## 模型文件清单与验收指标对比

- **Stage 8 V2 数据集**：1,570 张（Train 1,199 / Val 238 / Test 133，纯负样本 177 张，5,540 框，严格零泄漏），纳入正式地图红/蓝基地与 1–4 号洋红出发区硬负样本，并清洗旧版无紫框假蓝基地、重度反光帧、人手遮挡帧与单帧错标。
- **Stage 6 V1 数据集**：1,330 张（Train 1,028 / Val 192 / Test 110，4,959 框，零泄漏）。

| 目录 | 模型版本 | 文件清单 | V2 Val `mAP50 / 50-95` | V2 Test `mAP50 / 50-95` | 正式地图新蓝基地 Recall / 错判红基地 | 洋红出发区误报基地 | 推荐用途 |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| `yolo11n/` | **Stage 8 V2 YOLO11n**（推荐上板） | `stage8_yolo11n_640.{pt,onnx,cvimodel,mud}` | **`0.9876 / 0.8210`** | **`0.9819 / 0.8343`**（ONNX `0.9847 / 0.8361`） | **`100.0% / 0 次`** | **`0/12 (0%)`** | **正式赛场 MaixCAM Pro 主部署模型** |
| `yolo11n/` | Stage 6 V1 YOLO11n（旧基线） | `stage6_yolo11n_640.{pt,onnx,cvimodel,mud}` | `0.9646 / 0.7828` | `0.9787 / 0.8056` | `80.6% / 8 次` | `6/12 (50%)` | V1 历史归档对照 |
| `yolo26n/` | Stage 6 V1 YOLO26n（旧对照） | `stage6_yolo26n_640.{pt,onnx,cvimodel,mud}` | `0.9672 / 0.7886` | `0.9712 / 0.8125` | `80.6% / 6 次` | `3/12 (25%)` | V1 备选对照 |

## 上板部署注意事项

- `yolo11n/stage8_yolo11n_640.mud` 已修正 `model = stage8_yolo11n_640.cvimodel`（原 MaixHub 导出默认为 `model_12575.cvimodel`），可直接连同 `stage8_yolo11n_640.cvimodel` 拷贝至 MaixCAM Pro 的 `/root/models/gc/`。
- 切换板端运行时模型时，将 [vision/maixcam/config.py](../maixcam/config.py) 中的 `MODEL_PATH` 改为 `"/root/models/gc/stage8_yolo11n_640.mud"` 即可。
- MaixCAM Pro 部署程序与串口通信协议见 [vision/maixcam/README.md](../maixcam/README.md)。
