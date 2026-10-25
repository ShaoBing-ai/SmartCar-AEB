from pathlib import Path
from ultralytics import YOLO

# 项目根目录：本文件在 code/ 里，往上一级就是项目根
ROOT = Path(__file__).resolve().parent.parent

# 1) 加载模型。文件已经在 code/ 里了，所以不会联网下载
model = YOLO(str(ROOT / "code" / "yolov8n.pt"))

# 2) 对一张图片做检测
results = model.predict(
    source=str(ROOT / "assets" / "bus.jpg"),
    save=True,                    # 把画好框的结果图保存下来
    project=str(ROOT / "code"),   # 存到 code/ 下面
    name="output",                # 子文件夹叫 output
    verbose=False,                # 关掉冗长的表格
)

# 3) 打印每个框是什么、有多确信
r = results[0]
print(f"共检测到 {len(r.boxes)} 个目标")
for box in r.boxes:
    print(f"  {model.names[int(box.cls)]:10s} 置信度 {float(box.conf):.3f}")
print("结果图已保存到:", Path(r.save_dir) / Path(r.path).name)