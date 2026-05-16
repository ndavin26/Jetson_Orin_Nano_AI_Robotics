from pathlib import Path
from ultralytics import YOLO

out_dir = Path(__file__).resolve().parents[1] / 'models'
out_dir.mkdir(exist_ok=True)
model = YOLO('yolov8n.pt')
model.export(format='onnx', imgsz=640, simplify=True, opset=12)
print('Export complete. Move generated yolov8n.onnx into:', out_dir)
