# brain

PC side of cam-rover. Receives the car's camera frames, runs object detection (YOLO11n), metric depth
(Depth Anything V2 Metric Indoor Small) and a free-space estimate (all ONNX Runtime CPU), sends the results back to the car (which makes the steering decision), and serves the dashboard.

    cd brain
    uv sync
    tools/export_model.sh            # once: creates models/yolo11n-320.onnx (torch lives in .venv-export, ~1 GB)
    tools/export_depth.sh            # once: creates models/depth-anything-v2-metric-indoor-small.onnx
    uv run python -m rover_brain     # dashboard at http://localhost:8765/

Without the car: uv run python tools/fake_car.py --source 0   (laptop webcam pretends to be the car)

The car must reach this PC on port 8765: sudo ufw allow from 192.168.178.0/24 to any port 8765 proto tcp
