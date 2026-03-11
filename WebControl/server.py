"""
机械臂 Web 控制服务器
提供静态文件托管与校准数据 API
"""

import json
import os
from pathlib import Path

from flask import Flask, jsonify, send_from_directory

BASE_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = BASE_DIR.parent
STATIC_DIR = BASE_DIR / "static"
CALIBRATION_FILE = PROJECT_ROOT / "calibration_data.json"

app = Flask(__name__, static_folder=str(STATIC_DIR), static_url_path="/static")


@app.route("/")
def index():
    return send_from_directory(str(STATIC_DIR), "index.html")


@app.route("/api/calibration")
def calibration():
    if not CALIBRATION_FILE.is_file():
        return jsonify({"error": "calibration_data.json not found"}), 404
    with open(CALIBRATION_FILE, "r", encoding="utf-8") as f:
        data = json.load(f)
    return jsonify(data)


if __name__ == "__main__":
    print(f"Static dir : {STATIC_DIR}")
    print(f"Calibration: {CALIBRATION_FILE}")
    app.run(host="0.0.0.0", port=5000, debug=True)
