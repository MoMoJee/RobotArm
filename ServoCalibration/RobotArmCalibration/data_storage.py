"""
数据存储模块
负责保存和加载校准数据
"""

import json
import os
from datetime import datetime
from typing import Dict, List, Optional
import numpy as np

class CalibrationData:
    """校准数据管理类"""
    
    # 舵机ID定义
    SERVO_BASE = 0    # 底座旋转
    SERVO_UPPER = 1   # 大臂俯仰
    SERVO_LOWER = 2   # 小臂俯仰
    SERVO_GRIPPER = 3 # 末端夹爪
    
    # 舵机名称
    SERVO_NAMES = {
        0: "底座旋转",
        1: "大臂俯仰",
        2: "小臂俯仰",
        3: "末端夹爪"
    }
    
    def __init__(self, data_file: str = "calibration_data.json"):
        self.data_file = data_file
        self.data = self._init_data_structure()
        self.load()
    
    def _init_data_structure(self) -> dict:
        """初始化数据结构"""
        return {
            "version": "1.0",
            "last_modified": None,
            "servos": {
                "base": {
                    "id": self.SERVO_BASE,
                    "name": "底座旋转",
                    "type": "MG996",
                    "initial_angle": 90,
                    "min_angle": 0,
                    "max_angle": 180,
                    "calibrated": False
                },
                "upper": {
                    "id": self.SERVO_UPPER,
                    "name": "大臂俯仰",
                    "type": "MG996",
                    "initial_angle": 30,
                    "min_angle": 14,
                    "max_angle": 91,
                    "calibrated": False
                },
                "lower": {
                    "id": self.SERVO_LOWER,
                    "name": "小臂俯仰",
                    "type": "MG996",
                    "initial_angle": 130,
                    "min_angle": None,
                    "max_angle": None,
                    "safe_angle": 130,  # 安全角度（不会限制大臂）
                    "calibrated": False,
                    # 小臂限位数据：key为大臂角度，value为[min, max]
                    "limit_map": {}
                },
                "gripper": {
                    "id": self.SERVO_GRIPPER,
                    "name": "末端夹爪",
                    "type": "MG90S",
                    "initial_angle": 120,
                    "min_angle": 104,
                    "max_angle": 147,
                    "calibrated": True
                }
            }
        }
    
    def load(self) -> bool:
        """从文件加载数据"""
        if not os.path.exists(self.data_file):
            print(f"数据文件不存在，将创建新文件: {self.data_file}")
            return False
        
        try:
            with open(self.data_file, 'r', encoding='utf-8') as f:
                loaded_data = json.load(f)
                # 合并加载的数据（保留新增的字段）
                self._merge_data(loaded_data)
            print(f"已加载校准数据: {self.data_file}")
            return True
        except Exception as e:
            print(f"加载数据失败: {e}")
            return False
    
    def _merge_data(self, loaded_data: dict):
        """合并加载的数据与默认结构"""
        if "servos" in loaded_data:
            for servo_key in ["base", "upper", "lower", "gripper"]:
                if servo_key in loaded_data["servos"]:
                    # 更新存在的字段
                    for key, value in loaded_data["servos"][servo_key].items():
                        self.data["servos"][servo_key][key] = value
    
    def save(self) -> bool:
        """保存数据到文件"""
        try:
            self.data["last_modified"] = datetime.now().isoformat()
            with open(self.data_file, 'w', encoding='utf-8') as f:
                json.dump(self.data, f, indent=2, ensure_ascii=False)
            print(f"已保存校准数据: {self.data_file}")
            return True
        except Exception as e:
            print(f"保存数据失败: {e}")
            return False
    
    def get_servo_info(self, servo_key: str) -> dict:
        """获取舵机信息"""
        return self.data["servos"].get(servo_key, {})
    
    def update_servo_limits(self, servo_key: str, min_angle: int, max_angle: int):
        """更新舵机限位值"""
        if servo_key in self.data["servos"]:
            self.data["servos"][servo_key]["min_angle"] = min_angle
            self.data["servos"][servo_key]["max_angle"] = max_angle
            self.data["servos"][servo_key]["calibrated"] = True
            print(f"已更新{self.data['servos'][servo_key]['name']}限位: {min_angle}° - {max_angle}°")
    
    def add_lower_limit_point(self, upper_angle: int, lower_min: int, lower_max: int):
        """
        添加小臂限位数据点
        
        Args:
            upper_angle: 大臂角度
            lower_min: 小臂最小角度
            lower_max: 小臂最大角度
        """
        limit_map = self.data["servos"]["lower"]["limit_map"]
        limit_map[str(upper_angle)] = [lower_min, lower_max]
        print(f"已记录: 大臂{upper_angle}° → 小臂限位[{lower_min}°, {lower_max}°]")
    
    def get_lower_limits(self, upper_angle: int) -> Optional[tuple]:
        """
        获取指定大臂角度对应的小臂限位
        如果没有精确数据，进行线性插值
        
        Args:
            upper_angle: 大臂角度
            
        Returns:
            (min_angle, max_angle) 或 None
        """
        limit_map = self.data["servos"]["lower"]["limit_map"]
        
        # 如果有精确数据，直接返回
        if str(upper_angle) in limit_map:
            limits = limit_map[str(upper_angle)]
            return (limits[0], limits[1])
        
        # 如果没有数据，返回None
        if not limit_map:
            return None
        
        # 否则进行线性插值
        angles = sorted([int(a) for a in limit_map.keys()])
        
        # 如果超出范围，返回边界值
        if upper_angle <= angles[0]:
            limits = limit_map[str(angles[0])]
            return (limits[0], limits[1])
        if upper_angle >= angles[-1]:
            limits = limit_map[str(angles[-1])]
            return (limits[0], limits[1])
        
        # 找到相邻的两个点进行插值
        for i in range(len(angles) - 1):
            if angles[i] < upper_angle < angles[i + 1]:
                angle1, angle2 = angles[i], angles[i + 1]
                limits1 = limit_map[str(angle1)]
                limits2 = limit_map[str(angle2)]
                
                # 线性插值
                ratio = (upper_angle - angle1) / (angle2 - angle1)
                min_interp = int(limits1[0] + ratio * (limits2[0] - limits1[0]))
                max_interp = int(limits1[1] + ratio * (limits2[1] - limits1[1]))
                
                return (min_interp, max_interp)
        
        return None
    
    def get_all_lower_limit_points(self) -> List[tuple]:
        """
        获取所有小臂限位数据点
        
        Returns:
            [(upper_angle, lower_min, lower_max), ...]
        """
        limit_map = self.data["servos"]["lower"]["limit_map"]
        points = []
        for angle_str, limits in limit_map.items():
            points.append((int(angle_str), limits[0], limits[1]))
        return sorted(points, key=lambda x: x[0])
    
    def clear_lower_limits(self):
        """清除所有小臂限位数据"""
        self.data["servos"]["lower"]["limit_map"] = {}
        self.data["servos"]["lower"]["calibrated"] = False
        print("已清除所有小臂限位数据")
    
    def print_summary(self):
        """打印数据摘要"""
        print("\n" + "="*50)
        print("校准数据摘要".center(50))
        print("="*50)
        
        for servo_key in ["base", "upper", "lower", "gripper"]:
            servo = self.data["servos"][servo_key]
            print(f"\n【{servo['name']}】({servo['type']})")
            print(f"  初始角度: {servo['initial_angle']}°")
            print(f"  限位范围: {servo.get('min_angle', '未校准')}° - {servo.get('max_angle', '未校准')}°")
            print(f"  校准状态: {'已校准' if servo.get('calibrated') else '未校准'}")
            
            if servo_key == "lower":
                limit_map = servo.get("limit_map", {})
                if limit_map:
                    print(f"  限位数据点: {len(limit_map)} 个")
        
        print("\n" + "="*50 + "\n")
