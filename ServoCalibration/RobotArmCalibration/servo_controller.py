"""
舵机控制逻辑模块
实现智能舵机控制，包括安全移动、避免死区等
"""

import asyncio
from typing import Optional
from ble_communication import BLECommunicator
from data_storage import CalibrationData

class ServoController:
    """舵机控制器"""
    
    def __init__(self, ble: BLECommunicator, data: CalibrationData):
        self.ble = ble
        self.data = data
        
        # 舵机ID
        self.SERVO_BASE = CalibrationData.SERVO_BASE
        self.SERVO_UPPER = CalibrationData.SERVO_UPPER
        self.SERVO_LOWER = CalibrationData.SERVO_LOWER
        self.SERVO_GRIPPER = CalibrationData.SERVO_GRIPPER
    
    async def move_servo_direct(self, servo_id: int, angle: int, delay: float = 0.5) -> bool:
        """
        直接移动舵机到指定角度
        
        Args:
            servo_id: 舵机ID
            angle: 目标角度
            delay: 移动后的延迟时间（秒）
            
        Returns:
            是否成功
        """
        success = await self.ble.set_servo_angle(servo_id, angle)
        if success:
            await asyncio.sleep(delay)  # 等待舵机移动到位
        return success
    
    async def move_upper_arm_safe(self, target_angle: int, 
                                   current_angle: Optional[int] = None) -> bool:
        """
        安全移动大臂（避免死区问题）
        策略：先让小臂回到安全角度，然后大臂先移到远离目标的角度，再移到目标角度
        
        Args:
            target_angle: 目标角度
            current_angle: 当前角度（如果为None，会自动获取）
            
        Returns:
            是否成功
        """
        # 获取配置
        upper_info = self.data.get_servo_info("upper")
        lower_info = self.data.get_servo_info("lower")
        safe_angle = lower_info.get("safe_angle", 130)
        min_upper = upper_info.get("min_angle", 14)
        max_upper = upper_info.get("max_angle", 91)
        
        # 检查目标角度是否合法
        if target_angle < min_upper or target_angle > max_upper:
            print(f"✗ 目标角度{target_angle}°超出大臂限位范围[{min_upper}°, {max_upper}°]")
            return False
        
        # 获取当前角度
        if current_angle is None:
            current_angle = await self.ble.get_servo_angle(self.SERVO_UPPER)
            if current_angle is None:
                print("✗ 无法获取大臂当前角度")
                return False
        
        print(f"安全移动大臂: {current_angle}° → {target_angle}°")
        
        # 步骤1: 小臂回到安全角度
        print(f"  1. 小臂回到安全角度 {safe_angle}°")
        if not await self.move_servo_direct(self.SERVO_LOWER, safe_angle, delay=0.8):
            print("  ✗ 小臂移动失败")
            return False
        
        # 步骤2: 计算中间角度（远离目标，但不超限）
        if abs(target_angle - current_angle) > 5:  # 如果移动距离较大
            if target_angle > current_angle:
                # 向上移动，先往下移一段
                intermediate_angle = max(min_upper, current_angle - 10)
            else:
                # 向下移动，先往上移一段
                intermediate_angle = min(max_upper, current_angle + 10)
            
            print(f"  2. 大臂先移到中间位置 {intermediate_angle}°")
            if not await self.move_servo_direct(self.SERVO_UPPER, intermediate_angle, delay=0.8):
                print("  ✗ 大臂中间移动失败")
                return False
        
        # 步骤3: 移动到目标角度
        print(f"  3. 大臂移到目标位置 {target_angle}°")
        if not await self.move_servo_direct(self.SERVO_UPPER, target_angle, delay=0.8):
            print("  ✗ 大臂目标移动失败")
            return False
        
        print("✓ 大臂移动完成")
        return True
    
    async def move_lower_arm(self, target_angle: int, 
                            upper_angle: Optional[int] = None,
                            check_limits: bool = True) -> bool:
        """
        移动小臂
        
        Args:
            target_angle: 目标角度
            upper_angle: 当前大臂角度（如果为None，会自动获取）
            check_limits: 是否检查限位
            
        Returns:
            是否成功
        """
        # 获取大臂角度
        if upper_angle is None:
            upper_angle = await self.ble.get_servo_angle(self.SERVO_UPPER)
            if upper_angle is None:
                print("✗ 无法获取大臂当前角度")
                return False
        
        # 检查限位
        if check_limits:
            limits = self.data.get_lower_limits(upper_angle)
            if limits:
                min_angle, max_angle = limits
                if target_angle < min_angle or target_angle > max_angle:
                    print(f"✗ 目标角度{target_angle}°超出当前限位[{min_angle}°, {max_angle}°]")
                    print(f"  （大臂角度: {upper_angle}°）")
                    return False
        
        # 移动小臂
        print(f"移动小臂到 {target_angle}°")
        return await self.move_servo_direct(self.SERVO_LOWER, target_angle, delay=0.5)
    
    async def get_current_angles(self) -> Optional[dict]:
        """
        获取当前所有舵机角度
        
        Returns:
            {"base": angle, "upper": angle, "lower": angle, "gripper": angle}
        """
        angles = await self.ble.get_all_angles()
        if angles and len(angles) == 4:
            return {
                "base": angles[0],
                "upper": angles[1],
                "lower": angles[2],
                "gripper": angles[3]
            }
        return None
    
    async def initialize_all(self) -> bool:
        """初始化所有舵机到初始位置"""
        print("初始化所有舵机...")
        success = await self.ble.init_servos()
        if success:
            await asyncio.sleep(1.5)  # 等待所有舵机移动完成
            print("✓ 初始化完成")
        return success
    
    async def move_to_calibration_position(self) -> bool:
        """
        移动到校准位置
        底座90°，大臂30°，小臂130°，夹爪120°
        """
        print("移动到校准位置...")
        
        # 按顺序移动（先小臂，再大臂，避免碰撞）
        steps = [
            (self.SERVO_GRIPPER, 120, "夹爪"),
            (self.SERVO_LOWER, 130, "小臂"),
            (self.SERVO_UPPER, 30, "大臂"),
            (self.SERVO_BASE, 90, "底座"),
        ]
        
        for servo_id, angle, name in steps:
            print(f"  {name} → {angle}°")
            if not await self.move_servo_direct(servo_id, angle, delay=0.6):
                print(f"  ✗ {name}移动失败")
                return False
        
        print("✓ 已到达校准位置")
        return True
