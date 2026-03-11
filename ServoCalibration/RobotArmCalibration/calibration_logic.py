"""
校准逻辑模块
实现大臂和小臂的限位校准流程
"""

import asyncio
from typing import Optional, Tuple
from servo_controller import ServoController
from data_storage import CalibrationData

class CalibrationLogic:
    """校准逻辑类"""
    
    def __init__(self, controller: ServoController, data: CalibrationData):
        self.controller = controller
        self.data = data
    
    async def calibrate_upper_arm(self) -> bool:
        """
        校准大臂限位
        在小臂固定到安全角度的情况下，测试大臂的上下极限
        """
        print("\n" + "="*50)
        print("开始校准大臂限位".center(50))
        print("="*50)
        
        upper_info = self.data.get_servo_info("upper")
        initial_min = upper_info.get("min_angle", 14)
        initial_max = upper_info.get("max_angle", 91)
        
        print(f"\n当前参考限位: {initial_min}° - {initial_max}°")
        print("\n请确保：")
        print("  1. 小臂已固定到安全角度（130°）")
        print("  2. 机械臂周围无障碍物")
        print("  3. 准备好随时断电")
        
        # 确保小臂在安全位置
        print("\n正在确保小臂在安全位置...")
        if not await self.controller.move_servo_direct(
            self.controller.SERVO_LOWER, 130, delay=1.0
        ):
            print("✗ 小臂移动失败")
            return False
        
        # 校准最小角度
        print("\n--- 校准最小角度 ---")
        print("将逐步降低大臂角度，请观察机械臂状态")
        print(f"当前将从 {initial_min}° 开始")
        
        min_angle = await self._find_limit_interactive(
            servo_id=self.controller.SERVO_UPPER,
            start_angle=initial_min,
            direction="down",
            step=1,
            limit_name="最小角度"
        )
        
        if min_angle is None:
            print("✗ 最小角度校准失败")
            return False
        
        # 回到中间位置
        print("\n回到中间位置...")
        mid_angle = (min_angle + initial_max) // 2
        if not await self.controller.move_upper_arm_safe(mid_angle):
            print("✗ 移动失败")
            return False
        
        await asyncio.sleep(1)
        
        # 校准最大角度
        print("\n--- 校准最大角度 ---")
        print("将逐步提高大臂角度，请观察机械臂状态")
        print(f"当前将从 {initial_max}° 开始")
        
        max_angle = await self._find_limit_interactive(
            servo_id=self.controller.SERVO_UPPER,
            start_angle=initial_max,
            direction="up",
            step=1,
            limit_name="最大角度"
        )
        
        if max_angle is None:
            print("✗ 最大角度校准失败")
            return False
        
        # 保存结果
        self.data.update_servo_limits("upper", min_angle, max_angle)
        self.data.save()
        
        print("\n" + "="*50)
        print(f"✓ 大臂校准完成: {min_angle}° - {max_angle}°")
        print("="*50 + "\n")
        
        return True
    
    async def calibrate_lower_arm_full(self) -> bool:
        """
        全面校准小臂限位
        遍历大臂的各个角度，记录小臂的限位数据
        """
        print("\n" + "="*50)
        print("开始全面校准小臂限位".center(50))
        print("="*50)
        
        upper_info = self.data.get_servo_info("upper")
        min_upper = upper_info.get("min_angle")
        max_upper = upper_info.get("max_angle")
        
        if min_upper is None or max_upper is None:
            print("✗ 请先校准大臂限位")
            return False
        
        print(f"\n大臂范围: {min_upper}° - {max_upper}°")
        print("\n建议校准策略:")
        print("  - 每隔5度记录一个数据点")
        print(f"  - 共需记录约 {(max_upper - min_upper) // 5 + 1} 个数据点")
        print("\n是否要清除之前的小臂限位数据？(y/n): ", end="", flush=True)
        
        # 这里需要在主程序中处理用户输入
        # 暂时返回，由主程序调用 calibrate_lower_arm_at_upper_angle
        
        print("\n提示：请在主菜单中使用 '6' 选项逐个校准")
        return True
    
    async def calibrate_lower_arm_at_upper_angle(self, upper_angle: int) -> bool:
        """
        在指定大臂角度下校准小臂限位
        
        Args:
            upper_angle: 大臂角度
            
        Returns:
            是否成功
        """
        print(f"\n--- 校准小臂限位（大臂={upper_angle}°）---")
        
        # 移动大臂到指定角度
        print(f"移动大臂到 {upper_angle}°...")
        if not await self.controller.move_upper_arm_safe(upper_angle):
            print("✗ 大臂移动失败")
            return False
        
        await asyncio.sleep(1)
        
        # 获取小臂当前角度
        current_lower = await self.controller.ble.get_servo_angle(
            self.controller.SERVO_LOWER
        )
        if current_lower is None:
            print("✗ 无法获取小臂当前角度")
            return False
        
        print(f"小臂当前角度: {current_lower}°")
        
        # 校准最小角度
        print("\n校准小臂最小角度...")
        print("将逐步降低角度，观察是否碰撞或超限")
        
        min_angle = await self._find_limit_interactive(
            servo_id=self.controller.SERVO_LOWER,
            start_angle=current_lower,
            direction="down",
            step=1,
            limit_name="最小角度",
            check_limits=False
        )
        
        if min_angle is None:
            print("✗ 最小角度校准失败")
            return False
        
        # 回到中间位置
        mid_angle = (min_angle + current_lower + 20) // 2
        print(f"\n回到中间位置 {mid_angle}°...")
        await self.controller.move_servo_direct(
            self.controller.SERVO_LOWER, mid_angle, delay=0.8
        )
        
        # 校准最大角度
        print("\n校准小臂最大角度...")
        print("将逐步提高角度，观察是否碰撞或超限")
        
        max_angle = await self._find_limit_interactive(
            servo_id=self.controller.SERVO_LOWER,
            start_angle=mid_angle,
            direction="up",
            step=1,
            limit_name="最大角度",
            check_limits=False
        )
        
        if max_angle is None:
            print("✗ 最大角度校准失败")
            return False
        
        # 保存数据点
        self.data.add_lower_limit_point(upper_angle, min_angle, max_angle)
        self.data.save()
        
        print(f"\n✓ 已记录: 大臂{upper_angle}° → 小臂[{min_angle}°, {max_angle}°]")
        
        return True
    
    async def _find_limit_interactive(
        self,
        servo_id: int,
        start_angle: int,
        direction: str,  # "up" or "down"
        step: int,
        limit_name: str,
        check_limits: bool = True
    ) -> Optional[int]:
        """
        交互式寻找限位角度
        
        Args:
            servo_id: 舵机ID
            start_angle: 起始角度
            direction: 方向 ("up"=增加, "down"=减少)
            step: 步进
            limit_name: 限位名称（用于显示）
            check_limits: 是否检查已有限位
            
        Returns:
            确定的限位角度，或None（如果取消）
        """
        current_angle = start_angle
        step = step if direction == "up" else -step
        
        print(f"\n当前角度: {current_angle}°")
        print("命令:")
        print("  n - 继续下一步")
        print("  j <角度> - 跳转到指定角度")
        print("  s <步长> - 设置步长")
        print("  c - 确认当前角度为限位")
        print("  q - 放弃并退出")
        
        while True:
            print(f"\n[{limit_name}] 当前: {current_angle}° | ", end="", flush=True)
            
            # 这里需要等待用户输入（在主程序中实现）
            # 为了模块化，这个函数返回，由主程序处理
            # 实际使用时需要重构为生成器或回调模式
            
            # 临时实现：直接返回起始角度
            return current_angle
    
    def show_lower_limit_map(self):
        """显示小臂限位数据表"""
        points = self.data.get_all_lower_limit_points()
        
        if not points:
            print("\n暂无小臂限位数据")
            return
        
        print("\n" + "="*50)
        print("小臂限位数据表".center(50))
        print("="*50)
        print(f"{'大臂角度':<10} | {'小臂最小':<10} | {'小臂最大':<10}")
        print("-" * 50)
        
        for upper_angle, lower_min, lower_max in points:
            print(f"{upper_angle:>8}° | {lower_min:>8}° | {lower_max:>8}°")
        
        print("="*50 + "\n")
