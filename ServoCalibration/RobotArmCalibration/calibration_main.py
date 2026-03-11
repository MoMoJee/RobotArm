"""
机械臂舵机校准程序 - 主程序
通过命令行交互式控制机械臂进行限位校准
"""

import asyncio
import sys
from colorama import init, Fore, Style
from ble_communication import BLECommunicator
from data_storage import CalibrationData
from servo_controller import ServoController
from calibration_logic import CalibrationLogic

# 初始化colorama（Windows彩色输出支持）
init(autoreset=True)

class CalibrationApp:
    """校准应用主类"""
    
    def __init__(self):
        self.ble = BLECommunicator()
        self.data = CalibrationData()
        self.controller = ServoController(self.ble, self.data)
        self.calibration = CalibrationLogic(self.controller, self.data)
        self.running = False
    
    def print_header(self):
        """打印程序头部"""
        print("\n" + Fore.CYAN + "="*60)
        print(Fore.CYAN + "    机械臂舵机校准程序 v1.0".center(60))
        print(Fore.CYAN + "="*60 + Style.RESET_ALL)
    
    def print_menu(self):
        """打印主菜单"""
        print("\n" + Fore.YELLOW + "【主菜单】" + Style.RESET_ALL)
        print("  " + Fore.GREEN + "1" + Style.RESET_ALL + " - 查看当前状态")
        print("  " + Fore.GREEN + "2" + Style.RESET_ALL + " - 初始化所有舵机")
        print("  " + Fore.GREEN + "3" + Style.RESET_ALL + " - 手动控制舵机")
        print("  " + Fore.GREEN + "4" + Style.RESET_ALL + " - 校准大臂限位")
        print("  " + Fore.GREEN + "5" + Style.RESET_ALL + " - 校准小臂限位（单个大臂角度）")
        print("  " + Fore.GREEN + "6" + Style.RESET_ALL + " - 查看小臂限位数据表")
        print("  " + Fore.GREEN + "7" + Style.RESET_ALL + " - 查看校准数据摘要")
        print("  " + Fore.GREEN + "8" + Style.RESET_ALL + " - 清除小臂限位数据")
        print("  " + Fore.GREEN + "9" + Style.RESET_ALL + " - 手动保存数据")
        print("  " + Fore.GREEN + "0" + Style.RESET_ALL + " - 退出程序")
    
    async def connect_device(self) -> bool:
        """连接到设备"""
        print("\n" + Fore.YELLOW + "正在连接设备..." + Style.RESET_ALL)
        
        if await self.ble.connect():
            print(Fore.GREEN + "设备连接成功" + Style.RESET_ALL)
            return True
        else:
            print(Fore.RED + "设备连接失败" + Style.RESET_ALL)
            return False
    
    async def show_status(self):
        """显示当前状态"""
        print("\n" + Fore.CYAN + "【当前状态】" + Style.RESET_ALL)
        
        # 获取所有角度
        angles = await self.controller.get_current_angles()
        if angles:
            print(f"  底座旋转: {angles['base']}°")
            print(f"  大臂俯仰: {angles['upper']}°")
            print(f"  小臂俯仰: {angles['lower']}°")
            print(f"  末端夹爪: {angles['gripper']}°")
        else:
            print(Fore.RED + "  ✗ 无法获取舵机状态" + Style.RESET_ALL)
    
    async def manual_control(self):
        """手动控制舵机"""
        print("\n" + Fore.CYAN + "【手动控制模式】" + Style.RESET_ALL)
        print("舵机列表:")
        print("  0 - 底座旋转")
        print("  1 - 大臂俯仰")
        print("  2 - 小臂俯仰")
        print("  3 - 末端夹爪")
        print("输入 'q' 返回主菜单")
        
        while True:
            try:
                command = input("\n请输入命令 (格式: 舵机ID,角度 或 q): ").strip()
                
                if command.lower() == 'q':
                    break
                
                parts = command.split(',')
                if len(parts) != 2:
                    print(Fore.RED + "格式错误，请使用: 舵机ID,角度" + Style.RESET_ALL)
                    continue
                
                servo_id = int(parts[0])
                angle = int(parts[1])
                
                if servo_id < 0 or servo_id > 3:
                    print(Fore.RED + "舵机ID必须是0-3" + Style.RESET_ALL)
                    continue
                
                if angle < 0 or angle > 180:
                    print(Fore.RED + "角度必须是0-180" + Style.RESET_ALL)
                    continue
                
                # 对于大臂，使用安全移动
                if servo_id == 1:
                    success = await self.controller.move_upper_arm_safe(angle)
                else:
                    success = await self.controller.move_servo_direct(
                        servo_id, angle, delay=0.5
                    )
                
                if success:
                    print(Fore.GREEN + f"舵机{servo_id}已移动到{angle}°" + Style.RESET_ALL)
                else:
                    print(Fore.RED + "移动失败" + Style.RESET_ALL)
                    
            except ValueError:
                print(Fore.RED + "输入错误，请输入数字" + Style.RESET_ALL)
            except KeyboardInterrupt:
                print("\n返回主菜单")
                break
    
    async def calibrate_upper_interactive(self):
        """交互式校准大臂"""
        print("\n" + Fore.CYAN + "【校准大臂限位】" + Style.RESET_ALL)
        
        upper_info = self.data.get_servo_info("upper")
        current_min = upper_info.get("min_angle", 14)
        current_max = upper_info.get("max_angle", 91)
        
        print(f"当前限位: {current_min}° - {current_max}°")
        print("\n准备工作:")
        print("  1. 确保小臂在安全位置")
        print("  2. 清空机械臂周围区域")
        print("  3. 准备好随时断电")
        
        confirm = input("\n是否继续? (y/n): ").strip().lower()
        if confirm != 'y':
            print("已取消")
            return
        
        # 确保小臂在安全位置
        print("\n将小臂移到安全位置...")
        await self.controller.move_servo_direct(
            self.controller.SERVO_LOWER, 130, delay=1.0
        )
        
        # 校准最小角度
        print("\n" + Fore.YELLOW + "--- 校准最小角度 ---" + Style.RESET_ALL)
        min_angle = await self._find_limit_manual(1, current_min, "down")
        
        if min_angle is None:
            print(Fore.RED + "已取消" + Style.RESET_ALL)
            return
        
        # 回到中间
        mid = (min_angle + current_max) // 2
        print(f"\n回到中间位置 {mid}°...")
        await self.controller.move_upper_arm_safe(mid)
        await asyncio.sleep(1)
        
        # 校准最大角度
        print("\n" + Fore.YELLOW + "--- 校准最大角度 ---" + Style.RESET_ALL)
        max_angle = await self._find_limit_manual(1, current_max, "up")
        
        if max_angle is None:
            print(Fore.RED + "已取消" + Style.RESET_ALL)
            return
        
        # 保存
        self.data.update_servo_limits("upper", min_angle, max_angle)
        if self.data.save():
            print(Fore.GREEN + "\n✓ 数据已自动保存到文件" + Style.RESET_ALL)
        
        print("\n" + Fore.GREEN + "="*50)
        print(f"✓ 大臂校准完成: {min_angle}° - {max_angle}°".center(50))
        print("="*50 + Style.RESET_ALL)
    
    async def calibrate_lower_at_angle(self):
        """在指定大臂角度校准小臂"""
        print("\n" + Fore.CYAN + "【校准小臂限位】" + Style.RESET_ALL)
        
        upper_info = self.data.get_servo_info("upper")
        min_upper = upper_info.get("min_angle")
        max_upper = upper_info.get("max_angle")
        
        if min_upper is None or max_upper is None:
            print(Fore.RED + "请先校准大臂限位" + Style.RESET_ALL)
            return
        
        print(f"大臂限位范围: {min_upper}° - {max_upper}°")
        
        # 显示已有数据点
        points = self.data.get_all_lower_limit_points()
        if points:
            print("\n已记录的数据点:")
            for upper, lower_min, lower_max in points:
                print(f"  大臂{upper}° → 小臂[{lower_min}°, {lower_max}°]")
        
        try:
            upper_angle = int(input(f"\n请输入大臂角度 ({min_upper}-{max_upper}): "))
            
            if upper_angle < min_upper or upper_angle > max_upper:
                print(Fore.RED + "角度超出范围" + Style.RESET_ALL)
                return
            
            # 移动大臂
            print(f"\n移动大臂到 {upper_angle}°...")
            if not await self.controller.move_upper_arm_safe(upper_angle):
                print(Fore.RED + "✗ 移动失败" + Style.RESET_ALL)
                return
            
            await asyncio.sleep(1)
            
            # 校准小臂最小角度
            print("\n" + Fore.YELLOW + "--- 校准小臂最小角度 ---" + Style.RESET_ALL)
            current_lower = await self.ble.get_servo_angle(2)
            min_angle = await self._find_limit_manual(2, current_lower or 130, "down")
            
            if min_angle is None:
                print(Fore.RED + "已取消" + Style.RESET_ALL)
                return
            
            # 回到中间
            mid = min_angle + 20
            print(f"\n回到 {mid}°...")
            await self.controller.move_servo_direct(2, mid, delay=0.8)
            
            # 校准小臂最大角度
            print("\n" + Fore.YELLOW + "--- 校准小臂最大角度 ---" + Style.RESET_ALL)
            max_angle = await self._find_limit_manual(2, mid, "up")
            
            if max_angle is None:
                print(Fore.RED + "已取消" + Style.RESET_ALL)
                return
            
            # 保存数据点
            self.data.add_lower_limit_point(upper_angle, min_angle, max_angle)
            if self.data.save():
                print(Fore.GREEN + "✓ 数据已自动保存" + Style.RESET_ALL)
            
            print(Fore.GREEN + f"\n✓ 已记录: 大臂{upper_angle}° → 小臂[{min_angle}°, {max_angle}°]" + Style.RESET_ALL)
            
        except ValueError:
            print(Fore.RED + "输入错误" + Style.RESET_ALL)
        except KeyboardInterrupt:
            print("\n已取消")
    
    async def _find_limit_manual(self, servo_id: int, start_angle: int, 
                                  direction: str) -> int:
        """
        手动查找限位
        
        Args:
            servo_id: 舵机ID
            start_angle: 起始角度
            direction: "up" 或 "down"
        
        Returns:
            限位角度，或None（取消）
        """
        current = start_angle
        step = 1 if direction == "up" else -1
        
        print(f"\n从 {current}° 开始")
        print("命令: n=下一步, j <角度>=跳转, s <步长>=设置步长, c=确认, q=取消")
        
        custom_step = step
        
        while True:
            try:
                cmd = input(f"\n[{current}°] 命令: ").strip().lower()
                
                if cmd == 'n':
                    # 下一步
                    current += custom_step
                    if servo_id == 1:  # 大臂
                        success = await self.controller.move_upper_arm_safe(current)
                    else:
                        success = await self.controller.move_servo_direct(
                            servo_id, current, delay=0.5
                        )
                    
                    if not success:
                        print(Fore.RED + "移动失败" + Style.RESET_ALL)
                        current -= custom_step
                    else:
                        print(Fore.GREEN + f"已移动到 {current}°" + Style.RESET_ALL)
                
                elif cmd.startswith('j '):
                    # 跳转
                    try:
                        target = int(cmd.split()[1])
                        if servo_id == 1:
                            success = await self.controller.move_upper_arm_safe(target)
                        else:
                            success = await self.controller.move_servo_direct(
                                servo_id, target, delay=0.5
                            )
                        
                        if success:
                            current = target
                            print(Fore.GREEN + f"已跳转到 {current}°" + Style.RESET_ALL)
                        else:
                            print(Fore.RED + "移动失败" + Style.RESET_ALL)
                    except (ValueError, IndexError):
                        print(Fore.RED + "格式错误，使用: j <角度>" + Style.RESET_ALL)
                
                elif cmd.startswith('s '):
                    # 设置步长
                    try:
                        new_step = int(cmd.split()[1])
                        custom_step = new_step if direction == "up" else -new_step
                        print(Fore.GREEN + f"步长已设置为 {abs(custom_step)}" + Style.RESET_ALL)
                    except (ValueError, IndexError):
                        print(Fore.RED + "格式错误，使用: s <步长>" + Style.RESET_ALL)
                
                elif cmd == 'c':
                    # 确认
                    print(Fore.GREEN + f"确认限位角度: {current}°" + Style.RESET_ALL)
                    return current
                
                elif cmd == 'q':
                    # 取消
                    return None
                
                else:
                    print(Fore.RED + "未知命令" + Style.RESET_ALL)
                    
            except KeyboardInterrupt:
                print("\n已取消")
                return None
    
    async def run(self):
        """运行主程序"""
        self.running = True
        self.print_header()
        
        # 连接设备
        if not await self.connect_device():
            print(Fore.RED + "\n无法连接到设备，程序退出" + Style.RESET_ALL)
            return
        
        # 主循环
        try:
            while self.running:
                self.print_menu()
                choice = input("\n请选择操作: ").strip()
                
                if choice == '1':
                    await self.show_status()
                
                elif choice == '2':
                    print("\n初始化所有舵机...")
                    if await self.controller.initialize_all():
                        print(Fore.GREEN + "初始化完成" + Style.RESET_ALL)
                    else:
                        print(Fore.RED + "初始化失败" + Style.RESET_ALL)
                
                elif choice == '3':
                    await self.manual_control()
                
                elif choice == '4':
                    await self.calibrate_upper_interactive()
                
                elif choice == '5':
                    await self.calibrate_lower_at_angle()
                
                elif choice == '6':
                    self.calibration.show_lower_limit_map()
                
                elif choice == '7':
                    self.data.print_summary()
                
                elif choice == '8':
                    confirm = input("确认清除所有小臂限位数据? (y/n): ").strip().lower()
                    if confirm == 'y':
                        self.data.clear_lower_limits()
                        if self.data.save():
                            print(Fore.GREEN + "✓ 已清除并保存" + Style.RESET_ALL)
                
                elif choice == '9':
                    if self.data.save():
                        print(Fore.GREEN + f"✓ 数据已保存到: {self.data.data_file}" + Style.RESET_ALL)
                    else:
                        print(Fore.RED + "✗ 保存失败" + Style.RESET_ALL)
                
                elif choice == '0':
                    print("\n退出程序...")
                    self.running = False
                
                else:
                    print(Fore.RED + "无效选择" + Style.RESET_ALL)
        
        except KeyboardInterrupt:
            print("\n\n程序被中断")
        
        finally:
            # 断开连接
            await self.ble.disconnect()
            print(Fore.CYAN + "\n再见！" + Style.RESET_ALL)


async def main():
    """主函数"""
    app = CalibrationApp()
    await app.run()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n程序已退出")
        sys.exit(0)
