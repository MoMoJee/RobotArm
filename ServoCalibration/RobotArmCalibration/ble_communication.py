"""
BLE通信模块
负责与ESP32建立连接并发送/接收命令
"""

import asyncio
from bleak import BleakClient, BleakScanner
from typing import Optional, Callable
import time

# BLE UUID配置（与Arduino代码中的UUID一致）
SERVICE_UUID = "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
CHARACTERISTIC_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a8"

class BLECommunicator:
    """BLE通信类"""
    
    def __init__(self, device_name: str = "RobotArm_Calibrator"):
        self.device_name = device_name
        self.client: Optional[BleakClient] = None
        self.device_address: Optional[str] = None
        self.response_callback: Optional[Callable] = None
        self.last_response: str = ""
        self.response_received = asyncio.Event()
        
    async def scan_devices(self, timeout: float = 5.0) -> list:
        """扫描附近的BLE设备"""
        print(f"正在扫描BLE设备（{timeout}秒）...")
        devices = await BleakScanner.discover(timeout=timeout)
        return devices
    
    async def find_device(self, timeout: float = 10.0) -> bool:
        """查找目标设备"""
        print(f"正在查找设备: {self.device_name}")
        devices = await self.scan_devices(timeout)
        
        for device in devices:
            if device.name == self.device_name:
                self.device_address = device.address
                print(f"✓ 找到设备: {device.name} ({device.address})")
                return True
        
        print(f"✗ 未找到设备: {self.device_name}")
        print("\n扫描到的设备:")
        for device in devices:
            print(f"  - {device.name or '未命名'} ({device.address})")
        return False
    
    async def connect(self) -> bool:
        """连接到设备"""
        if not self.device_address:
            if not await self.find_device():
                return False
        
        try:
            print(f"正在连接到 {self.device_address}...")
            self.client = BleakClient(self.device_address)
            await self.client.connect()
            
            # 启动通知
            await self.client.start_notify(
                CHARACTERISTIC_UUID,
                self._notification_handler
            )
            
            print("✓ 已连接到设备")
            
            # 发送PING测试连接
            await asyncio.sleep(0.5)  # 等待连接稳定
            response = await self.send_command("PING", timeout=2.0)
            if response == "PONG":
                print("✓ 连接测试成功")
                return True
            else:
                print("✗ 连接测试失败")
                return False
                
        except Exception as e:
            print(f"✗ 连接失败: {e}")
            return False
    
    async def disconnect(self):
        """断开连接"""
        if self.client and self.client.is_connected:
            await self.client.disconnect()
            print("已断开连接")
    
    def _notification_handler(self, sender, data: bytearray):
        """处理接收到的通知"""
        try:
            response = data.decode('utf-8').strip()
            self.last_response = response
            self.response_received.set()
            
            if self.response_callback:
                self.response_callback(response)
        except Exception as e:
            print(f"处理响应时出错: {e}")
    
    async def send_command(self, command: str, timeout: float = 5.0) -> str:
        """
        发送命令并等待响应
        
        Args:
            command: 要发送的命令
            timeout: 等待响应的超时时间（秒）
            
        Returns:
            响应字符串，超时则返回空字符串
        """
        if not self.client or not self.client.is_connected:
            print("✗ 未连接到设备")
            return ""
        
        try:
            # 清除之前的响应
            self.response_received.clear()
            self.last_response = ""
            
            # 发送命令
            await self.client.write_gatt_char(
                CHARACTERISTIC_UUID,
                command.encode('utf-8')
            )
            
            # 等待响应
            try:
                await asyncio.wait_for(
                    self.response_received.wait(),
                    timeout=timeout
                )
                return self.last_response
            except asyncio.TimeoutError:
                print(f"✗ 等待响应超时")
                return ""
                
        except Exception as e:
            print(f"✗ 发送命令失败: {e}")
            return ""
    
    async def set_servo_angle(self, servo_id: int, angle: int) -> bool:
        """
        设置舵机角度
        
        Args:
            servo_id: 舵机ID (0=底座, 1=大臂, 2=小臂, 3=夹爪)
            angle: 目标角度 (0-180)
            
        Returns:
            是否成功
        """
        command = f"SET,{servo_id},{angle}"
        response = await self.send_command(command)
        return response.startswith("OK:")
    
    async def get_servo_angle(self, servo_id: int) -> Optional[int]:
        """
        获取舵机当前角度
        
        Args:
            servo_id: 舵机ID
            
        Returns:
            当前角度，失败返回None
        """
        command = f"GET,{servo_id}"
        response = await self.send_command(command)
        
        if response.startswith("ANGLE:"):
            try:
                # 解析响应: ANGLE:0=90
                parts = response.split("=")
                if len(parts) == 2:
                    return int(parts[1])
            except ValueError:
                pass
        return None
    
    async def get_all_angles(self) -> Optional[list]:
        """
        获取所有舵机角度
        
        Returns:
            角度列表 [底座, 大臂, 小臂, 夹爪]，失败返回None
        """
        response = await self.send_command("GETALL")
        
        if response.startswith("ANGLES:"):
            try:
                # 解析响应: ANGLES:90,30,130,120
                angles_str = response.split(":")[1]
                angles = [int(a) for a in angles_str.split(",")]
                return angles
            except (ValueError, IndexError):
                pass
        return None
    
    async def init_servos(self) -> bool:
        """初始化所有舵机到初始位置"""
        response = await self.send_command("INIT")
        return response.startswith("OK:")
    
    def is_connected(self) -> bool:
        """检查是否已连接"""
        return self.client is not None and self.client.is_connected
