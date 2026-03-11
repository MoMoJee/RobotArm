"""
舵机机械故障诊断程序
测试舵机是否有单向打滑或齿轮损坏
"""

import asyncio
from ble_communication import BLECommunicator

async def test_servo_bidirectional():
    """测试舵机双向阻力"""
    
    ble = BLECommunicator()
    
    print("="*60)
    print("舵机双向阻力测试")
    print("="*60)
    
    # 连接
    if not await ble.connect():
        print("连接失败")
        return
    
    print("\n【测试步骤】")
    print("1. 确保只连接了要测试的舵机")
    print("2. 程序会设置舵机到90度")
    print("3. 请手动掰动舵机，测试两个方向的阻力")
    print()
    
    # 测试小臂舵机（ID=2）
    servo_id = int(input("输入要测试的舵机ID (0=底座,1=大臂,2=小臂,3=夹爪): "))
    
    test_angles = [90, 120, 150]
    
    for angle in test_angles:
        print(f"\n{'='*60}")
        print(f"设置舵机到 {angle}°")
        print(f"{'='*60}")
        
        # 设置角度
        await ble.set_servo_angle(servo_id, angle)
        await asyncio.sleep(1)
        
        print(f"\n现在舵机应该锁定在 {angle}°")
        print("\n请测试：")
        print(f"  1. 向小角度方向掰动（朝向0°）- 感觉阻力如何？")
        print(f"  2. 向大角度方向掰动（朝向180°）- 感觉阻力如何？")
        print()
        
        input("完成测试后按回车继续...")
        
        # 记录结果
        print("\n阻力对比：")
        resistance_down = input("  向小角度方向阻力 (大/中/小): ").strip()
        resistance_up = input("  向大角度方向阻力 (大/中/小): ").strip()
        
        if resistance_down.lower() != resistance_up.lower():
            print(f"\n⚠️  警告：两个方向阻力不对称！")
            print(f"     向小: {resistance_down}, 向大: {resistance_up}")
            print(f"     这表明舵机内部机械结构可能损坏！")
        else:
            print(f"\n✓ 正常：两个方向阻力相近 ({resistance_down})")
    
    print("\n" + "="*60)
    print("测试完成")
    print("="*60)
    
    print("\n【诊断结果】")
    print("如果两个方向阻力明显不同：")
    print("  → 舵机内部齿轮损坏（单向打滑）")
    print("  → 建议更换舵机")
    print()
    print("如果两个方向阻力相近：")
    print("  → 舵机本身正常")
    print("  → 检查机械结构或重力影响")
    
    await ble.disconnect()


async def test_servo_movement():
    """测试舵机实际移动能力"""
    
    ble = BLECommunicator()
    
    print("\n" + "="*60)
    print("舵机移动能力测试")
    print("="*60)
    
    if not await ble.connect():
        print("连接失败")
        return
    
    servo_id = int(input("\n输入要测试的舵机ID: "))
    
    print("\n【测试序列】")
    print("舵机会在各个角度之间移动")
    print("观察是否所有方向都能正常移动\n")
    
    # 测试序列：大幅度来回摆动
    test_sequence = [
        (90, "中间位置"),
        (0, "最小角度"),
        (180, "最大角度"),
        (0, "返回最小"),
        (180, "返回最大"),
        (90, "回到中间"),
        (45, "向小角度"),
        (135, "向大角度"),
        (90, "最终中间"),
    ]
    
    for angle, description in test_sequence:
        print(f"\n目标: {angle}° ({description})")
        await ble.set_servo_angle(servo_id, angle)
        await asyncio.sleep(2)
        
        # 询问是否到位
        arrived = input("  舵机是否到达目标位置？(y/n): ").strip().lower()
        if arrived != 'y':
            print(f"  ⚠️ 舵机未能到达 {angle}°！")
    
    print("\n" + "="*60)
    print("如果某些角度无法到达，可能是：")
    print("  1. 机械限位阻挡")
    print("  2. 舵机内部损坏")
    print("  3. 负载过大")
    print("="*60)
    
    await ble.disconnect()


async def main():
    print("选择测试类型：")
    print("1 - 双向阻力测试（手动掰动）")
    print("2 - 移动能力测试（自动运动）")
    print("3 - 两者都测试")
    
    choice = input("\n请选择 (1/2/3): ").strip()
    
    if choice == '1':
        await test_servo_bidirectional()
    elif choice == '2':
        await test_servo_movement()
    elif choice == '3':
        await test_servo_bidirectional()
        await test_servo_movement()
    else:
        print("无效选择")


if __name__ == "__main__":
    asyncio.run(main())
