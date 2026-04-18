"""
SO100 Custom Motor Driver
适配非标准STS3215的电机
"""

import serial
import struct
import time
from typing import Optional, Dict, List


class SCServoMotor:
    """SCServo 电机基础类"""
    
    # 指令
    PING = 0x01
    READ_DATA = 0x02
    WRITE_DATA = 0x03
    REG_WRITE = 0x04
    ACTION = 0x05
    SYNC_WRITE = 0x83
    
    # 地址
    P_MODEL_NUMBER = 0x14
    P_MOVING_SPEED = 0x20
    P_PRESENT_POSITION = 0x24
    P_PRESENT_SPEED = 0x26
    P_PRESENT_LOAD = 0x28
    P_PRESENT_VOLTAGE = 0x2A
    P_PRESENT_TEMPERATURE = 0x2B
    P_MOVING = 0x2E
    P_LOCK = 0x2F
    
    # 舵机参数 (0x00-0x0B, 12字节)
    P_MIN_POSITION_LIMIT_L = 0x06
    P_MAX_POSITION_LIMIT_L = 0x08
    P_MAX_TORQUE_L = 0x0E
    
    # 控制 (0x10-0x1B, 12字节)
    P_TORQUE_ENABLE = 0x28
    P_GOAL_POSITION_L = 0x2E
    P_GOAL_SPEED_L = 0x32
    
    # 反馈 (0x3D-0x49, 13字节)
    P_PRESENT_POSITION_L = 0x3D
    P_PRESENT_SPEED_L = 0x41
    P_PRESENT_LOAD_L = 0x43
    
    def __init__(self, port: str, baudrate: int = 1000000):
        self.port = port
        self.baudrate = baudrate
        self.serial = serial.Serial(port, baudrate, timeout=0.5)
        self.motor_ids: List[int] = []
        
    def _calc_checksum(self, data: bytes) -> int:
        """计算校验和"""
        return (~sum(data[2:])) & 0xFF
    
    def ping(self, motor_id: int) -> bool:
        """Ping 电机"""
        cmd = bytes([0xFF, 0xFF, motor_id, 0x02, self.PING, 0x00])
        checksum = self._calc_checksum(cmd)
        cmd = cmd + bytes([checksum])
        
        self.serial.write(cmd)
        time.sleep(0.05)
        resp = self.serial.read(20)
        
        return len(resp) > 5 and resp[2] == motor_id
    
    def read_position(self, motor_id: int) -> Optional[int]:
        """读取位置"""
        cmd = bytes([0xFF, 0xFF, motor_id, 0x04, self.READ_DATA, 
                     self.P_PRESENT_POSITION_L, 0x02, 0x00])
        checksum = self._calc_checksum(cmd)
        cmd = cmd + bytes([checksum])
        
        self.serial.write(cmd)
        time.sleep(0.03)
        resp = self.serial.read(20)
        
        if len(resp) >= 8:
            return struct.unpack('<H', resp[5:7])[0]
        return None
    
    def write_position(self, motor_id: int, position: int, speed: int = 1000) -> bool:
        """写入位置"""
        # 组包
        cmd = bytes([0xFF, 0xFF, motor_id, 0x07, self.WRITE_DATA,
                     self.P_GOAL_POSITION_L])
        cmd += struct.pack('<H', position)
        cmd += struct.pack('<H', speed)
        checksum = self._calc_checksum(cmd)
        cmd = cmd + bytes([checksum])
        
        self.serial.write(cmd)
        time.sleep(0.03)
        resp = self.serial.read(10)
        
        return len(resp) > 0
    
    def enable_torque(self, motor_id: int, enable: bool = True) -> bool:
        """启用/禁用扭矩"""
        cmd = bytes([0xFF, 0xFF, motor_id, 0x05, self.WRITE_DATA,
                     self.P_TORQUE_ENABLE, 0x01 if enable else 0x00, 0x00])
        checksum = self._calc_checksum(cmd)
        cmd = cmd + bytes([checksum])
        
        self.serial.write(cmd)
        time.sleep(0.03)
        resp = self.serial.read(10)
        
        return len(resp) > 0
    
    def scan_motors(self, max_id: int = 10) -> List[int]:
        """扫描所有电机"""
        found = []
        for mid in range(1, max_id + 1):
            if self.ping(mid):
                found.append(mid)
                print(f"  找到电机 ID: {mid}")
        return found
    
    def read_all_positions(self) -> Dict[int, int]:
        """读取所有电机位置"""
        positions = {}
        for mid in self.motor_ids:
            pos = self.read_position(mid)
            if pos is not None:
                positions[mid] = pos
        return positions
    
    def close(self):
        """关闭串口"""
        self.serial.close()


class SO100Robot:
    """SO100 机械臂控制器"""
    
    # 电机ID映射 (标准SO100配置)
    MOTOR_NAMES = {
        1: 'shoulder_pan',
        2: 'shoulder_lift', 
        3: 'elbow_flex',
        4: 'wrist_flex',
        5: 'wrist_roll',
        6: 'gripper'
    }
    
    def __init__(self, port: str = '/dev/ttyACM0'):
        self.driver = SCServoMotor(port)
        self.motor_ids: List[int] = []
        
    def connect(self) -> bool:
        """连接机械臂"""
        print("扫描电机...")
        self.motor_ids = self.driver.scan_motors()
        
        if not self.motor_ids:
            print("未找到电机!")
            return False
        
        print(f"找到 {len(self.motor_ids)} 个电机: {self.motor_ids}")
        
        # 启用所有电机扭矩
        for mid in self.motor_ids:
            self.driver.enable_torque(mid, True)
        
        return True
    
    def get_observation(self) -> Dict:
        """获取观测数据"""
        positions = self.driver.read_all_positions()
        
        # 构建标准格式的观测
        joint_names = [self.MOTOR_NAMES.get(i, f'motor_{i}') for i in self.motor_ids]
        joint_positions = [positions.get(i, 0) for i in self.motor_ids]
        
        return {
            'joint_names': joint_names,
            'joint_positions': joint_positions,
            'joint_velocities': [0] * len(joint_positions)
        }
    
    def send_action(self, positions: List[float]):
        """发送动作"""
        for i, mid in enumerate(self.motor_ids):
            if i < len(positions):
                self.driver.write_position(mid, int(positions[i]))
    
    def disconnect(self):
        """断开连接"""
        for mid in self.motor_ids:
            self.driver.enable_torque(mid, False)
        self.driver.close()


def test():
    """测试函数"""
    print("=== SO100 驱动测试 ===\n")
    
    robot = SO100Robot('/dev/ttyACM0')
    
    if robot.connect():
        print("\n读取位置...")
        obs = robot.get_observation()
        print(f"关节名称: {obs['joint_names']}")
        print(f"关节位置: {obs['joint_positions']}")
        
        print("\n移动测试...")
        # 移动到中心位置
        test_positions = [2048, 2048, 2048, 2048, 2048, 2048]
        robot.send_action(test_positions)
        
        time.sleep(1)
        
        obs = robot.get_observation()
        print(f"新位置: {obs['joint_positions']}")
        
        robot.disconnect()
        print("\n测试完成!")
    else:
        print("连接失败!")


if __name__ == '__main__':
    test()
