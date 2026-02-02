#!/usr/bin/env python3


import socket
import threading
import time
import struct
from pymavlink import mavutil
import sys
import json
from datetime import datetime
import sys
import os
src_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if src_dir not in sys.path:
    sys.path.insert(0, src_dir)

from protocol.control_protocol import control_protocol


class FixedQGCServer:
    def __init__(self, host='127.0.0.1', port=14550):
        """
        初始化QGroundControl服务器
        默认端口14550是QGroundControl常用的UDP端口
        """
        self.host = host
        self.port = port
        self.socket = None
        self.running = False
        self.clients = {}
        self.connection_stats = {
            'total_connections': 0,
            'current_connections': 0,
            'messages_received': 0,
            'messages_sent': 0
        }
        self.last_heartbeat_time = time.time()
        self.mav_connection = None
        
    def start_server(self):
        """启动服务器"""
        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.socket.bind((self.host, self.port))
            print(f"QGC服务器已启动，监听 {self.host}:{self.port}")
            
            self.running = True
            receiver_thread = threading.Thread(target=self.receive_messages)
            receiver_thread.daemon = True
            receiver_thread.start()
            heartbeat_thread = threading.Thread(target=self.send_heartbeat)
            heartbeat_thread.daemon = True
            heartbeat_thread.start()
            monitor_thread = threading.Thread(target=self.monitor_connections)
            monitor_thread.daemon = True
            monitor_thread.start()
            
            return True
            
        except Exception as e:
            print(f"启动服务器失败: {e}")
            return False
    
    def receive_messages(self):

        temp_conn = mavutil.mavlink_connection('udpin:127.0.0.1:0', input=True, baud=57600)
        
        while self.running:
            try:
                data, addr = self.socket.recvfrom(1024)

                current_time = time.time()
                if addr not in self.clients:
                    self.clients[addr] = {
                        'connected_at': current_time,
                        'last_seen': current_time,
                        'message_count': 0
                    }
                    self.connection_stats['total_connections'] += 1
                    self.connection_stats['current_connections'] = len(self.clients)
                    print(f"新的QGC连接: {addr}")
                    print(f"当前连接数: {len(self.clients)}")
                else:
                    self.clients[addr]['last_seen'] = current_time
                
                self.connection_stats['messages_received'] += 1
                self.clients[addr]['message_count'] += 1
                

                try:

                    for byte_val in data:
                        temp_conn.write(bytes([byte_val]))
                    msg = temp_conn.recv_match(blocking=False)
                    if msg:
                        print(f"收到消息: {msg}")
                        self.handle_message(msg, addr)
                        
                except Exception as parse_error:
                    print(f"解析MAVLink消息失败: {parse_error}")
                    print(f"原始数据: {data.hex()}")
                    
            except socket.error as e:
                if self.running:
                    print(f"接收消息时出错: {e}")
                break
    
    def handle_message(self, msg, addr):
        if msg.get_type() == 'HEARTBEAT':
            print(f"收到心跳消息: {msg.type}, autopilot: {msg.autopilot}, base_mode: {msg.base_mode}")
            self.send_heartbeat_single(addr)
            self.last_heartbeat_time = time.time()
        
        elif msg.get_type() == 'COMMAND_LONG':
            print(f"收到命令: {msg.command}")
            # 处理长命令
            self.handle_command(msg, addr)
        
        elif msg.get_type() == 'SET_MODE':
            print(f"设置模式: {msg.base_mode}")
        
        elif msg.get_type() == 'PARAM_REQUEST_LIST':
            print("参数请求列表")
            # 发送参数列表
            self.send_parameters(addr)
        
        else:
            print(f"未知消息类型: {msg.get_type()}")
    
    def handle_command(self, msg, addr):
        """处理命令消息"""
        # 确认命令已收到
        ack_msg = mavutil.mavlink.MAVLink_command_ack_message(
            command=msg.command,
            result=mavutil.mavlink.MAV_RESULT_ACCEPTED,
            progress=100,
            result_param2=0,
            target_system=msg.target_system,
            target_component=msg.target_component
        )
        
        self.send_message(ack_msg, addr)
    
    def send_message(self, msg, addr=None):
        """发送MAVLink消息到指定地址或所有客户端"""
        try:
            # 使用mavutil创建一个临时连接来序列化消息
            temp_conn = mavutil.mavlink_connection('udpout:127.0.0.1:0', baud=57600)
            # 直接获取消息的序列化数据
            serialized_msg = msg.get_msgbuf()
            
            if addr:
                # 发送到特定地址
                self.socket.sendto(serialized_msg, addr)
                self.connection_stats['messages_sent'] += 1
            else:
                # 发送到所有已知客户端
                for client_addr in list(self.clients.keys()):
                    try:
                        self.socket.sendto(serialized_msg, client_addr)
                        self.connection_stats['messages_sent'] += 1
                    except socket.error as e:
                        print(f"发送消息到 {client_addr} 失败: {e}")
                        if client_addr in self.clients:
                            del self.clients[client_addr]
                            self.connection_stats['current_connections'] = len(self.clients)
                            
        except Exception as e:
            print(f"发送消息失败: {e}")
    
    def send_heartbeat_single(self, addr):
        """向特定客户端发送心跳"""
        heartbeat_msg = mavutil.mavlink.MAVLink_heartbeat_message(
            type=mavutil.mavlink.MAV_TYPE_QUADROTOR,  # 四旋翼无人机类型
            autopilot=mavutil.mavlink.MAV_AUTOPILOT_GENERIC,  # 通用自动驾驶仪
            base_mode=mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            custom_mode=0,
            system_status=mavutil.mavlink.MAV_STATE_ACTIVE,
            mavlink_version=3
        )
        
        self.send_message(heartbeat_msg, addr)
    
    def send_heartbeat(self):
        """定期发送心跳消息"""
        while self.running:
            if self.clients:
                heartbeat_msg = mavutil.mavlink.MAVLink_heartbeat_message(
                    type=mavutil.mavlink.MAV_TYPE_QUADROTOR,
                    autopilot=mavutil.mavlink.MAV_AUTOPILOT_GENERIC,
                    base_mode=mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    custom_mode=0,
                    system_status=mavutil.mavlink.MAV_STATE_ACTIVE,
                    mavlink_version=3
                )
                
                # 发送给所有已知客户端
                for client_addr in list(self.clients.keys()):
                    try:
                        self.send_message(heartbeat_msg, client_addr)
                    except socket.error:
                        # 如果发送失败，移除客户端
                        if client_addr in self.clients:
                            del self.clients[client_addr]
                            self.connection_stats['current_connections'] = len(self.clients)
            
            time.sleep(1)  # 每秒发送一次心跳
    
    def send_parameters(self, addr):
        """发送参数列表给QGroundControl"""
        params = [
            ("SYS_ID", 1, mavutil.mavlink.MAV_PARAM_TYPE_INT32),
            ("COMP_ID", 1, mavutil.mavlink.MAV_PARAM_TYPE_INT32),
            ("TEST_PARAM", 123.45, mavutil.mavlink.MAV_PARAM_TYPE_REAL32),
        ]
        
        for i, (param_id, param_value, param_type) in enumerate(params):
            param_msg = mavutil.mavlink.MAVLink_param_value_message(
                param_id=param_id.encode('utf-8'),
                param_value=param_value,
                param_type=param_type,
                param_count=len(params),
                param_index=i
            )
            
            self.send_message(param_msg, addr)
    
    def send_attitude(self, roll, pitch, yaw, addr=None):
        """发送姿态信息"""
        attitude_msg = mavutil.mavlink.MAVLink_attitude_message(
            time_boot_ms=int(time.time() * 1000),
            roll=roll,
            pitch=pitch,
            yaw=yaw,
            rollspeed=0,
            pitchspeed=0,
            yawspeed=0
        )
        
        self.send_message(attitude_msg, addr)
    
    def send_global_position(self, lat, lon, alt, addr=None):
        """发送全局位置信息"""
        global_pos_msg = mavutil.mavlink.MAVLink_global_position_int_message(
            time_boot_ms=int(time.time() * 1000),
            lat=int(lat * 1e7),  # 转换为度*1e7格式
            lon=int(lon * 1e7),
            alt=int(alt * 1000),  # 转换为毫米
            relative_alt=0,
            vx=0,
            vy=0,
            vz=0,
            hdg=0
        )
        
        self.send_message(global_pos_msg, addr)
    
    def get_connection_status(self):
        """获取连接状态信息"""
        current_time = time.time()
        active_clients = {}
        
        for addr, info in self.clients.items():
            # 如果超过5秒没有收到消息，则认为连接可能断开
            if current_time - info['last_seen'] < 5:
                active_clients[addr] = info
        
        return {
            'active_clients': len(active_clients),
            'total_connections': self.connection_stats['total_connections'],
            'current_connections': self.connection_stats['current_connections'],
            'messages_received': self.connection_stats['messages_received'],
            'messages_sent': self.connection_stats['messages_sent'],
            'last_heartbeat_time': self.last_heartbeat_time,
            'server_uptime': current_time - min([info['connected_at'] for info in self.clients.values()], default=current_time) if self.clients else 0
        }
    
    def monitor_connections(self):
        """监控连接状态并定期输出状态信息"""
        while self.running:
            status = self.get_connection_status()
            print(f"\n=== 连接状态 ===")
            print(f"活跃客户端: {status['active_clients']}")
            print(f"总连接数: {status['total_connections']}")
            print(f"当前连接数: {status['current_connections']}")
            print(f"接收消息数: {status['messages_received']}")
            print(f"发送消息数: {status['messages_sent']}")
            print(f"最后心跳时间: {datetime.fromtimestamp(status['last_heartbeat_time']).strftime('%H:%M:%S')}")
            
            if self.clients:
                print("客户端详情:")
                for addr, info in self.clients.items():
                    last_seen = datetime.fromtimestamp(info['last_seen']).strftime('%H:%M:%S')
                    connected_at = datetime.fromtimestamp(info['connected_at']).strftime('%H:%M:%S')
                    print(f"  {addr}: 连接于 {connected_at}, 最后活动 {last_seen}, 消息数 {info['message_count']}")
            
            print("=" * 15)
            time.sleep(10)  # 每10秒更新一次状态
    
    def stop_server(self):
        """停止服务器"""
        self.running = False
        if self.socket:
            self.socket.close()
        print("QGC服务器已停止")


def main():
    """主函数"""
    print("启动QGroundControl通信服务器 - 修复版...")
    
    # 创建服务器实例，默认使用QGroundControl常用端口
    server = FixedQGCServer(host='127.0.0.1', port=14550)
    
    try:
        if server.start_server():
            print("服务器启动成功！")
            print("请在QGroundControl中配置连接到 UDP 127.0.0.1:14550")
            print("按 Ctrl+C 停止服务器")
            
            # 保持服务器运行
            while True:
                time.sleep(1)
        else:
            print("服务器启动失败！")
            
    except KeyboardInterrupt:
        print("\n正在停止服务器...")
        server.stop_server()
    except Exception as e:
        print(f"服务器运行出错: {e}")
        server.stop_server()


if __name__ == "__main__":
    main()