from pymavlink import mavutil
import time
import math

class control_protocol:
    @staticmethod
    def send_takeoff_command(target_system=1, target_component=1, altitude=10.0):
        """
        发送起飞命令
        altitude: 起飞目标高度（米）
        """
        takeoff_cmd = mavutil.mavlink.MAVLink_command_long_message(
            target_system=target_system,
            target_component=target_component,
            command=mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            confirmation=0,
            param1=-1,  # 空速（-1表示使用默认值）
            param2=0,   # 滚转角（弧度）
            param3=0,   # 俯仰角（弧度）
            param4=float('nan'),  # 偏航角（弧度，NaN表示保持当前方向）
            param5=0,   # X坐标（纬度，仅用于某些模式）
            param6=0,   # Y坐标（经度，仅用于某些模式）
            param7=altitude  # Z坐标（高度，米）
        )
        return takeoff_cmd

    @staticmethod
    def send_land_command(target_system=1, target_component=1, land_lat=None, land_lon=None, abort_alt=None, precision_land=None):
        """
        发送降落命令
        land_lat: 降落纬度（如果为None则降落在当前位置）
        land_lon: 降落经度（如果为None则降落在当前位置）
        """
        land_cmd = mavutil.mavlink.MAVLink_command_long_message(
            target_system=target_system,
            target_component=target_component,
            command=mavutil.mavlink.MAV_CMD_NAV_LAND,
            confirmation=0,
            param1=0,   # 降落地点选项（0=当前位置，1=指定位置）
            param2=0,   # 放下起落架（0=自动，1=始终放下，2=始终收起）
            param3=0,   # 降落类型（0=常规，1=直升机/VTOL着陆）
            param4=float('nan'),  # 偏航角度（弧度）
            param5=land_lat if land_lat else float('nan'),  # 纬度
            param6=land_lon if land_lon else float('nan'),  # 经度
            param7=abort_alt if abort_alt else float('nan')  # 中止高度
        )
        return land_cmd

    @staticmethod
    def send_arm_command(target_system=1, target_component=1, arm=True):
        """
        发送解锁/锁定命令
        arm: True=解锁，False=锁定
        """
        arm_cmd = mavutil.mavlink.MAVLink_command_long_message(
            target_system=target_system,
            target_component=target_component,
            command=mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            confirmation=0,
            param1=1 if arm else 0,  # 1=解锁，0=锁定
            param2=21196,  # 强制解锁码
            param3=0,
            param4=0,
            param5=0,
            param6=0,
            param7=0
        )
        return arm_cmd

    @staticmethod
    def send_goto_command(target_system=1, target_component=1, x=0, y=0, z=0, frame=6):
        """
        发送导航到指定位置命令
        x, y, z: 目标坐标
        frame: 坐标系 (6=LOCAL_NED, 11=GLOBAL_RELATIVE_ALT)
        """
        goto_cmd = mavutil.mavlink.MAVLink_command_long_message(
            target_system=target_system,
            target_component=target_component,
            command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            confirmation=0,
            param1=0,   # 到达半径（米）
            param2=0,   # 是否立即改变航向（0=否，1=是）
            param3=0,   # 飞行速度限制（米/秒，-1=忽略）
            param4=float('nan'),  # 偏航角（弧度）
            param5=x,   # X坐标
            param6=y,   # Y坐标
            param7=z    # Z坐标
        )
        return goto_cmd

    @staticmethod
    def send_set_mode_command(target_system=1, target_component=1, custom_mode=0, base_mode=0):
        """
        发送设置飞行模式命令
        custom_mode: 自定义模式代码
        base_mode: 基础模式位掩码
        """
        mode_cmd = mavutil.mavlink.MAVLink_command_long_message(
            target_system=target_system,
            target_component=target_component,
            command=mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            confirmation=0,
            param1=base_mode,
            param2=custom_mode,
            param3=0,
            param4=0,
            param5=0,
            param6=0,
            param7=0
        )
        return mode_cmd

    @staticmethod
    def send_return_to_launch_command(target_system=1, target_component=1):
        """
        发送返航命令
        """
        rtl_cmd = mavutil.mavlink.MAVLink_command_long_message(
            target_system=target_system,
            target_component=target_component,
            command=mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
            confirmation=0,
            param1=0,
            param2=0,
            param3=0,
            param4=0,
            param5=0,
            param6=0,
            param7=0
        )
        return rtl_cmd

    @staticmethod
    def send_change_speed_command(target_system=1, target_component=1, speed_type=1, speed=-1, throttle=-1):
        """
        发送改变速度命令
        speed_type: 0=空速，1=地速，2=爬升率，3=下降率
        speed: 速度值（米/秒），-1表示恢复默认速度
        throttle: 油门百分比（-1表示忽略）
        """
        speed_cmd = mavutil.mavlink.MAVLink_command_long_message(
            target_system=target_system,
            target_component=target_component,
            command=mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            confirmation=0,
            param1=speed_type,
            param2=speed,
            param3=throttle,
            param4=0,  # 1=强制立即生效
            param5=0,
            param6=0,
            param7=0
        )
        return speed_cmd

    @staticmethod
    def send_global_position_target(target_system=1, target_component=1, lat=0, lon=0, alt=0):
        """
        发送全球位置目标命令
        lat: 纬度（度）
        lon: 经度（度）
        alt: 海拔高度（米）
        """
        pos_target = mavutil.mavlink.MAVLink_set_position_target_global_int_message(
            time_boot_ms=int(time.time() * 1000),
            target_system=target_system,
            target_component=target_component,
            coordinate_frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            type_mask=0b0000000111111000,  # 忽略速度和加速度，只关注位置
            lat_int=int(lat * 1e7),  # 转换为度*1e7
            lon_int=int(lon * 1e7),  # 转换为度*1e7
            alt=alt,  # 海拔高度（米）
            vx=0, vy=0, vz=0,  # 速度
            afx=0, afy=0, afz=0,  # 加速度
            yaw=float('nan'), yaw_rate=0  # 偏航角和偏航率
        )
        return pos_target

    @staticmethod
    def send_local_position_target(target_system=1, target_component=1, x=0, y=0, z=0):
        """
        发送本地位置目标命令
        x, y, z: 相对于home位置的偏移（米）
        """
        pos_target = mavutil.mavlink.MAVLink_set_position_target_local_ned_message(
            time_boot_ms=int(time.time() * 1000),
            target_system=target_system,
            target_component=target_component,
            coordinate_frame=mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask=0b0000000111111000,  # 忽略速度和加速度
            x=x, y=y, z=z,  # 位置
            vx=0, vy=0, vz=0,  # 速度
            afx=0, afy=0, afz=0,  # 加速度
            yaw=float('nan'), yaw_rate=0  # 偏航角和偏航率
        )
        return pos_target