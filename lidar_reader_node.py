import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math
import time
import sys
import serial
import struct # Thư viện để đóng gói dữ liệu Binary

class LidarReader(Node):

    def __init__(self):
        super().__init__('lidar_reader')

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )
        
        # Mở cổng UART gửi sang STM32 (ttyUSB1 theo yêu cầu của bạn)
        try:
            self.ser_stm32 = serial.Serial('/dev/ttyUSB1', 115200, timeout=1)
            self.get_logger().info('UART gửi sang STM32 init trên ttyUSB1')
        except Exception as e:
            self.get_logger().error(f'Không thể mở ttyUSB1: {e}')

        self.last_scan_time = time.time()
        self.create_timer(1.0, self.check_lidar_alive)
        self.get_logger().info('Lidar Reader Node Started')

    def scan_callback(self, msg: LaserScan):
        self.last_scan_time = time.time()
        target_angles_deg = [0, 45, 90, 135, 180, -135, -90, -45]
        offsets_deg = [-1.0, 0.0, 1.0]

        output_log = []
        raw_distances_mm = [] # Mảng lưu giá trị số nguyên để gửi đi

        for angle_deg in target_angles_deg:
            distances = []
            for offset in offsets_deg:
                sample_angle = angle_deg + offset
                angle_rad = math.radians(sample_angle)

                index = int((angle_rad - msg.angle_min) / msg.angle_increment)

                if 0 <= index < len(msg.ranges):
                    d = msg.ranges[index]
                    if not math.isinf(d) and not math.isnan(d):
                        distances.append(d)
            
            if len(distances) > 0:
                avg_distance_m = sum(distances) / len(distances)
                avg_distance_mm = int(avg_distance_m * 1000)
            else:
                avg_distance_mm = 0 # Gửi 0 nếu không có dữ liệu

            output_log.append(f"{angle_deg:>4}*:{avg_distance_mm:>4}mm")
            raw_distances_mm.append(avg_distance_mm)

        # --- PHẦN GỬI DỮ LIỆU SANG STM32 ---
        # Gửi gói tin: 0xAA (Header) + 8 số nguyên (2 byte/số) + 0x55 (Footer)
        # Tổng cộng: 1 + 16 + 1 = 18 bytes
        try:
            # '<H' là số nguyên không dấu 2 byte (Little-endian)
            # '8H' đại diện cho 8 góc
            packet = struct.pack('<B8hB', 0xAA, *raw_distances_mm, 0x55)
            self.ser_stm32.write(packet)
        except Exception as e:
            self.get_logger().warn(f"Lỗi gửi UART: {e}")

        # In log ra màn hình
        self.get_logger().info("  |  ".join(output_log))

    def check_lidar_alive(self):
        if time.time() - self.last_scan_time > 3.0:
            self.get_logger().error("Lidar Disconnect~ Restarting...")
            # Lưu ý: rclpy.shutdown() ở đây có thể gây lỗi nếu loop đang chạy
            # Thường chỉ cần báo lỗi hoặc thử init lại serial
            
    def __del__(self):
        if hasattr(self, 'ser_stm32'):
            self.ser_stm32.close()

def main(args=None):
    rclpy.init(args=args)
    node = LidarReader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()