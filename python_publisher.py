# #!/usr/bin/env python3
# import rospy
# from std_msgs.msg import String
# import json


# # 全域 publisher
# command_pub = None

# def initialize_ros():
#     """只在程式開始時呼叫一次"""
#     global command_pub
    
#     if not rospy.core.is_initialized():
#         rospy.init_node('dual_arm_command_publisher', anonymous=True)
#         command_pub = rospy.Publisher('robot_command', String, queue_size=10)
#         rospy.sleep(2)  # 等待連接建立
#         print("ROS node initialized")
# def single_arm_move(arm, x, y, z, pick_mode, angle):
    
#     global command_pub
    
  
#     if command_pub is None:
#         print("Error: ROS not initialized. Call initialize_ros() first!")
#         return
#     # 使用單一 topic
#     # pub = rospy.Publisher('single_arm_command', String, queue_size=10)
    
#     print("Wait Publisher connection...")
#     rospy.sleep(2)
    
#     # 建立 JSON 資料
#     command_data = {
#         "arm": arm,
#         "x": x,
#         "y": y,
#         "z": z,
#         "pick_mode": pick_mode,
#         "angle": angle,
#     }
    
#     # 轉換成 JSON 字串
#     msg = String()
#     msg.data = json.dumps(command_data)
    
#     print("Sending command: {}".format(msg.data))
#     command_pub.publish(msg)
    
#     print("Message sent, waiting for confirmation...")
#     rospy.sleep(2)
    
#     print("Complete!")

# def dual_arm_move(lx, ly, lz, lpick_mode, langle,
#                   rx, ry, rz, rpick_mode, rangle):
    
    
#     # # 使用雙臂 topic
#     # pub = rospy.Publisher('dual_arm_command', String, queue_size=10)
#     global command_pub
    
  
#     if command_pub is None:
#         print("Error: ROS not initialized. Call initialize_ros() first!")
#         return
#     print("Wait Publisher connection...")
#     rospy.sleep(2)
    
#     # 建立 JSON 資料
#     command_data = {
#         "left": {
#             "x": lx,
#             "y": ly,
#             "z": lz,
#             "pick_mode": lpick_mode,
#             "angle": langle
#         },
#         "right": {
#             "x": rx,
#             "y": ry,
#             "z": rz,
#             "pick_mode": rpick_mode,
#             "angle": rangle
#         }
#     }

#     # 轉換成 JSON 字串
#     msg = String()
#     msg.data = json.dumps(command_data)

#     print("Sending command: {}".format(msg.data))
#     command_pub.publish(msg)

#     print("Message sent, waiting for confirmation...")
#     rospy.sleep(2)

#     print("Complete!")


# def synchronize_move(x, y, z, pick_mode, object_width):
    
#     # 使用同步移動 topic
#     # pub = rospy.Publisher('synchronize_command', String, queue_size=10)
#     global command_pub
    
  
#     if command_pub is None:
#         print("Error: ROS not initialized. Call initialize_ros() first!")
#         return
#     print("Wait Publisher connection...")
#     rospy.sleep(2)
    
#     # 建立 JSON 資料
#     command_data = {
#         "x": x,
#         "y": y,
#         "z": z,
#         "pick_mode": pick_mode,
#         "object_width": object_width
#     }
    
#     # 轉換成 JSON 字串
#     msg = String()
#     msg.data = json.dumps(command_data)
    
#     print("Sending command: {}".format(msg.data))
#     command_pub.publish(msg)
    
#     print("Message sent, waiting for confirmation...")
#     rospy.sleep(2)
    
#     print("Complete!")


# # def publish_command():
# #     rospy.init_node('command_publisher', anonymous=True)
    
# #     print("Initial node...")
    
# #     # 使用單一 topic
# #     pub = rospy.Publisher('robot_command', String, queue_size=10)
    
# #     print("Wait Publisher connection...")
# #     rospy.sleep(2)
    
# #     # 建立 JSON 資料
# #     command_data = {
# #         "x": 400,
# #         "y": 0.0,
# #         "z": -150,
# #         "pick_mode": "side",
# #         "angle": 0,
# #         "arm": "left",

# #     }
    
# #     # 轉換成 JSON 字串
# #     msg = String()
# #     msg.data = json.dumps(command_data)
    
# #     print("Sending command: {}".format(msg.data))
# #     pub.publish(msg)
    
# #     print("Message sent, waiting for confirmation...")
# #     rospy.sleep(2)
    
# #     print("Complete!")

# if __name__ == '__main__':
#     try:
#         # 只在這裡初始化一次
#         initialize_ros()
#         print("=== program start ===")
#         # publish_command()
#         # single_arm_move("left", 400, 0.0, -150, "side", 0)
#         dual_arm_move(400, 150.0, -200, "side", 0,
#                       400, -50.0, -180, "side", 0)

#         synchronize_move(400, 0.0, -150, "side", 200)
#         print("=== program end ===")
#     except rospy.ROSInterruptException:
#         print("program interrupted")
#!/usr/bin/env python3
import rospy
from std_msgs.msg import String
import json
import time
class CommandPublisher:
    def __init__(self):
        rospy.init_node('command_publisher', anonymous=True)
        self.pub = rospy.Publisher('robot_command', String, queue_size=10)
        rospy.sleep(1)
    
    def synchronize_move(self, x, y, z, pick_mode, object_width):
        """同步移動命令"""
        command = {
            "action": "synchronize_move",  # 識別欄位
            "x": float(x),
            "y": float(y),
            "z": float(z),
            "pick_mode": pick_mode,
            "object_width": float(object_width)
        }
        self._send(command)
    
    def single_move(self, arm, x, y, z, pick_mode, angle):
        """單一移動命令"""
        command = {
            "action": "single_move",  # 識別欄位
            "arm": arm,
            "x": float(x),
            "y": float(y),
            "z": float(z),
            "pick_mode": pick_mode,
            "angle": float(angle)
        }
        self._send(command)
    
    def dual_move(self, lx, ly, lz, lpick_mode, l_angle, rx, ry, rz, rpick_mode, r_angle):
        """雙臂移動命令"""
        command = {
            "action": "dual_move",  # 識別欄位
            "left": {
                "x": float(lx),
                "y": float(ly),
                "z": float(lz),
                "pick_mode": lpick_mode,
                "angle": float(l_angle)
            },
            "right": {
                "x": float(rx),
                "y": float(ry),
                "z": float(rz),
                "pick_mode": rpick_mode,
                "angle": float(r_angle)
            }
        }
        self._send(command)
    
    def close_gripper(self, arm):
        """關閉夾爪命令"""
        command = {
            "action": "close_gripper",  # 識別欄位
            "arm": arm
        }
        self._send(command)
    def open_gripper(self, arm):
        """打開夾爪命令"""
        command = {
            "action": "open_gripper",  # 識別欄位
            "arm": arm
        }
        self._send(command)
    def _send(self, command):
        """統一發送函式"""
        msg = String()
        msg.data = json.dumps(command)
        print("Sending: {}".format(command))
        self.pub.publish(msg)
        rospy.sleep(0.1)

# if __name__ == '__main__':
#     robot_control = CommandPublisher()
    
#     # 發送不同的命令
#     # robot_control.synchronize_move(300, 0.0, -150, "side", 300)
#     # time.sleep(1)
#     # robot_control.synchronize_move(400, 0.0, -150, "side", 300)
#     # time.sleep(1)
#     # robot_control.single_move("left", 400, 150.0, -200, "down", 0)
#     # time.sleep(1)
#     # robot_control.single_move("right", 400, -150.0, -200, "down", 0)
#     # time.sleep(1)
#     # robot_control.dual_move(350, 150.0, -200, "side", 0,
#     #                         400, -150.0, -100, "side", 0)
#     robot_control.close_gripper("left")
#     time.sleep(1)
#     robot_control.open_gripper("left")
    
#     robot_control.close_gripper("right")
#     time.sleep(1)
#     robot_control.open_gripper("right")

#     time.sleep(1)
#     robot_control.close_gripper("both")
#     time.sleep(1)
#     robot_control.open_gripper("both")

if __name__ == '__main__':
    robot_control = CommandPublisher()
    
    # 發送不同的命令
    robot_control.synchronize_move(300, 0.0, -150, "side", 300)
    time.sleep(1)
    robot_control.synchronize_move(400, 0.0, -150, "side", 300)
    time.sleep(1)
    robot_control.synchronize_move( 400, 0.0, -200, "down", 300)
    time.sleep(3)
    robot_control.single_move("left", 280.409, 110.717, -250, "side", 20)
    time.sleep(2)
    robot_control.single_move("right", 280.409, -110.717, -250, "side", 20)
    
    
