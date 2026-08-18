
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <nlohmann/json.hpp>
#include "Robot.h"

using json = nlohmann::json;

// void commandCallback(const std_msgs::String::ConstPtr& msg)
// {
//     try {
//         json j = json::parse(msg->data);
        
//         // 檢查 action 欄位來分辨命令類型
//         std::string action = j["action"];
        
//         // Robot* robot = Robot::GetRobot();
        
//         if (action == "synchronize_move") {
//             // 處理同步移動命令
//             double x = j["x"];
//             double y = j["y"];
//             double z = j["z"];
//             std::string pick_mode = j["pick_mode"];
//             double object_width = j["object_width"];
            
//             ROS_INFO("synchronize_move: x=%.2f, y=%.2f, z=%.2f", x, y, z);
//             // robot->synchronizeMove(x, y, z, pick_mode, object_width);
            
//         } else if (action == "single_move") {
//             // 處理單一移動命令
//             std::string arm = j["arm"];
//             double x = j["x"];
//             double y = j["y"];
//             double z = j["z"];
//             std::string pick_mode = j["pick_mode"];
//             double angle = j["angle"];
            
//             ROS_INFO("single_move: arm=%s, x=%.2f, y=%.2f, z=%.2f", arm.c_str(), x, y, z);
//             // robot->singleMove(arm, x, y, z, pick_mode, angle);
            
//             // robot->pick(obj_id, x, y, z);
            
//         } else if (action == "dual_move") {
//             // 處理雙手移動命令
//             double LX = j["left"]["x"];
//             double LY = j["left"]["y"];
//             double LZ = j["left"]["z"];
//             std::string Lpick_mode = j["left"]["pick_mode"];
//             double Langle = j["left"]["angle"];
            
//             double RX = j["right"]["x"];
//             double RY = j["right"]["y"];
//             double RZ = j["right"]["z"];
//             std::string Rpick_mode = j["right"]["pick_mode"];
//             double Rangle = j["right"]["angle"];

//             ROS_INFO("dual_move: Left(%.2f, %.2f, %.2f) Left pick_mode=%s, angle=%.2f ",
//                      LX, LY, LZ, Lpick_mode.c_str(), Langle);
//             ROS_INFO("dual_move: Right(%.2f, %.2f, %.2f) Right pick_mode=%s, angle=%.2f",
//                      RX, RY, RZ, Rpick_mode.c_str(), Rangle);

//             // robot->separateMove(LX, LY, LZ, Lpick_mode, Langle,
//             //                     RX, RY, RZ, Rpick_mode, Rangle);
            
//         } else {
//             ROS_WARN("unknown: %s", action.c_str());
//         }
        
//     } catch (const std::exception& e) {
//         ROS_ERROR("Error: %s", e.what());
//     }
// }

int main(int argc, char **argv)
{
    Robot* robot = Robot::GetRobot();
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    robot->LookTable();
    ros::init(argc, argv, "command_subscriber"); // Initialize ROS node
    ros::NodeHandle nh;

    ros::Subscriber sub = nh.subscribe("robot_command", 10, &Robot::commandCallback, robot);

    ROS_INFO("Command Subscriber started");
    ros::spin();
    
    return 0;
}
