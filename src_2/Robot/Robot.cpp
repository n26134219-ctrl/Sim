#include "Robot.h"
#include <iostream>
#include <Eigen/Geometry>
#include <string>
#include <algorithm>
#include <cctype>
#include <thread>
#include <chrono>
#include <string>
#include <vector>
#include <cctype>



using namespace Eigen;
using json = nlohmann::json;

Robot *Robot::inst_ = nullptr;

Robot *Robot::GetRobot()
{
    if (inst_ == nullptr)
        inst_ = new Robot();
    return inst_;
}




Robot::Robot()
{
    rightArm = RightArm::GetRightArm();
    leftArm = LeftArm::GetLeftArm();
    neck = Neck::GetNeck();
    std::cout << "Class constructed: Robot" << std::endl;
    std::cout << "================================================================================" << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(3));
    // Initialize();
}

Robot::~Robot()
{
    delete rightArm;
    delete leftArm;
    inst_ = nullptr;
}
void Robot::Initialize()
{
    std::cout << "程式開始\n";
    std::this_thread::sleep_for(std::chrono::seconds(3));

    // 建立兩個執行緒，分別執行左右手臂的初始化
    std::thread rightThread([&]() {
        rightArm->setInitialPose();
    });
    std::thread leftThread([&]() {
        leftArm->setInitialPose();
    });
    std::thread neck1Thread([&]() {
        neck->SetMotorAngle(0, 0.0);
        
    });
    std::thread neck2Thread([&]() {
        neck->SetMotorAngle(1, 0.0);
        
    });

    // 等待兩個執行緒都完成
    rightThread.join();
    leftThread.join();
    neck1Thread.join();
    neck2Thread.join();
    std::cout << "兩手臂初始化完成\n";  
}

void Robot::synchronizeMove(double X, double Y, double Z, std::string pick_mode, double object_width)
{
    std::thread rightThread([&]() {
        rightArm->mode_controll( X,  Y-object_width/2,  Z, pick_mode, 0);
    });
    std::thread leftThread([&]() {
        leftArm->mode_controll( X,  Y+object_width/2,  Z, pick_mode, 0);
    });
    // 等待兩個執行緒都完成
    rightThread.join();
    leftThread.join();
}





void Robot::separateMove(double LX, double LY, double LZ, std::string Lpick_mode, int L_angle,
                         double RX, double RY, double RZ, std::string Rpick_mode, int R_angle)
{
    std::thread rightThread([&]() {
        rightArm->mode_controll( RX,  RY,  RZ, Rpick_mode, R_angle);
    });
    std::thread leftThread([&]() {
        leftArm->mode_controll( LX,  LY,  LZ, Lpick_mode, L_angle);
    });
    // 等待兩個執行緒都完成
    rightThread.join();
    leftThread.join();
}


void Robot::singleArmMove(std::string arm, double X, double Y, double Z, std::string pick_mode, int angle)
{
    if (arm == "left") {
        std::thread leftThread([&]() {
            leftArm->mode_controll( X,  Y,  Z, pick_mode, angle);
        });
        leftThread.join();
    } else if (arm == "right") {
        std::thread rightThread([&]() {
            rightArm->mode_controll( X,  Y,  Z, pick_mode, angle);
        });
        rightThread.join();
    } else {
        std::cout << "Error: Unknown arm specified. Use 'left' or 'right'." << std::endl;
    }
}

void Robot::closeGripper(std::string arm)
{
    if (arm == "left") {
        leftArm->closeGripper();
    } else if (arm == "right") {
        rightArm->closeGripper();
    } else {
        std::cout << "Error: Unknown arm specified. Use 'left' or 'right'." << std::endl;
    }
}
void Robot::openGripper(std::string arm)
{
    if (arm == "left") {
        leftArm->openGripper();
    } else if (arm == "right") {
        rightArm->openGripper();
    } else {
        std::cout << "Error: Unknown arm specified. Use 'left' or 'right'." << std::endl;
    }
}

void Robot::waitForArm(string arm)
{
 std::cout<<"Waiting for "<<arm<<" arm to finish movement..."<<std::endl;
}

void Robot::LookTable()
{
    neck->SetMotorAngle(0, 0.0);
    neck->SetMotorAngle(1, 90.0);
    std::this_thread::sleep_for(std::chrono::seconds(2));
}

Vector3d  Robot::camera_to_base_transform(double cx, double cy, double cz, int camera_id)
{
    Vector4d base_target;
    if (camera_id == 1){
        base_target = leftArm->EEtransformTobasePosition(Vector3d(cx,cy,cz));

    }else if (camera_id == 2){
        base_target = rightArm->EEtransformTobasePosition(Vector3d(cx,cy,cz));
    }else{
        std::cout<<"Unknown camera id"<<std::endl;
    }
    return Vector3d(base_target[0], base_target[1], base_target[2]);
}

void Robot::commandCallback(const std_msgs::String::ConstPtr& msg)
{
    try {
        json j = json::parse(msg->data);
        
        // 檢查 action 欄位來分辨命令類型
        std::string action = j["action"];
        
        // Robot* robot = Robot::GetRobot();
        
        if (action == "synchronize_move") {
            // 處理同步移動命令
            double x = j["x"];
            double y = j["y"];
            double z = j["z"];
            std::string pick_mode = j["pick_mode"];
            double object_width = j["object_width"];
            
            ROS_INFO("synchronize_move: x=%.2f, y=%.2f, z=%.2f", x, y, z);
            std::this_thread::sleep_for(std::chrono::seconds(1));
            synchronizeMove(x, y, z, pick_mode, object_width);
            
        } else if (action == "single_move") {
            // 處理單一移動命令
            std::string arm = j["arm"];
            double x = j["x"];
            double y = j["y"];
            double z = j["z"];
            std::string pick_mode = j["pick_mode"];
            double angle = j["angle"];
            
            ROS_INFO("single_move: arm=%s, x=%.2f, y=%.2f, z=%.2f", arm.c_str(), x, y, z);
            std::this_thread::sleep_for(std::chrono::seconds(1));
            singleArmMove(arm, x, y, z, pick_mode, angle);
            // robot->singleMove(arm, x, y, z, pick_mode, angle);
            
            // robot->pick(obj_id, x, y, z);
            
        } else if (action == "dual_move") {
            // 處理雙手移動命令
            double LX = j["left"]["x"];
            double LY = j["left"]["y"];
            double LZ = j["left"]["z"];
            std::string Lpick_mode = j["left"]["pick_mode"];
            double Langle = j["left"]["angle"];
            
            double RX = j["right"]["x"];
            double RY = j["right"]["y"];
            double RZ = j["right"]["z"];
            std::string Rpick_mode = j["right"]["pick_mode"];
            double Rangle = j["right"]["angle"];

            ROS_INFO("dual_move: Left(%.2f, %.2f, %.2f) Left pick_mode=%s, angle=%.2f ",
                     LX, LY, LZ, Lpick_mode.c_str(), Langle);
            ROS_INFO("dual_move: Right(%.2f, %.2f, %.2f) Right pick_mode=%s, angle=%.2f",
                     RX, RY, RZ, Rpick_mode.c_str(), Rangle);
            std::this_thread::sleep_for(std::chrono::seconds(1));
            separateMove(LX, LY, LZ, Lpick_mode, Langle,
                         RX, RY, RZ, Rpick_mode, Rangle);
            // robot->separateMove(LX, LY, LZ, Lpick_mode, Langle,
            //                     RX, RY, RZ, Rpick_mode, Rangle);
            
        }else if (action == "close_gripper") {
            std::string arm = j["arm"];
            ROS_INFO("close_gripper: arm=%s", arm.c_str());
            if (arm == "both") {
                std::thread leftThread([&]() {
                    closeGripper("left");
                });
                std::thread rightThread([&]() {
                    closeGripper("right");
                });
                leftThread.join();
                rightThread.join();
            } else {
                closeGripper(arm);
            }
            
        } else if (action == "open_gripper") {
            std::string arm = j["arm"];
            ROS_INFO("open_gripper: arm=%s", arm.c_str());
            if (arm == "both") {
                std::thread leftThread([&]() {
                    openGripper("left");
                });
                std::thread rightThread([&]() {
                    openGripper("right");
                });
                leftThread.join();
                rightThread.join();
            } else {
                openGripper(arm);
            }
        } else {
            ROS_WARN("unknown: %s", action.c_str());
        }
        
    } catch (const std::exception& e) {
        ROS_ERROR("Error: %s", e.what());
    }
}