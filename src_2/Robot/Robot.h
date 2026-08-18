#ifndef ROBOT_H
#define ROBOT_H

#include <array>
#include <vector>
#include <string>
#include <cmath>
#include <utility>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "../Manipulator/LeftArm.h"
#include "../Manipulator/RightArm.h"
#include "../Neck/Neck.h"
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/LU>
#include <vector>
#include <math.h>
#include <thread>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <nlohmann/json.hpp>

class Robot
{
public:
	static Robot *GetRobot();
	~Robot();
	
	
	LeftArm *leftArm;
	RightArm *rightArm;
	Neck *neck;

    void Initialize();
    void synchronizeMove(double X, double Y, double Z, std::string pick_mode, double object_width);
    void separateMove(double LX, double LY, double LZ, std::string Lpick_mode, int L_angle,
                      double RX, double RY, double RZ, std::string Rpick_mode, int R_angle);
    void singleArmMove(std::string arm, double X, double Y, double Z, std::string pick_mode, int angle);
    void closeGripper(std::string arm);
    void openGripper(std::string arm);
    void waitForArm(std::string arm);

    void LookTable();
    
    void commandCallback(const std_msgs::String::ConstPtr& msg);
private:
	static Robot *inst_;
	Robot();
    Eigen::Vector3d  camera_to_base_transform(double cx, double cy, double cz, int camera_id);
};
#endif // ROBOT_H