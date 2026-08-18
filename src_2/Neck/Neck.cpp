#include "Neck.h"
#include <iostream>
#include <Eigen/Geometry>

using namespace Eigen;

Neck *Neck::inst_ = nullptr;

Neck *Neck::GetNeck()
{
	if (inst_ == nullptr)
		inst_ = new Neck();
	return inst_;
}

Neck::Neck()
    : MotorUnion({20,21}, {"Mx106", "Mx106"}),
      DELAY_TIME_(100)
{
	
	Start();  
    std::this_thread::sleep_for(std::chrono::milliseconds(DELAY_TIME_));
    float a = GetAngle(0);
    float b = GetAngle(1);
    std::cout << "================================================================================" << std::endl;
} 

void Neck::Start()
{
    SetAllMotorsTorqueEnable(true);
    SetAllMotorsOperatingMode(3); // 3 = angle mode
    SetAllMotorsVelocity(0);
    SetAllMotorsAccel(100); //1000
    std::cout << "Class constructed: Neck" << std::endl;
    std::cout << "================================================================================" << std::endl;
    // SetMotor_Operating_Mode(6, 5);
    // SetAllMotorsTorqueEnable(true); 
    
    
    
    
}

void Neck::Stop()
{
    SetAllMotorsTorqueEnable(false);
}


/**
 * @param idx 0:id20 1:id21
 * @param degangle - goal angle, in degree
 */
void Neck::SetMotorAngle(int idx, float degangle)
{
    SetMotor_Angle(idx, degangle);
    std::this_thread::sleep_for(std::chrono::milliseconds(DELAY_TIME_));
}

float Neck::GetAngle(int idx) const {
    std::cout << "angle " << idx + 20 << ": " << GetMotor_Angle(idx) << std::endl;
    return GetMotor_Angle(idx);
}




