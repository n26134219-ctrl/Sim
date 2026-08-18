#ifndef NECK_H
#define NECK_H

#include <array>
#include <vector>
#include <string>
#include <cmath>
#include <utility>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "../MotorUnion/MotorUnion.h"

#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/LU>
#include <vector>
#include <math.h>
#include <thread>
// Assume MotorUnion is defined elsewhere and provides motor control APIs
class MotorUnion;

class Neck : public MotorUnion {

public:
    // Constructor
    static Neck *GetNeck();
    ~Neck() { inst_ = nullptr; };
    
    void SetMotorAngle(int idx, float degangle);
    float GetAngle(int idx) const;
private:
    static Neck *inst_;
    const int DELAY_TIME_;
    Neck();
    void Start();
    void Stop();
};

#endif // NECK_H
