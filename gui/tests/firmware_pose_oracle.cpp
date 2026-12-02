// Host-only oracle: links the actual firmware sources, never touches ESP32.
#include "joint_mapper.h"
#include "arm_kinematics.h"
#include <iomanip>
#include <iostream>
int main() {
    int tolerance;
    std::cout << std::setprecision(17);
    while (std::cin >> tolerance) {
        ServoPositions raw{};
        for (auto& count : raw.counts) { int value; std::cin >> value; count = value; }
        JointAngles q{}; ArmPose pose{};
        const bool mapped = JointMapper::ToJointAngles(raw, q, tolerance);
        const bool valid = mapped && ArmKinematics::Forward(q, pose);
        std::cout << mapped << ' ' << valid << ' '
                  << q.base << ' ' << q.shoulder << ' ' << q.elbow << ' ' << q.wrist << ' ' << q.roll << ' ' << q.gripper << ' '
                  << pose.x << ' ' << pose.y << ' ' << pose.z << ' ' << pose.t << ' ' << pose.r << ' ' << pose.g << '\n';
    }
}
