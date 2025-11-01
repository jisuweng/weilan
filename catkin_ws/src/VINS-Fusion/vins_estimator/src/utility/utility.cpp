/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 * 
 * This file is part of VINS.
 * 
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *******************************************************/

#include "utility.h"

Eigen::Matrix3d Utility::g2R(const Eigen::Vector3d &g)//通过传入的加速度向量和重力加速度的向量计算将imu的z轴旋转到与重力加速度对齐的旋转矩阵，也就是Rb_to_w
{
    Eigen::Matrix3d R0;//要返回的旋转
    Eigen::Vector3d ng1 = g.normalized();//归一化传入的向量
    Eigen::Vector3d ng2{0, 0, 1.0};
    R0 = Eigen::Quaterniond::FromTwoVectors(ng1, ng2).toRotationMatrix();//计算R0*ng1=ng2中的R0，这里R0不唯一
    double yaw = Utility::R2ypr(R0).x();//因为R0不唯一，我们计算出R0中欧拉角的偏航角分量，并旋转回去，这样相当于imu的z轴直接和重力方向对齐，并没有产生在重力方向的旋转
    R0 = Utility::ypr2R(Eigen::Vector3d{-yaw, 0, 0}) * R0;//将偏航角分量旋转回去，这样偏航角不变，可以得到确定的旋转矩阵R0
    // R0 = Utility::ypr2R(Eigen::Vector3d{-90, 0, 0}) * R0;
    return R0;//返回旋转矩阵
}
