/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 * 
 * This file is part of VINS.
 * 
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *
 * Author: Qin Tong (qintonguav@gmail.com)
 *******************************************************/

#include <stdio.h>
#include <queue>
#include <map>
#include <thread>
#include <mutex>
#include <ros/ros.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include "estimator/estimator.h"
#include "estimator/parameters.h"
#include "utility/visualization.h"
// #include "vins/Image2masks.h"
#include <pcl/point_types.h>
#include <pcl/conversions.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/approximate_voxel_grid.h>
#include "std_msgs/Empty.h"  // 确保这一行存在

#include "vins/ImageAndPose.h" //将位姿和围栏图像通过srv传输

// #include "vision_msgs/ImageQuery.h"

Estimator estimator; //程序第一个运行的代码，在构造函数里面会初始化一些内容

queue<sensor_msgs::ImuConstPtr> imu_buf;
queue<sensor_msgs::PointCloudConstPtr> feature_buf;
queue<sensor_msgs::ImageConstPtr> img0_buf;
queue<sensor_msgs::ImageConstPtr> img1_buf;
queue<sensor_msgs::ImageConstPtr> old_img_buf;
std::mutex m_buf;
std::mutex mProcess;

// ros::Publisher pub_depth_point_cloud;//自己的话题
// ros::Publisher pub_fence_point_cloud;//自己的话题，围栏的栅格地图
ros::ServiceClient image_client;//自己的客户端
// ros::Publisher pub_ceshi;//自己的话题
// ros::Publisher pub_waypoint;//发布路径点
// ros::Subscriber startup_subscriber;
//  ros::Publisher line_pub;
// int startup = 0;//等待发送路径点
// void startupCallback(const std_msgs::Empty& msg) {
//     // 在这里执行你想要在接收到启动信号后立即执行的代码
//     ROS_INFO("Received startup signal. Starting the desired code.");
//     startup = 1;//开始发送路径点
// }

// 获得左目的message
void img0_callback(const sensor_msgs::ImageConstPtr &img_msg)
{
    m_buf.lock();
    img0_buf.push(img_msg);
    m_buf.unlock();
}
// 获得右目的message
void img1_callback(const sensor_msgs::ImageConstPtr &img_msg)
{
    m_buf.lock();
    img1_buf.push(img_msg);
    m_buf.unlock();
}
// 获得深度的message
// void depth_callback(const sensor_msgs::ImageConstPtr &img_msg)
// {
//     m_buf.lock();
//     depth_buf.push(img_msg);
//     m_buf.unlock();
//     // printf("有图像\n");
// }
// 从msg中获取图片，返回值cv::Mat，输入是当前图像msg的指针，将ros的图像转换成opencv的图像
cv::Mat getImageFromMsg(const sensor_msgs::ImageConstPtr &img_msg)
{
    cv_bridge::CvImageConstPtr ptr;
    if (img_msg->encoding == "8UC1")
    {
        sensor_msgs::Image img;
        img.header = img_msg->header;
        img.height = img_msg->height;
        img.width = img_msg->width;
        img.is_bigendian = img_msg->is_bigendian;
        img.step = img_msg->step;
        img.data = img_msg->data;
        img.encoding = "mono8";
        ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO8);
    }
    else
        ptr = cv_bridge::toCvCopy(img_msg, sensor_msgs::image_encodings::MONO8);

    cv::Mat img = ptr->image.clone();//因为共享内存，修改之后会改变原来的图像，所以拷贝一个副本
    return img;
}
// 从两个主题中提取具有相同时间戳的图像
// 并将图像输入到估计器中
// extract images with same timestamp from two topics
void sync_process()
{
    while(1)
    {
        if(STEREO)//如果是双目
        {
            cv::Mat image0, image1;
            std_msgs::Header header;
            double time = 0;
            m_buf.lock();//buf上锁
            if (!img0_buf.empty() && !img1_buf.empty())//两个图像buf都不为空
            {
                double time0 = img0_buf.front()->header.stamp.toSec();
                double time1 = img1_buf.front()->header.stamp.toSec();//获取最旧的未处理的左右两帧时间
                // 0.003s sync tolerance
                if(time0 < time1 - 0.003)//两个时间间隔不能超过0.003，超过0.003就让其中一个buf出队，并开始下次循环
                {
                    img0_buf.pop();
                    printf("throw img0\n");
                }
                else if(time0 > time1 + 0.003)
                {
                    img1_buf.pop();
                    printf("throw img1\n");
                }
                else//如果时间间隔小于0.003
                {
                    time = img0_buf.front()->header.stamp.toSec();
                    
                    header = img0_buf.front()->header;
                    image0 = getImageFromMsg(img0_buf.front());//获取图像0，将ROS图像转换成opencv图像
                    old_img_buf.push(img0_buf.front());//保存旧图像
                    img0_buf.pop();//出队
                    image1 = getImageFromMsg(img1_buf.front());//获取图像1，将ROS图像转换成opencv图像
                    img1_buf.pop();//出队
                    //printf("find img0 and img1\n");
                }
            }
            m_buf.unlock();//解锁
            if(!image0.empty())//如果image0不为空
                estimator.inputImage(time, image0, image1);//将时间戳，图像0，1输入到estimator
        }
        else
        {
            cv::Mat image;
            std_msgs::Header header;
            double time = 0;
            m_buf.lock();
            if(!img0_buf.empty())
            {
                time = img0_buf.front()->header.stamp.toSec();
                header = img0_buf.front()->header;
                image = getImageFromMsg(img0_buf.front());
                img0_buf.pop();
            }
            m_buf.unlock();
            if(!image.empty())
                estimator.inputImage(time, image);
        }

        std::chrono::milliseconds dura(2);
        std::this_thread::sleep_for(dura);//休眠2毫米
    }
}

void my_sync_process(){
    //下面是一些临时变量，对象结构体放在for每次都重新申请(可能，但不确定，所以除了默认类型变量都放外面)
    std::chrono::milliseconds dura(10);
    vins::ImageAndPose srv;
    Matrix3d Rs;
    Vector3d Ps;
    double time1=0;
    double last_time1=0;
    int i = WINDOW_SIZE - 2;
    bool get_first_frame_ = false;//接收到第一帧，默认没接收到
    
    
    while(1){
        std::this_thread::sleep_for(dura);//休眠3毫秒

        while(old_img_buf.size()>30){//大于20就出队
            old_img_buf.pop();//出队
        }
        // continue;
        if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR)
        {
            if(!get_first_frame_){
                time1 = last_time1=ros::Time(estimator.Headers[i]).toSec();//初始倒数第二帧的内存的数值，变化了才是第一帧
                get_first_frame_ = true;
            }
            // printf("能处理\n");
            
            time1 = ros::Time(estimator.Headers[i]).toSec();//倒数第二帧的图像
            // if(!get_first_frame_){//如果没获取到第一帧
            //     time1
            // }
            Rs = estimator.Rs[i];
            Ps = estimator.Ps[i];
            // printf("-1-");
            if(std::abs(time1-last_time1) < 1e-6){//如果当前帧的图像处理过
                // printf("跳过了%f,%f\n",time1,last_time1);
                continue;//跳过
            }
            if(old_img_buf.empty()){
                continue;
            }
            // printf("-2-");
            last_time1 = old_img_buf.front()->header.stamp.toSec();//获取第一个图像缓存的时间
            // printf("-3-");
            while(std::abs(time1-last_time1) > 1e-6){//如果和当前关键帧时间差值几乎相等，就认为找到了，退出循环
                    old_img_buf.pop();//否则就是没找到，出队
                    if(old_img_buf.empty()){
                        break;
                    }
                    last_time1 = old_img_buf.front()->header.stamp.toSec();//等于新的时间
            }
            if(old_img_buf.empty()){
                continue;
            }
            printf("识别了\n");
            //接下来就是将图像发送给语义分割网络进行分割，提取围栏轮廓
            //图像部分
            srv.request.fence_image.header = old_img_buf.front()->header;
            srv.request.fence_image.height = old_img_buf.front()->height;
            srv.request.fence_image.width = old_img_buf.front()->width;
            srv.request.fence_image.is_bigendian = old_img_buf.front()->is_bigendian;
            srv.request.fence_image.step = old_img_buf.front()->step;
            srv.request.fence_image.data = old_img_buf.front()->data;
            srv.request.fence_image.encoding = old_img_buf.front()->encoding;
            //位姿部分
            srv.request.pose.position.x = Ps.x();
            srv.request.pose.position.y = Ps.y();   
            srv.request.pose.position.z = Ps.z();
            Eigen::Quaterniond q(Rs);
            srv.request.pose.orientation.x = q.x();
            srv.request.pose.orientation.y = q.y();
            srv.request.pose.orientation.z = q.z();
            srv.request.pose.orientation.w = q.w();
            ROS_WARN("call Start");
            image_client.call(srv);
            ROS_WARN("Response OK");
            last_time1 = time1;//发送成功，更新历史时间为当前时间，并且开始发送下一帧
        }
    }
}
// 输入imu的msg信息，进行解算并把imu数据输入到estimator
void imu_callback(const sensor_msgs::ImuConstPtr &imu_msg)
{
    double t = imu_msg->header.stamp.toSec();
    double dx = imu_msg->linear_acceleration.x;
    double dy = imu_msg->linear_acceleration.y;
    double dz = imu_msg->linear_acceleration.z;
    double rx = imu_msg->angular_velocity.x;
    double ry = imu_msg->angular_velocity.y;
    double rz = imu_msg->angular_velocity.z;
    Vector3d acc(dx, dy, dz);
    Vector3d gyr(rx, ry, rz);
    estimator.inputIMU(t, acc, gyr);//imu输入到estimator，将imu数据存储到buf，如果初始化完成进行预积分
    return;
}

// 把特征点的点云msg输入到estimator
void feature_callback(const sensor_msgs::PointCloudConstPtr &feature_msg)
{
    map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> featureFrame;
    for (unsigned int i = 0; i < feature_msg->points.size(); i++)
    {
        int feature_id = feature_msg->channels[0].values[i];
        int camera_id = feature_msg->channels[1].values[i];
        double x = feature_msg->points[i].x;
        double y = feature_msg->points[i].y;
        double z = feature_msg->points[i].z;
        double p_u = feature_msg->channels[2].values[i];
        double p_v = feature_msg->channels[3].values[i];
        double velocity_x = feature_msg->channels[4].values[i];
        double velocity_y = feature_msg->channels[5].values[i];
        if(feature_msg->channels.size() > 5)
        {
            double gx = feature_msg->channels[6].values[i];
            double gy = feature_msg->channels[7].values[i];
            double gz = feature_msg->channels[8].values[i];
            pts_gt[feature_id] = Eigen::Vector3d(gx, gy, gz);
            //printf("receive pts gt %d %f %f %f\n", feature_id, gx, gy, gz);
        }
        ROS_ASSERT(z == 1);
        Eigen::Matrix<double, 7, 1> xyz_uv_velocity;
        xyz_uv_velocity << x, y, z, p_u, p_v, velocity_x, velocity_y;
        featureFrame[feature_id].emplace_back(camera_id,  xyz_uv_velocity);
    }
    double t = feature_msg->header.stamp.toSec();
    estimator.inputFeature(t, featureFrame);
    return;
}
// 是否重启estimator，并重新设置参数
void restart_callback(const std_msgs::BoolConstPtr &restart_msg)
{
    if (restart_msg->data == true)
    {
        ROS_WARN("restart the estimator!");
        estimator.clearState();
        estimator.setParameter();
    }
    return;
}
// 是否使用IMU
void imu_switch_callback(const std_msgs::BoolConstPtr &switch_msg)
{
    if (switch_msg->data == true)//如果为true
    {
        //ROS_WARN("use IMU!");
        estimator.changeSensorType(1, STEREO);//使用imu为1，使用双目保持不变
    }
    else
    {
        //ROS_WARN("disable IMU!");
        estimator.changeSensorType(0, STEREO);//使用imu为0，使用双目保持不变
    }
    return;
}
// 相机的开关
void cam_switch_callback(const std_msgs::BoolConstPtr &switch_msg)
{
    if (switch_msg->data == true)
    {
        //ROS_WARN("use stereo!");
        estimator.changeSensorType(USE_IMU, 1);
    }
    else
    {
        //ROS_WARN("use mono camera (left)!");
        estimator.changeSensorType(USE_IMU, 0);
    }
    return;
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "vins_estimator");//初始化ROS框架，节点名称vins_estimator
    ros::NodeHandle n("~");//创建了一个名为 n 的私有命名空间
    ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME, ros::console::levels::Info);//默认日志记录器的日志级别设置为 "Info"
    // ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME, ros::console::levels::Debug);//默认日志记录器的日志级别设置为 "Info"

    if(argc != 2)//如果参数个数不为2就返回
    {
        printf("please intput: rosrun vins vins_node [config file] \n"
               "for example: rosrun vins vins_node "
               "~/catkin_ws/src/VINS-Fusion/config/euroc/euroc_stereo_imu_config.yaml \n");
        return 1;
    }

    string config_file = argv[1];//第一个参数是配置文件yaml
    printf("config_file: %s\n", argv[1]);//输出文件名称

    readParameters(config_file);// 读取参数
    estimator.setParameter();// 设置参数

#ifdef EIGEN_DONT_PARALLELIZE
    ROS_DEBUG("EIGEN_DONT_PARALLELIZE");
#endif

    ROS_WARN("waiting for image and imu...");

    registerPub(n);
    ros::service::waitForService("/ImageAndPose_server");
    image_client = n.serviceClient<vins::ImageAndPose>("/ImageAndPose_server"); //发送图像和对应里程计
    // pub_depth_point_cloud = n.advertise<sensor_msgs::PointCloud2>("depth_point_cloud", 1000);//自己的话题
    // pub_fence_point_cloud = n.advertise<sensor_msgs::PointCloud>("fence_point_cloud", 1000);//自己的话题
    // pub_ceshi = n.advertise<sensor_msgs::Image>("client_ceshi", 1000);//自己的话题
    // pub_waypoint = n.advertise<geometry_msgs::Point>("/my_waypoint", 1000);//发布路径点
    // startup_subscriber = n.subscribe("/my_startup", 1, startupCallback);
    printf("1\n");
    // line_pub = n.advertise<visualization_msgs::Marker>("/line_marker", 1000);
    ros::Subscriber sub_imu = n.subscribe(IMU_TOPIC, 2000, imu_callback, ros::TransportHints().tcpNoDelay());//订阅imu，将imu数据存储到buf，如果初始化完成进行预积分
    ros::Subscriber sub_feature = n.subscribe("/feature_tracker/feature", 2000, feature_callback);//订阅特征(未注释)
    ros::Subscriber sub_img0 = n.subscribe(IMAGE0_TOPIC, 100, img0_callback);//订阅图像0，放到buf
    ros::Subscriber sub_img1 = n.subscribe(IMAGE1_TOPIC, 100, img1_callback);//订阅图像1，放到buf
    //ros::Subscriber sub_img0 = n.subscribe("/camera/infra1/image_rect_raw", 100, img0_callback);//订阅图像0，放到buf
    //ros::Subscriber sub_img1 = n.subscribe("/camera/infra2/image_rect_raw", 100, img1_callback);//订阅图像1，放到buf
    // ros::Subscriber sub_depth = n.subscribe("/iris_0/realsense/depth_camera/depth/image_raw", 100, depth_callback);//订阅深度图，放到buf
    ros::Subscriber sub_restart = n.subscribe("/vins_restart", 100, restart_callback);//订阅重启
    ros::Subscriber sub_imu_switch = n.subscribe("/vins_imu_switch", 100, imu_switch_callback);//是否使用imu订阅
    ros::Subscriber sub_cam_switch = n.subscribe("/vins_cam_switch", 100, cam_switch_callback);//是否使用图像订阅
    printf("2\n");
    std::thread sync_thread{sync_process};//新线程运行sync_process
    std::thread my_sync_thread{my_sync_process};//新线程运行my_sync_process
    ros::spin();

    return 0;
}
