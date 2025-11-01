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
#include "vins/Image2masks.h"
#include <pcl/point_types.h>
#include <pcl/conversions.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/approximate_voxel_grid.h>
#include "std_msgs/Empty.h"  // 确保这一行存在


// #include "vision_msgs/ImageQuery.h"

Estimator estimator; //程序第一个运行的代码，在构造函数里面会初始化一些内容

queue<sensor_msgs::ImuConstPtr> imu_buf;
queue<sensor_msgs::PointCloudConstPtr> feature_buf;
queue<sensor_msgs::ImageConstPtr> img0_buf;
queue<sensor_msgs::ImageConstPtr> img1_buf;
queue<sensor_msgs::ImageConstPtr> depth_buf;
queue<sensor_msgs::ImageConstPtr> old_img_buf;
std::mutex m_buf;
std::mutex mProcess;

ros::Publisher pub_depth_point_cloud;//自己的话题
ros::Publisher pub_fence_point_cloud;//自己的话题，围栏的栅格地图
ros::ServiceClient image_client;//自己的客户端
ros::Publisher pub_ceshi;//自己的话题
ros::Publisher pub_waypoint;//发布路径点
ros::Subscriber startup_subscriber;
//  ros::Publisher line_pub;
int startup = 0;//等待发送路径点
void startupCallback(const std_msgs::Empty& msg) {
    // 在这里执行你想要在接收到启动信号后立即执行的代码
    ROS_INFO("Received startup signal. Starting the desired code.");
    startup = 1;//开始发送路径点
}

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
void depth_callback(const sensor_msgs::ImageConstPtr &img_msg)
{
    m_buf.lock();
    depth_buf.push(img_msg);
    m_buf.unlock();
    // printf("有图像\n");
}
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
    cv::Mat depth_image_;
    cv_bridge::CvImagePtr cv_ptr;
    // md_.proj_points_.clear();
    int proj_points_cnt = 0;//计数

    uint16_t *row_ptr;
    // int cols = current_img_.cols, rows = current_img_.rows;
    int cols = depth_image_.cols;//宽度，几列
    int rows = depth_image_.rows;//高度，几行
    int skip_pixel_ = 1;//跳过几个像素采样
    Eigen::Vector3d pt_cur, pt_world, pt_reproj;
    const double inv_factor = 1.0 / 1000.0;//缩放因子的逆
    int depth_filter_margin_ = 2;//过滤深度图边缘
    double depth_filter_mindist_ = 0.001;//最小深度阈值
    double depth_filter_maxdist_ = 10;//最大深度阈值
    // double cx_ = 320.5;
    // double cy_ = 240.5;
    // double fx_ = 554.254691191187;
    // double fy_ = 554.254691191187;
    // double cx_ = 640.5;
    // double cy_ = 360.5;
    // double fx_ = 1108.509382382374;
    // double fy_ = 1108.509382382374;
    double cx_ = 320.5;
    double cy_ = 240.5;
    double fx_ = 319.9988245765257;
    double fy_ = 319.9988245765257;
    double depth;
    int i = WINDOW_SIZE - 2;
    std_msgs::Header header;
    double last_time1=0;
    Matrix3d Rs;
    Vector3d Ps;
    double old_time;
    sensor_msgs::Image res;
    cv_bridge::CvImageConstPtr ptr;
    cv::Mat mask;
    uint8_t *mask_ptr;
    double time0=0;
    double time1=0;
    int resolution_inv_ = 2;//分辨率，1m几个栅格
    double resolution_ = 0.5;//分辨率，1m几个栅格
    // int resolution_inv_ = 1;//分辨率，1m几个栅格
    // double resolution_ = 1;//分辨率，1m几个栅格
    // pair<Eigen::Vector3i,int> mapPoint;//存储栅格地图坐标，被击中次数
    std::list<pair<Eigen::Vector3i,int>> maps;//存储栅格地图
    Vector3i PsPoint;//当前位置栅格地图点
    // sensor_msgs::PointCloud point_cloud;
    pcl::PointCloud<pcl::PointXYZ> point_cloud;
    sensor_msgs::PointCloud point_cloud_fence;
    auto publish_it = maps.end();//获取maps的头节点迭代器
    int limit = 10;//击中次数阈值
    int distance = 3.5;//距离围栏距离
    double angle_limit = 0.5;//围栏相邻相邻角度阈值(angle_limit为cos()后的值)
    double max_depth = 10000;//深度相机最大深度值，单位mm
    Vector3i last_n(0,0,1);//保存上一次的方向向量,初始z设置为1，表示还未执行
    int fenceSide = 0; //-1围栏在无人机左侧，1围栏在无人机右侧，0是还没有初始化完成
    point_cloud_fence.header.frame_id="world";
    //下面是一些临时变量，对象结构体放在for每次都重新申请(可能，但不确定，所以除了默认类型变量都放外面)
    std::chrono::milliseconds dura(3);
    vins::Image2masks srv;
    cv::Mat depth_image_8bit;
    while(1){
        std::this_thread::sleep_for(dura);//休眠3毫秒
        // printf("线程在运行%d\n",Estimator::SolverFlag::NON_LINEAR);
        while(depth_buf.size()>10){//大于10就出队
            depth_buf.pop();//出队
        }
        while(old_img_buf.size()>20){//大于20就出队
            old_img_buf.pop();//出队
        }
        if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR)
        {
            // printf("能处理\n");
            if(!startup){//如果startup等于0
                continue;//跳过
            }
            time1 = ros::Time(estimator.Headers[i]).toSec();//倒数第二帧的图像
            Rs = estimator.Rs[i];
            Ps = estimator.Ps[i];

            if(std::abs(time1-last_time1) < 1e-6){//如果当前帧的图像处理过
                // printf("跳过了%f,%f\n",time1,last_time1);
                continue;//跳过
            }
            //depth_buf深度图像不为空，并且//深度图小于倒数第二帧减去0.03就出队，while循环就不用等1ms的延时了
            while(depth_buf.size()>0&&(time0 = depth_buf.front()->header.stamp.toSec())<time1-0.003){
                depth_buf.pop();//出队
            }
            // if(time0<time1-0.03){//深度图小于倒数第二帧减去0.02
            //     depth_buf.pop();//出队
            //     // printf("出队了\n");
            // }else if(time0<=time1+0.03){//否则就是深度图大于等于倒数第二帧减去0.02并且小于等于加上0.02，时间同步
            if(time0<=time1+0.003){//否则就是深度图大于等于倒数第二帧减去0.02并且小于等于加上0.02，时间同步    
                // printf("处理了\n");
                for (int i = 0; i < 3; ++i) PsPoint(i) = floor(Ps(i) * resolution_inv_);//转成栅格地图点
                        
                // pcl::PointCloud<pcl::PointXYZ> point_cloud;
                old_time = old_img_buf.front()->header.stamp.toSec();
                while(std::abs(time1-old_time) > 1e-6){
                        old_img_buf.pop();
                        old_time = old_img_buf.front()->header.stamp.toSec();
                }
                srv.request.request_image.header = old_img_buf.front()->header;
                srv.request.request_image.height = old_img_buf.front()->height;
                srv.request.request_image.width = old_img_buf.front()->width;
                srv.request.request_image.is_bigendian = old_img_buf.front()->is_bigendian;
                srv.request.request_image.step = old_img_buf.front()->step;
                srv.request.request_image.data = old_img_buf.front()->data;
                srv.request.request_image.encoding = old_img_buf.front()->encoding;
                ROS_WARN("call Start");
                image_client.call(srv);
                ROS_WARN("Response OK");
                res = srv.response.response_image;
                last_time1 = time1;
                if(res.data[0]==2){
                    ROS_WARN("spik depth");
                    continue;
                }
                ptr = cv_bridge::toCvCopy(res, sensor_msgs::image_encodings::MONO8);
                mask = ptr->image;
                // if(ptr.data)
                // pub_ceshi.publish(res);
                // ROS_WARN("发布了");
                cv_ptr = cv_bridge::toCvCopy(depth_buf.front(), depth_buf.front()->encoding);//获取深度图
                if (depth_buf.front()->encoding == sensor_msgs::image_encodings::TYPE_32FC1)//如果是TYPE_32FC1
                {
                    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, 1000.0);//m转换成mm，存储到无符号16位
                    // printf("转换了\n");
                }
                // cv::Mat result = cv::Mat::zeros(mask.size(), mask.type());
                cv_ptr->image.copyTo(depth_image_);//获取到深度图
                cols = depth_image_.cols;//宽度，几列
                rows = depth_image_.rows;//高度，几行
                depth_image_.convertTo(depth_image_8bit, CV_8U, 255.0 / max_depth);//这里不是以65535而是深度最大值作为255，层次更分明
                depth_image_8bit.setTo(255, depth_image_8bit == 0);
                //下面这个是自适应阈值分割，现在的效果是灰度值小于阈值为白色，大于阈值为黑色，阈值是31范围计算高斯加权的值减去2，因为围栏数值小，所以是阈值靠近围栏
                //然后31这个范围后面应该根据网孔大小自适应，得大于网孔大小，然后阈值的话因为深度是10000，所以10000/255=里面是约等于39.215686275,也就是这里的1
                //相当于离围栏近了3.9厘米
                // 先不考虑，节省cpu算力cv::adaptiveThreshold(depth_image_8bit, depth_image_8bit, 255, cv::ADAPTIVE_THRESH_GAUSSIAN_C, cv::THRESH_BINARY_INV, 5, 5);
                
                // result.setTo(255,(mask != 0) & (depth_image_8bit != 0));//将深度学习掩码以及前背景分离掩码合并
                mask = (mask != 0) & (depth_image_8bit != 0);

                // // 创建一个 Marker 消息
                // visualization_msgs::Marker line_marker;
                
                // // 设置 Marker 类型为线段
                // line_marker.type = visualization_msgs::Marker::LINE_STRIP;

                // // 设置命名空间和 ID，确保唯一性
                // line_marker.header.frame_id = "world";
                // line_marker.header.stamp = ros::Time::now();
                // line_marker.ns = "line_namespace";
                // line_marker.id = 0;

                // // 设置线段的起点和终点
                // geometry_msgs::Point start_point;
                // start_point.x = Ps(0);
                // start_point.y = Ps(1);
                // start_point.z = Ps(2);
                // geometry_msgs::Point end_point;
                // Eigen::Vector3d result_vector((Rs * estimator.ric[0])(0, 2)*100, (Rs * estimator.ric[0])(1, 2)*100, 0);
                // Eigen::Vector3d end = result_vector + Ps;;
                // end_point.x = end(0);
                // end_point.y = end(1);
                // end_point.z = end(2);

                // line_marker.points.push_back(start_point);
                // line_marker.points.push_back(end_point);

                // // 设置线段的颜色和尺寸
                // line_marker.color.r = 1.0;
                // line_marker.color.g = 0.0;
                // line_marker.color.b = 0.0;
                // line_marker.color.a = 1.0;
                // line_marker.scale.x = 0.1;  // 线段的宽度

                // // 发布 Marker 消息
                // line_pub.publish(line_marker);




                //下面是显示阈值分割后的效果
                // depth_image_8bit.setTo(150,(mask != 0) & (depth_image_8bit != 0));//将深度学习掩码以及前背景分离掩码合并
                // cv_bridge::CvImage img_bridge;
                // sensor_msgs::Image img_msg;
                // std_msgs::Header header; // 默认构造头部
                // header.stamp = ros::Time::now(); // 时间戳
                // img_bridge = cv_bridge::CvImage(header, sensor_msgs::image_encodings::MONO8, depth_image_8bit);
                // img_bridge.toImageMsg(img_msg);
                // pub_ceshi.publish(img_msg);
                //上面是显示阈值分割后的效果
                for (int v = depth_filter_margin_; v < rows - depth_filter_margin_; v += skip_pixel_)//过滤深度图边像素为2
                {
                    row_ptr = depth_image_.ptr<uint16_t>(v) + depth_filter_margin_;//v是行的索引，这里加mp_.depth_filter_margin_是给列加的，相当于row_ptr从(2,0)->(2,2)
                    mask_ptr = mask.ptr<uint8_t>(v) + depth_filter_margin_;//v是行的索引，这里加mp_.depth_filter_margin_是给列加的，相当于row_ptr从(2,0)->(2,2)
                    for (int u = depth_filter_margin_; u < cols - depth_filter_margin_;
                        u += skip_pixel_)
                    {
                        row_ptr = row_ptr + skip_pixel_;//移动到下一个位置（2，4）
                        mask_ptr = mask_ptr + skip_pixel_;//移动到下一个位置（2，4）
                        if(*(mask_ptr-1)==0){//如果当前掩码为0，跳过这个深度
                            continue;
                        }
                        depth = *(row_ptr-1) * inv_factor;//获取当前深度。第一个深度是(2,2)
                        

                        // filter depth
                        // depth += rand_noise_(eng_);
                        // if (depth > 0.01) depth += rand_noise2_(eng_);

                        if (depth < depth_filter_mindist_)//||depth > depth_filter_maxdist_)//如果当前位置小于最小深度相机光线，或者长度大于最大值
                        {
                            continue;//丢弃这个深度
                        }

                        // project to world frame
                        pt_cur(0) = (u - cx_) * depth / fx_;//像素2d坐标投影到相机坐标系3d点
                        pt_cur(1) = (v - cy_) * depth / fy_;
                        pt_cur(2) = depth;
                        
                        pt_world = Rs * estimator.ric[0] * pt_cur + Ps;// + Rs * estimator.tic[0];//相机坐标系3d点变换到世界坐标3d点
                        // if (!isInMap(pt_world)) {
                        //   pt_world = closetPointInMap(pt_world, md_.camera_pos_);
                        // }

                        // md_.proj_points_[md_.proj_points_cnt++] = pt_world;//赋值
                        // geometry_msgs::Point32 p;
                        pair<Eigen::Vector3i,int> mapPoint;//新建栅格地图点
                        for (int i = 0; i < 3; ++i) mapPoint.first(i) = floor(pt_world(i) * resolution_inv_);//转成栅格地图点
                        auto it = std::find_if(maps.rbegin(), maps.rend(),//从链表尾部查找，看当前点是否存在
                            [mapPoint](const pair<Eigen::Vector3i,int>& point) {
                                return point.first == mapPoint.first;
                            }
                        );
                        // 检查元素是否存在
                        if (it != maps.rend()) {//如果存在
                            it->second++;//击中次数+1
                            if(it->second==limit){//如果大于击中阈值
                                geometry_msgs::Point32 p;
                                p.x = (mapPoint.first(0) + 0.5) * resolution_;//栅格地图变成米制单位
                                p.y = (mapPoint.first(1) + 0.5) * resolution_;//栅格地图变成米制单位
                                p.z = (mapPoint.first(2) + 0.5) * resolution_;//栅格地图变成米制单位
                                point_cloud_fence.points.push_back(p);
                            }
                        }else{//否则不存在，需要插入到列表中
                            mapPoint.second = 1;//击中一次
                            int distanceIt=0;
                            int distanceP = (PsPoint - mapPoint.first).array().abs().sum();
                            int len = maps.size();
                            if(len==0){//列表为0，直接插入
                                maps.push_back(mapPoint);
                            }else{
                                for (auto it = maps.rbegin(); it != maps.rend(); ++it) {
                                    distanceIt = (PsPoint - it->first).array().abs().sum();
                                    if(distanceIt<distanceP){//如果插入点距离大于最后一个节点距离
                                        maps.insert(it.base(), mapPoint);
                                        break;
                                    }
                                }
                                if(maps.size()== len){//列表大小不变，所有元素都大于mapPoint
                                    maps.push_front(mapPoint);
                                }
                            }
                        }
                        // pcl::PointXYZ p;
                        // p.x = pt_world(0);
                        // p.y = pt_world(1);
                        // p.z = pt_world(2);
                        // point_cloud.push_back(p);
                        // check consistency with last image, disabled...
                        // if (false)//检查上一帧和当前帧的深度一致性，弃用
                        // {
                        //     pt_reproj = last_camera_r_inv * (pt_world - md_.last_camera_pos_);
                        //     double uu = pt_reproj.x() * mp_.fx_ / pt_reproj.z() + mp_.cx_;
                        //     double vv = pt_reproj.y() * mp_.fy_ / pt_reproj.z() + mp_.cy_;

                        //     if (uu >= 0 && uu < cols && vv >= 0 && vv < rows)
                        //     {
                        //     if (fabs(md_.last_depth_image_.at<uint16_t>((int)vv, (int)uu) * inv_factor -
                        //             pt_reproj.z()) < mp_.depth_filter_tolerance_)
                        //     {
                        //         md_.proj_points_[md_.proj_points_cnt++] = pt_world;
                        //     }
                        //     }
                        //     else
                        //     {
                        //     md_.proj_points_[md_.proj_points_cnt++] = pt_world;
                        //     }
                        // }
                    }
                }
                pub_fence_point_cloud.publish(point_cloud_fence);//发布围栏的栅格点云
                // 假设你已经有一个 pcl::PointCloud<pcl::PointXYZ> 类型的点云
                // // pcl::PointCloud<pcl::PointXYZ>::Ptr point_cloud(new pcl::PointCloud<pcl::PointXYZ>);
                // pcl::PointCloud<pcl::PointXYZ>::Ptr point_cloud_ptr = boost::make_shared<pcl::PointCloud<pcl::PointXYZ>>(point_cloud);
                // // 创建体素滤波器对象
                // pcl::ApproximateVoxelGrid<pcl::PointXYZ> sor;

                // // 设置体素的大小，这里为10x10x10
                // sor.setLeafSize(2.0f, 2.0f, 10.0f);

                // // 应用体素滤波器
                // pcl::PointCloud<pcl::PointXYZ>::Ptr point_cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
                // sor.setInputCloud(point_cloud_ptr);
                // sor.filter(*point_cloud_filtered);
                //  // 将 PCL 点云类型转换为 sensor_msgs::PointCloud2
                // sensor_msgs::PointCloud2 ros_cloud_filtered;
                // point_cloud_filtered->width = point_cloud_filtered->points.size();
                // ROS_WARN("有%d个点\n",point_cloud_filtered->width);    
                // point_cloud_filtered->height = 1;
                // point_cloud_filtered->is_dense = true;
                // point_cloud_filtered->header.frame_id = "world";
                // pcl::toROSMsg(*point_cloud_filtered, ros_cloud_filtered);
                
                // pub_depth_point_cloud.publish(ros_cloud_filtered);
                
            }else{
                // printf("没对齐\n");
            }
            if(startup){//如果开启了发送才会发送
                if(publish_it==maps.end()){//如果是列表末尾
                    publish_it = maps.begin();//list是双向循环链表，它的begin是head_->next
                }
                // printf("接受了%d\n",maps.size());
                if (maps.size() > 1 && publish_it != maps.end()) {
                    printf("满足了%d\n",maps.size());
                    // 遍历 maps，从 publish_it 位置开始
                    while (1) {
                        if (publish_it->second > limit) {
                            // 在 publish_it 之后寻找满足条件的元素
                            printf("满足了阈值了\n");
                            auto next_it = std::next(publish_it);
                            if(next_it== maps.end()){
                                printf("在末尾\n");
                            }
                            for (; next_it != maps.end(); ++next_it) {
                                int manhattanDistance = (next_it->first - publish_it->first).array().abs().sum();
                                printf("距离为%d\n",manhattanDistance);
                                if (next_it->second > limit &&
                                    manhattanDistance >= 4
                                    // &&
                                    // manhattanDistance<= 20) {
                                ){
                                    // 满足条件的操作
                                    if(fenceSide==0){//如果还没判断围栏在哪侧
                                        
                                        Vector2d pos;
                                        for (int i = 0; i < 2; ++i) pos(i) = (publish_it->first(i) + 0.5) * resolution_;//栅格地图变成米制单位
                                        
                                        Vector2d side_f((Rs * estimator.ric[0])(0, 2),(Rs * estimator.ric[0])(1, 2));//摄像头xy轴方向向量
                                        Vector2d side_n(-(Rs * estimator.ric[0])(1, 2),(Rs * estimator.ric[0])(0, 2));//摄像头xy轴方向向量左旋转90度
                                        
                                        
                                        Vector2d ba = pos - Ps.head<2>();//获取无人机指向围栏点的方向向量
                                        if(side_n.dot(ba)>0){//如果无人机指向围栏的向量与摄像头左转90的方向向量点积大于0，也就是小于90度
                                            fenceSide = -1;//围栏在无人机左侧
                                        }else{
                                            fenceSide = 1;//围栏在无人机右侧
                                        }
                                    }
                                    Vector3i n = (next_it->first-publish_it->first);//获取方向向量
                                    n(2)=0;//赋值0作为下面的判断向量
                                    // 计算向量的点积
                                    int dotProduct = last_n.dot(n);

                                    // 计算向量的模的乘积
                                    int magnitudeProduct = last_n.norm() * n.norm();
                                    if(last_n(2)==0&&dotProduct < angle_limit * magnitudeProduct){//如果不是第一次运行并且角度大于angle_limit
                                        continue;
                                    }
                                    last_n = n;//第一次运行或者点积大于等于0是锐角，更新历史方向向量并继续执行
                                    Vector3i a = (next_it->first+publish_it->first);//相加
                                    Vector3d nv = (fenceSide == -1) ? Vector3d(n(1), -n(0), 0) : Vector3d(-n(1), n(0), 0);//-1是围栏在无人机左侧
                                    nv =nv.normalized()*distance;//获取垂直单位向量
                                    Vector3d m;//存储中点
                                    for (int i = 0; i < 3; ++i) m(i) = (a(i) + 1) * resolution_/2;//栅格地图变成米制单位
                                    geometry_msgs::Point point;
                                    m = m + nv;
                                    point.x = m(0);
                                    point.y = m(1);
                                    point.z = m(2);
                                    pub_waypoint.publish(point);
                                    pcl::PointXYZ pt;
                                    pt.x = m(0);
                                    pt.y = m(1);
                                    pt.z = m(2);
                                    point_cloud.push_back(pt);

                                    point_cloud.width = point_cloud.points.size();
                                    point_cloud.height = 1;
                                    point_cloud.is_dense = true;
                                    point_cloud.header.frame_id = "world";
                                    sensor_msgs::PointCloud2 cloud_msg;

                                    pcl::toROSMsg(point_cloud, cloud_msg);
                                    pub_depth_point_cloud.publish(cloud_msg);
                                    publish_it = next_it;
                                }
                            }
                            if(next_it == maps.end())//next到了循环的末尾，说明已经遍历完毕
                                break;
                        }else if(std::next(publish_it)!=maps.end()){//否则当前节点不大于阈值时候
                            publish_it++;//判断下一个点
                        }
                    }
                }
            }
            // int i = WINDOW_SIZE - 2;
            // //Vector3d P = estimator.Ps[i] + estimator.Rs[i] * estimator.tic[0];
            // Vector3d P = estimator.Ps[i];
            // Quaterniond R = Quaterniond(estimator.Rs[i]);

            // nav_msgs::Odometry odometry;
            // odometry.header.stamp = ros::Time(estimator.Headers[WINDOW_SIZE - 2]);
            // odometry.header.frame_id = "world";
            // odometry.pose.pose.position.x = P.x();
            // odometry.pose.pose.position.y = P.y();
            // odometry.pose.pose.position.z = P.z();
            // odometry.pose.pose.orientation.x = R.x();
            // odometry.pose.pose.orientation.y = R.y();
            // odometry.pose.pose.orientation.z = R.z();
            // odometry.pose.pose.orientation.w = R.w();
            // //printf("time: %f t: %f %f %f r: %f %f %f %f\n", odometry.header.stamp.toSec(), P.x(), P.y(), P.z(), R.w(), R.x(), R.y(), R.z());

            // pub_keyframe_pose.publish(odometry);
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
    ros::service::waitForService("/my_server");
    image_client = n.serviceClient<vins::Image2masks>("/my_server");
    pub_depth_point_cloud = n.advertise<sensor_msgs::PointCloud2>("depth_point_cloud", 1000);//自己的话题
    pub_fence_point_cloud = n.advertise<sensor_msgs::PointCloud>("fence_point_cloud", 1000);//自己的话题
    pub_ceshi = n.advertise<sensor_msgs::Image>("client_ceshi", 1000);//自己的话题
    pub_waypoint = n.advertise<geometry_msgs::Point>("/my_waypoint", 1000);//发布路径点
    startup_subscriber = n.subscribe("/my_startup", 1, startupCallback);
    printf("1\n");
    // line_pub = n.advertise<visualization_msgs::Marker>("/line_marker", 1000);
    ros::Subscriber sub_imu = n.subscribe(IMU_TOPIC, 2000, imu_callback, ros::TransportHints().tcpNoDelay());//订阅imu，将imu数据存储到buf，如果初始化完成进行预积分
    ros::Subscriber sub_feature = n.subscribe("/feature_tracker/feature", 2000, feature_callback);//订阅特征(未注释)
    ros::Subscriber sub_img0 = n.subscribe(IMAGE0_TOPIC, 100, img0_callback);//订阅图像0，放到buf
    ros::Subscriber sub_img1 = n.subscribe(IMAGE1_TOPIC, 100, img1_callback);//订阅图像1，放到buf
    ros::Subscriber sub_depth = n.subscribe("/iris_0/realsense/depth_camera/depth/image_raw", 100, depth_callback);//订阅深度图，放到buf
    ros::Subscriber sub_restart = n.subscribe("/vins_restart", 100, restart_callback);//订阅重启
    ros::Subscriber sub_imu_switch = n.subscribe("/vins_imu_switch", 100, imu_switch_callback);//是否使用imu订阅
    ros::Subscriber sub_cam_switch = n.subscribe("/vins_cam_switch", 100, cam_switch_callback);//是否使用图像订阅
    printf("2\n");
    std::thread sync_thread{sync_process};//新线程运行sync_process
    std::thread my_sync_thread{my_sync_process};//新线程运行my_sync_process
    ros::spin();

    return 0;
}
