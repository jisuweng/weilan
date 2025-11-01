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

#include "feature_tracker.h"
#include <opencv2/imgproc/types_c.h>

bool FeatureTracker::inBorder(const cv::Point2f &pt)// 判断状态点是否超出边界
{
    const int BORDER_SIZE = 1;//边界框宽度，1像素
    int img_x = cvRound(pt.x);//cvRound是四舍五入
    int img_y = cvRound(pt.y);
    return BORDER_SIZE <= img_x && img_x < col - BORDER_SIZE && BORDER_SIZE <= img_y && img_y < row - BORDER_SIZE;
}

double distance(cv::Point2f pt1, cv::Point2f pt2)
{
    //printf("pt1: %f %f pt2: %f %f\n", pt1.x, pt1.y, pt2.x, pt2.y);
    double dx = pt1.x - pt2.x;
    double dy = pt1.y - pt2.y;
    return sqrt(dx * dx + dy * dy);
}

void reduceVector(vector<cv::Point2f> &v, vector<uchar> status)
{
    int j = 0;
    for (int i = 0; i < int(v.size()); i++)
        if (status[i])
            v[j++] = v[i];
    v.resize(j);
}

void reduceVector(vector<int> &v, vector<uchar> status)
{
    int j = 0;
    for (int i = 0; i < int(v.size()); i++)
        if (status[i])
            v[j++] = v[i];
    v.resize(j);
}

FeatureTracker::FeatureTracker()
{
    stereo_cam = 0;
    n_id = 0;
    hasPrediction = false;
}

// 对跟踪点进行排序并去除密集点
// 对跟踪到的特征点，按照被追踪到的次数排序并依次选点，使用mask进行类似非极大抑制，半径为30，去掉密集点，
// 使特征点分布均匀。对跟踪到的特征点从大到小排序并去除密集的点。
void FeatureTracker::setMask()
{
    mask = cv::Mat(row, col, CV_8UC1, cv::Scalar(255));// 建立对应的掩码，初始化每个值为255

    // prefer to keep features that are tracked for long time，// 保存长时间跟踪到的特征点
    // 构造(cnt，pts，id)序列，（追踪次数，当前特征点坐标，id）
    vector<pair<int, pair<cv::Point2f, int>>> cnt_pts_id;

    for (unsigned int i = 0; i < cur_pts.size(); i++)//把所有追踪得到的点track_cnt放入cnt_pts_id
        cnt_pts_id.push_back(make_pair(track_cnt[i], make_pair(cur_pts[i], ids[i])));
    //按照track_cnt(跟踪次数)从大到小排序
    sort(cnt_pts_id.begin(), cnt_pts_id.end(), [](const pair<int, pair<cv::Point2f, int>> &a, const pair<int, pair<cv::Point2f, int>> &b)
         {
            return a.first > b.first;
         });
    //清空cnt，pts，id并重新存入
    cur_pts.clear();
    ids.clear();
    track_cnt.clear();

    for (auto &it : cnt_pts_id)//遍历数组
    {
        if (mask.at<uchar>(it.second.first) == 255)//如果特征点对应的掩码为255，也就是周围未被处理
        {
            cur_pts.push_back(it.second.first);//存入这个特征点的跟踪次数，二维坐标，id数据
            ids.push_back(it.second.second);
            track_cnt.push_back(it.first);
            cv::circle(mask, it.second.first, MIN_DIST, 0, -1);//将这个特征点周围以MIN_DIST为半径的圆形范围的掩码设置为0，也就是这个区域除了当前特征点其余的会被丢弃，MIN_DIST是超参数yaml里面是30
        }
    }
}
//计算两个像素点的欧氏距离
double FeatureTracker::distance(cv::Point2f &pt1, cv::Point2f &pt2)
{
    //printf("pt1: %f %f pt2: %f %f\n", pt1.x, pt1.y, pt2.x, pt2.y);
    double dx = pt1.x - pt2.x;
    double dy = pt1.y - pt2.y;
    return sqrt(dx * dx + dy * dy);
}

map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> FeatureTracker::trackImage(double _cur_time, const cv::Mat &_img, const cv::Mat &_img1)
{
    TicToc t_r;//// 用于时间统计
    cur_time = _cur_time;//当前时间
    cur_img = _img;//左面相机
    row = cur_img.rows;//高
    col = cur_img.cols;//宽
    cv::Mat rightImg = _img1;//右面相机
    /*
    {
        cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8, 8));
        clahe->apply(cur_img, cur_img);
        if(!rightImg.empty())
            clahe->apply(rightImg, rightImg);
    }
    */
    cur_pts.clear();//清空左目特征

    if (prev_pts.size() > 0)//上一个图像的特征点大于0
    {
        TicToc t_o;// 用于进行对应的计算时间
        vector<uchar> status;// 用于存放特征点的状态
        vector<float> err;// 存放对应的误差
        if(hasPrediction)// 判断是否有预测点使用光流法匹配
        {
            cur_pts = predict_pts;//将预测点作为当前点
            cv::calcOpticalFlowPyrLK(prev_img, cur_img, prev_pts, cur_pts, status, err, cv::Size(21, 21), 1, // 该函数实现了金字塔中Lucas-Kanade光流的稀疏迭代版本
            cv::TermCriteria(cv::TermCriteria::COUNT+cv::TermCriteria::EPS, 30, 0.01), cv::OPTFLOW_USE_INITIAL_FLOW);
            
            int succ_num = 0;
            for (size_t i = 0; i < status.size(); i++)
            {
                if (status[i])
                    succ_num++;
            }
            if (succ_num < 10)//如果成功的点小于10个，就再找一次
               cv::calcOpticalFlowPyrLK(prev_img, cur_img, prev_pts, cur_pts, status, err, cv::Size(21, 21), 3);
        }
        else//没有预测点直接找
            cv::calcOpticalFlowPyrLK(prev_img, cur_img, prev_pts, cur_pts, status, err, cv::Size(21, 21), 3);
        // reverse check
        if(FLOW_BACK)//如果开启反向流检查
        {
            vector<uchar> reverse_status;//反向流状态
            vector<cv::Point2f> reverse_pts = prev_pts;//把上一帧的角点位置保存到另一个变量，因为反向后会改变角点位置
            cv::calcOpticalFlowPyrLK(cur_img, prev_img, cur_pts, reverse_pts, reverse_status, err, cv::Size(21, 21), 1, //两张图像交换估计光流
            cv::TermCriteria(cv::TermCriteria::COUNT+cv::TermCriteria::EPS, 30, 0.01), cv::OPTFLOW_USE_INITIAL_FLOW);
            //cv::calcOpticalFlowPyrLK(cur_img, prev_img, cur_pts, reverse_pts, reverse_status, err, cv::Size(21, 21), 3); 
            for(size_t i = 0; i < status.size(); i++)
            {
                if(status[i] && reverse_status[i] && distance(prev_pts[i], reverse_pts[i]) <= 0.5)//正反向都成功且光流误差不大于0.5像素的标志为1
                {
                    status[i] = 1;
                }
                else
                    status[i] = 0;
            }
        }
        
        for (int i = 0; i < int(cur_pts.size()); i++)// 判断状态点是否超出边界
            if (status[i] && !inBorder(cur_pts[i]))// 超出的状态变成0
                status[i] = 0;
        reduceVector(prev_pts, status);//这四行的作用是，根据光流检查的标志位,来把不好的点去掉，prev_pts是上一帧角点
        reduceVector(cur_pts, status);//cur_pts是跟踪上一帧角点在这一帧的位置
        reduceVector(ids, status);//ids暂时不知道作用，但是估计是给特征点编号
        reduceVector(track_cnt, status);//track_cnt推测是记录角点成功跟踪的次数
        ROS_DEBUG("temporal optical flow costs: %fms", t_o.toc());
        //printf("track cnt %d\n", (int)ids.size());
    }

    for (auto &n : track_cnt)//跟踪次数加1
        n++;

    if (1)
    {
        //rejectWithF();
        ROS_DEBUG("set mask begins");
        TicToc t_m;//开始计时
        setMask();//设置掩码，这里是一个圆形范围内的特征点只有一个
        ROS_DEBUG("set mask costs %fms", t_m.toc());//输出掩码处理时间

        ROS_DEBUG("detect feature begins");
        TicToc t_t;//开始计时
        int n_max_cnt = MAX_CNT - static_cast<int>(cur_pts.size());//计算最大特征点数与当前跟踪特征点数差值
        if (n_max_cnt > 0)//如果大于0
        {
            if(mask.empty())
                cout << "mask is empty " << endl;
            if (mask.type() != CV_8UC1)
                cout << "mask type wrong " << endl;
            cv::goodFeaturesToTrack(cur_img, n_pts, MAX_CNT - cur_pts.size(), 0.01, MIN_DIST, mask);//从当前图像计算新的shi-tomasi角点，存储到n_pts
        }
        else
            n_pts.clear();//否则跟踪的角点已经到达最大值，不需要在当前图像提取新的角点
        ROS_DEBUG("detect feature costs: %f ms", t_t.toc());//从当前图像检测新特征点的时间

        for (auto &p : n_pts)//遍历新特征点数组
        {
            cur_pts.push_back(p);//添加像素坐标
            ids.push_back(n_id++);//编号递增
            track_cnt.push_back(1);//跟踪次数初始化为1
        }
        //printf("feature cnt after add %d\n", (int)ids.size());
    }

    cur_un_pts = undistortedPts(cur_pts, m_camera[0]);//根据相机模型对特征点去畸变，得到去畸变的特征点
    pts_velocity = ptsVelocity(ids, cur_un_pts, cur_un_pts_map, prev_un_pts_map);//计算去畸变像素的移动速度

    if(!_img1.empty() && stereo_cam)//如果是双目
    {
        ids_right.clear();//清空关于右目的数组
        cur_right_pts.clear();
        cur_un_right_pts.clear();
        right_pts_velocity.clear();
        cur_un_right_pts_map.clear();
        if(!cur_pts.empty())//如果当前左目的所有特征点(旧点和新点以及掩码去除密集点后)不为空
        {
            //printf("stereo image; track feature on right image\n");
            vector<cv::Point2f> reverseLeftPts;//计算反向流的左目像素点坐标
            vector<uchar> status, statusRightLeft;//分别是存储正向流的状态，存储反向流的状态
            vector<float> err;
            // cur left ---- cur right
            cv::calcOpticalFlowPyrLK(cur_img, rightImg, cur_pts, cur_right_pts, status, err, cv::Size(21, 21), 3);//计算左目特征点到右目的光流
            // reverse check cur right ---- cur left
            if(FLOW_BACK)//如果开启反向
            {
                cv::calcOpticalFlowPyrLK(rightImg, cur_img, cur_right_pts, reverseLeftPts, statusRightLeft, err, cv::Size(21, 21), 3);//计算反向流
                for(size_t i = 0; i < status.size(); i++)//遍历状态数组
                {
                    if(status[i] && statusRightLeft[i] && inBorder(cur_right_pts[i]) && distance(cur_pts[i], reverseLeftPts[i]) <= 0.5)//将合理的点状态设为1
                        status[i] = 1;
                    else
                        status[i] = 0;
                }
            }

            ids_right = ids;//左目的特征点id设置为右目的特征点id
            reduceVector(cur_right_pts, status);//剔除状态为0的右目特征点和对应id编号
            reduceVector(ids_right, status);
            // only keep left-right pts
            /*
            reduceVector(cur_pts, status);
            reduceVector(ids, status);
            reduceVector(track_cnt, status);
            reduceVector(cur_un_pts, status);
            reduceVector(pts_velocity, status);
            */
            cur_un_right_pts = undistortedPts(cur_right_pts, m_camera[1]);//根据相机模型去畸变
            right_pts_velocity = ptsVelocity(ids_right, cur_un_right_pts, cur_un_right_pts_map, prev_un_right_pts_map);//计算右目的特征点速度
        }
        prev_un_right_pts_map = cur_un_right_pts_map;//更新历史(id，坐标)对为当前右目的(id，坐标)对
    }
    if(SHOW_TRACK)//如果显示特征点
        drawTrack(cur_img, rightImg, ids, cur_pts, cur_right_pts, prevLeftPtsMap);//可视化特征点，就是rviz里面那个左右图像都有的

    prev_img = cur_img;//更新历史图像(左目)
    prev_pts = cur_pts;//更新历史特征点(左目)
    prev_un_pts = cur_un_pts;//更新历史去畸变特征点(左目)
    prev_un_pts_map = cur_un_pts_map;//更新历史去畸变(id,坐标点)对(左目)
    prev_time = cur_time;//更新历史时间
    hasPrediction = false;//是否有预测点使用光流法匹配设置为否

    prevLeftPtsMap.clear();//历史(id,坐标点)对清空
    for(size_t i = 0; i < cur_pts.size(); i++)//遍历当前点数组
        prevLeftPtsMap[ids[i]] = cur_pts[i];//用当前左目特征点和id更新历史(id,坐标点)对

    map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> featureFrame;//要返回的值
    for (size_t i = 0; i < ids.size(); i++)//遍历id
    {
        int feature_id = ids[i];//读取id
        double x, y ,z;//存储无畸变的归一化x,y,z
        x = cur_un_pts[i].x;
        y = cur_un_pts[i].y;
        z = 1;
        double p_u, p_v;//存储当前帧的特征点坐标
        p_u = cur_pts[i].x;
        p_v = cur_pts[i].y;
        int camera_id = 0;//推测这个0为左目
        double velocity_x, velocity_y;//存储特征点速度(速度是去畸变的速度)
        velocity_x = pts_velocity[i].x;
        velocity_y = pts_velocity[i].y;

        Eigen::Matrix<double, 7, 1> xyz_uv_velocity;//存储上面的3个变量
        xyz_uv_velocity << x, y, z, p_u, p_v, velocity_x, velocity_y;//写入
        featureFrame[feature_id].emplace_back(camera_id,  xyz_uv_velocity);//以id为键，以(相机id,xyz_uv_velocity)为值
    }

    if (!_img1.empty() && stereo_cam)//如果为双目
    {
        for (size_t i = 0; i < ids_right.size(); i++)//遍历右目id
        {
            int feature_id = ids_right[i];//和左目流程一样
            double x, y ,z;
            x = cur_un_right_pts[i].x;
            y = cur_un_right_pts[i].y;
            z = 1;
            double p_u, p_v;
            p_u = cur_right_pts[i].x;
            p_v = cur_right_pts[i].y;
            int camera_id = 1;//相机id为1代表右目
            double velocity_x, velocity_y;
            velocity_x = right_pts_velocity[i].x;
            velocity_y = right_pts_velocity[i].y;

            Eigen::Matrix<double, 7, 1> xyz_uv_velocity;
            xyz_uv_velocity << x, y, z, p_u, p_v, velocity_x, velocity_y;
            featureFrame[feature_id].emplace_back(camera_id,  xyz_uv_velocity);//和左目一样，就是相机id这里是1代表右目
        }
    }

    //printf("feature track whole time %f\n", t_r.toc());
    return featureFrame;//返回
}

void FeatureTracker::rejectWithF()
{
    if (cur_pts.size() >= 8)
    {
        ROS_DEBUG("FM ransac begins");
        TicToc t_f;
        vector<cv::Point2f> un_cur_pts(cur_pts.size()), un_prev_pts(prev_pts.size());
        for (unsigned int i = 0; i < cur_pts.size(); i++)
        {
            Eigen::Vector3d tmp_p;
            m_camera[0]->liftProjective(Eigen::Vector2d(cur_pts[i].x, cur_pts[i].y), tmp_p);
            tmp_p.x() = FOCAL_LENGTH * tmp_p.x() / tmp_p.z() + col / 2.0;
            tmp_p.y() = FOCAL_LENGTH * tmp_p.y() / tmp_p.z() + row / 2.0;
            un_cur_pts[i] = cv::Point2f(tmp_p.x(), tmp_p.y());

            m_camera[0]->liftProjective(Eigen::Vector2d(prev_pts[i].x, prev_pts[i].y), tmp_p);
            tmp_p.x() = FOCAL_LENGTH * tmp_p.x() / tmp_p.z() + col / 2.0;
            tmp_p.y() = FOCAL_LENGTH * tmp_p.y() / tmp_p.z() + row / 2.0;
            un_prev_pts[i] = cv::Point2f(tmp_p.x(), tmp_p.y());
        }

        vector<uchar> status;
        cv::findFundamentalMat(un_cur_pts, un_prev_pts, cv::FM_RANSAC, F_THRESHOLD, 0.99, status);
        int size_a = cur_pts.size();
        reduceVector(prev_pts, status);
        reduceVector(cur_pts, status);
        reduceVector(cur_un_pts, status);
        reduceVector(ids, status);
        reduceVector(track_cnt, status);
        ROS_DEBUG("FM ransac: %d -> %lu: %f", size_a, cur_pts.size(), 1.0 * cur_pts.size() / size_a);
        ROS_DEBUG("FM ransac costs: %fms", t_f.toc());
    }
}

void FeatureTracker::readIntrinsicParameter(const vector<string> &calib_file)
{
    for (size_t i = 0; i < calib_file.size(); i++)
    {
        ROS_INFO("reading paramerter of camera %s", calib_file[i].c_str());
        camodocal::CameraPtr camera = CameraFactory::instance()->generateCameraFromYamlFile(calib_file[i]);
        m_camera.push_back(camera);
    }
    if (calib_file.size() == 2)
        stereo_cam = 1;
}

void FeatureTracker::showUndistortion(const string &name)
{
    cv::Mat undistortedImg(row + 600, col + 600, CV_8UC1, cv::Scalar(0));
    vector<Eigen::Vector2d> distortedp, undistortedp;
    for (int i = 0; i < col; i++)
        for (int j = 0; j < row; j++)
        {
            Eigen::Vector2d a(i, j);
            Eigen::Vector3d b;
            m_camera[0]->liftProjective(a, b);
            distortedp.push_back(a);
            undistortedp.push_back(Eigen::Vector2d(b.x() / b.z(), b.y() / b.z()));
            //printf("%f,%f->%f,%f,%f\n)\n", a.x(), a.y(), b.x(), b.y(), b.z());
        }
    for (int i = 0; i < int(undistortedp.size()); i++)
    {
        cv::Mat pp(3, 1, CV_32FC1);
        pp.at<float>(0, 0) = undistortedp[i].x() * FOCAL_LENGTH + col / 2;
        pp.at<float>(1, 0) = undistortedp[i].y() * FOCAL_LENGTH + row / 2;
        pp.at<float>(2, 0) = 1.0;
        //cout << trackerData[0].K << endl;
        //printf("%lf %lf\n", p.at<float>(1, 0), p.at<float>(0, 0));
        //printf("%lf %lf\n", pp.at<float>(1, 0), pp.at<float>(0, 0));
        if (pp.at<float>(1, 0) + 300 >= 0 && pp.at<float>(1, 0) + 300 < row + 600 && pp.at<float>(0, 0) + 300 >= 0 && pp.at<float>(0, 0) + 300 < col + 600)
        {
            undistortedImg.at<uchar>(pp.at<float>(1, 0) + 300, pp.at<float>(0, 0) + 300) = cur_img.at<uchar>(distortedp[i].y(), distortedp[i].x());
        }
        else
        {
            //ROS_ERROR("(%f %f) -> (%f %f)", distortedp[i].y, distortedp[i].x, pp.at<float>(1, 0), pp.at<float>(0, 0));
        }
    }
    // turn the following code on if you need
    // cv::imshow(name, undistortedImg);
    // cv::waitKey(0);
}
// 将像素座标系下的座标，转换为归一化相机座标系下的座标 即un_pts为归一化相机座标系下的座标。 
vector<cv::Point2f> FeatureTracker::undistortedPts(vector<cv::Point2f> &pts, camodocal::CameraPtr cam)
{
    vector<cv::Point2f> un_pts;
    for (unsigned int i = 0; i < pts.size(); i++)
    {
        Eigen::Vector2d a(pts[i].x, pts[i].y);
        Eigen::Vector3d b;
        cam->liftProjective(a, b);//将二维坐标归一化到相机三维坐标系
        un_pts.push_back(cv::Point2f(b.x() / b.z(), b.y() / b.z()));//变成归一化的相机坐标
    }
    return un_pts;
}

vector<cv::Point2f> FeatureTracker::ptsVelocity(vector<int> &ids, vector<cv::Point2f> &pts, //计算像素的运动速度，ids是当前帧的特征点索引，pts是当前特征点
                                            map<int, cv::Point2f> &cur_id_pts, map<int, cv::Point2f> &prev_id_pts)
{   //
    vector<cv::Point2f> pts_velocity;//函数的输出向量，按照ids编号从小到大输出速度
    cur_id_pts.clear();//清空当前(id，坐标)对
    for (unsigned int i = 0; i < ids.size(); i++)//跟新当前(id，坐标)
    {
        cur_id_pts.insert(make_pair(ids[i], pts[i]));
    }

    // caculate points velocity
    if (!prev_id_pts.empty())//如果前一帧的(id，坐标)对不为空
    {
        double dt = cur_time - prev_time;//计算当前帧和上一帧的时间差
        
        for (unsigned int i = 0; i < pts.size(); i++)//遍历当前帧的所有去畸变像素点
        {
            std::map<int, cv::Point2f>::iterator it;
            it = prev_id_pts.find(ids[i]);//通过当前帧的特征点id查找前一帧是否有这个特征点，
            if (it != prev_id_pts.end())//it不等于结尾就是查找到了
            {
                double v_x = (pts[i].x - it->second.x) / dt;//x轴速度
                double v_y = (pts[i].y - it->second.y) / dt;//y轴速度
                pts_velocity.push_back(cv::Point2f(v_x, v_y));//将速度向量添加到数组
            }
            else//否则就是上一帧没有这个特征点
                pts_velocity.push_back(cv::Point2f(0, 0));//初始化速度为0

        }
    }
    else//否则前一帧的(id，坐标)对为空，那就将所有速度都初始化为0
    {
        for (unsigned int i = 0; i < cur_pts.size(); i++)
        {
            pts_velocity.push_back(cv::Point2f(0, 0));
        }
    }
    return pts_velocity;
}

void FeatureTracker::drawTrack(const cv::Mat &imLeft, const cv::Mat &imRight, 
                               vector<int> &curLeftIds,
                               vector<cv::Point2f> &curLeftPts, 
                               vector<cv::Point2f> &curRightPts,
                               map<int, cv::Point2f> &prevLeftPtsMap)
{
    //int rows = imLeft.rows;
    int cols = imLeft.cols;//获取列数
    if (!imRight.empty() && stereo_cam)//如果右面图像不为空并且为双目相机
        cv::hconcat(imLeft, imRight, imTrack);//将imLeft和imRight水平链接，输出到imTrack
    else
        imTrack = imLeft.clone();
    cv::cvtColor(imTrack, imTrack, CV_GRAY2RGB);//将灰度图变成RGB图像

    for (size_t j = 0; j < curLeftPts.size(); j++)//遍历左目的所有特征点
    {
        double len = std::min(1.0, 1.0 * track_cnt[j] / 20);//根据跟踪次数设置len最大不超过1
        cv::circle(imTrack, curLeftPts[j], 2, cv::Scalar(255 * (1 - len), 0, 255 * len), 2);//imTrack上在特征点位置画圆，根据跟踪次数从蓝变红
    }
    if (!imRight.empty() && stereo_cam)//如果右面图像不为空并且为双目相机
    {
        for (size_t i = 0; i < curRightPts.size(); i++)//遍历右目
        {
            cv::Point2f rightPt = curRightPts[i];//获取右目特征点坐标
            rightPt.x += cols;//x轴加上一个图像宽度
            cv::circle(imTrack, rightPt, 2, cv::Scalar(0, 255, 0), 2);//imTrack上画绿色圆
            //cv::Point2f leftPt = curLeftPtsTrackRight[i];
            //cv::line(imTrack, leftPt, rightPt, cv::Scalar(0, 255, 0), 1, 8, 0);
        }
    }
    
    map<int, cv::Point2f>::iterator mapIt;//
    for (size_t i = 0; i < curLeftIds.size(); i++)//遍历当前左目id
    {
        int id = curLeftIds[i];//获取id
        mapIt = prevLeftPtsMap.find(id);//在前一帧的(id,坐标)对寻找相同id
        if(mapIt != prevLeftPtsMap.end())//如果找到了
        {
            cv::arrowedLine(imTrack, curLeftPts[i], mapIt->second, cv::Scalar(0, 255, 0), 1, 8, 0, 0.2);//在imTrack上画一个从当前特征指向前一帧中特征位置的箭头
        }
    }

    //draw prediction
    /*
    for(size_t i = 0; i < predict_pts_debug.size(); i++)
    {
        cv::circle(imTrack, predict_pts_debug[i], 2, cv::Scalar(0, 170, 255), 2);
    }
    */
    //printf("predict pts size %d \n", (int)predict_pts_debug.size());

    //cv::Mat imCur2Compress;
    //cv::resize(imCur2, imCur2Compress, cv::Size(cols, rows / 2));
}


void FeatureTracker::setPrediction(map<int, Eigen::Vector3d> &predictPts)
{
    hasPrediction = true;
    predict_pts.clear();
    predict_pts_debug.clear();
    map<int, Eigen::Vector3d>::iterator itPredict;
    for (size_t i = 0; i < ids.size(); i++)
    {
        //printf("prevLeftId size %d prevLeftPts size %d\n",(int)prevLeftIds.size(), (int)prevLeftPts.size());
        int id = ids[i];
        itPredict = predictPts.find(id);
        if (itPredict != predictPts.end())
        {
            Eigen::Vector2d tmp_uv;
            m_camera[0]->spaceToPlane(itPredict->second, tmp_uv);
            predict_pts.push_back(cv::Point2f(tmp_uv.x(), tmp_uv.y()));
            predict_pts_debug.push_back(cv::Point2f(tmp_uv.x(), tmp_uv.y()));
        }
        else
            predict_pts.push_back(prev_pts[i]);
    }
}


void FeatureTracker::removeOutliers(set<int> &removePtsIds)
{
    std::set<int>::iterator itSet;
    vector<uchar> status;
    for (size_t i = 0; i < ids.size(); i++)
    {
        itSet = removePtsIds.find(ids[i]);
        if(itSet != removePtsIds.end())
            status.push_back(0);
        else
            status.push_back(1);
    }

    reduceVector(prev_pts, status);
    reduceVector(ids, status);
    reduceVector(track_cnt, status);
}


cv::Mat FeatureTracker::getTrackImage()
{
    return imTrack;
}