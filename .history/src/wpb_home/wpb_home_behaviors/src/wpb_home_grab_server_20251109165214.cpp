/*********************************************************************
* Software License Agreement (BSD License)
* 
*  Copyright (c) 2017-2020, Waterplus http://www.6-robot.com
*  All rights reserved.
* 
*  Redistribution and use in source and binary forms, with or without
*  modification, are permitted provided that the following conditions
*  are met:
* 
*   * Redistributions of source code must retain the above copyright
*     notice, this list of conditions and the following disclaimer.
*   * Redistributions in binary form must reproduce the above
*     copyright notice, this list of conditions and the following
*     disclaimer in the documentation and/or other materials provided
*     with the distribution.
*   * Neither the name of the WaterPlus nor the names of its
*     contributors may be used to endorse or promote products derived
*     from this software without specific prior written permission.
* 
*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
*  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
*  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
*  FOOTPRINTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
*  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
*  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
*  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
*  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
*  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
*  POSSIBILITY OF SUCH DAMAGE.
*********************************************************************/
/*!******************************************************************
 @author     ZhangWanjie
 ********************************************************************/

#include <ros/ros.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/point_types.h>
#include <boost/foreach.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/surface/convex_hull.h>
#include <pcl/segmentation/extract_polygonal_prism_data.h>
#include <pcl/visualization/cloud_viewer.h>
#include <pcl/segmentation/extract_clusters.h>
#include <image_geometry/pinhole_camera_model.h>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/highgui/highgui.hpp>
#include "opencv2/imgproc/imgproc.hpp"
#include <sensor_msgs/Image.h>
#include <pcl_ros/transforms.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_conversions/pcl_conversions.h>
#include <geometry_msgs/PointStamped.h>
#include <tf/transform_listener.h>
#include <visualization_msgs/Marker.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/String.h>
#include <sound_play/SoundRequest.h>
#include <geometry_msgs/Pose2D.h>
#include <opencv2/highgui/highgui_c.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <iostream>
#include <vector>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include <geometry_msgs/PoseStamped.h>
// 抓取参数调节（单位：米）
static float grab_y_offset = 0.0f;          //抓取前，对准物品，机器人的横向位移偏移量
static float grab_lift_offset = 0.0f;       //手臂抬起高度的补偿偏移量
static float grab_forward_offset = 0.0f;    //手臂抬起后，机器人向前抓取物品移动的位移偏移量
static float grab_gripper_value = 0.040;    //抓取物品时，手爪闭合后的手指间距
typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;
static MoveBaseClient* ac_nav = NULL;
static bool bNavFinished = false;
static bool bNavSuccess = false;
static float vel_max = 0.5;                     //移动限速

#define STEP_WAIT           0
#define STEP_FIND_PLANE     1
#define STEP_PLANE_DIST     2
#define STEP_FIND_OBJ       3
#define STEP_OBJ_DIST       4
#define STEP_HAND_UP        5
#define STEP_FORWARD        6
#define STEP_GRAB           7
#define STEP_OBJ_UP         8
#define STEP_BACKWARD       9
#define STEP_PAUSE          10  // 抓取后停顿3秒
#define STEP_NAV_TO_TARGET  11  // 导航到目标位置
#define STEP_DROP           12
#define STEP_BACK_AFTER_DROP 13 // 放下后后退0.1米
#define STEP_NAV_TO_ORIGIN  14  // 返回原点(0,0,0)
#define STEP_DONE           15  // 任务完成，准备重新开始
static int nStep = STEP_WAIT;

// 原点附近判定阈值（单位：米）
#define ORIGIN_THRESHOLD 0.5

static std::string pc_topic;
static ros::Publisher pc_pub;
static ros::Publisher marker_pub;
static ros::Publisher vel_pub;
static ros::Publisher mani_ctrl_pub;
static sensor_msgs::JointState mani_ctrl_msg;
static ros::Publisher result_pub;
static tf::TransformListener *tf_listener; 
// 目标放置位置（交替使用）
static float fTargetPosX1 = -3.1;    // 第一个目标位置X坐标
static float fTargetPosX2 = -3.2;    // 第二个目标位置X坐标（与第一个差0.1米）
static float fCurrentTargetX;        // 当前使用的目标X坐标
static float fTargetPosY = 3.0;      // 目标位置Y坐标
static float fTargetOrientation = 1.57; // 目标朝向
// 原点位置
static float fOriginX = 0.0;
static float fOriginY = 0.0;
static float fOriginOrientation = 0.0;
// 计数用于交替放置位置
static int place_count = 0;

// 记录是否是第一次执行完放下动作
static bool bFirstDropCompleted = false;


void DrawBox(float inMinX, float inMaxX, float inMinY, float inMaxY, float inMinZ, float inMaxZ, float inR, float inG, float inB);
void DrawText(std::string inText, float inScale, float inX, float inY, float inZ, float inR, float inG, float inB);
void DrawPath(float inX, float inY, float inZ);
void RemoveBoxes();
void VelCmd(float inVx , float inVy, float inTz);

// 检查是否在原点附近
bool isNearOrigin()
{
    if(!tf_listener) return false;

    tf::StampedTransform transform;
    try
    {
        // 获取机器人在地图坐标系下的位置
        tf_listener->lookupTransform("/map", "/base_footprint", ros::Time(0), transform);
        float x = transform.getOrigin().x();
        float y = transform.getOrigin().y();
        
        // 计算与原点的距离
        float dist = sqrt(pow(x - fOriginX, 2) + pow(y - fOriginY, 2));
        ROS_DEBUG("当前位置与原点距离: %.2f米", dist);
        return (dist < ORIGIN_THRESHOLD);
    }
    catch (tf::TransformException &ex)
    {
        ROS_WARN("获取坐标变换失败: %s", ex.what());
        return false;
    }
}

static visualization_msgs::Marker line_box;
static visualization_msgs::Marker line_follow;
static visualization_msgs::Marker text_marker;

typedef pcl::PointCloud<pcl::PointXYZRGB> PointCloud;
ros::Publisher segmented_plane;
ros::Publisher segmented_objects;
ros::Publisher masking;
ros::Publisher color;
static std_msgs::String result_msg;

static ros::Publisher ctrl_pub;
static std_msgs::String ctrl_msg;
static geometry_msgs::Pose2D pose_diff;

static float fObjGrabX = 0;
static float fObjGrabY = 0;
static float fObjGrabZ = 0;
static float fMoveTargetX = 0;
static float fMoveTargetY = 0;
static bool nPlaneDistMode = 1;
cv::Mat rgb_image;

typedef struct stBoxMarker
{
    float xMax;
    float xMin;
    float yMax;
    float yMin;
    float zMax;
    float zMin;
}stBoxMarker;

static stBoxMarker boxMarker;
static stBoxMarker boxPlane;
static stBoxMarker obj_to_track;

static int nTimeDelayCounter = 0;
static int nFrameCount = 0;
static float fLastPlaneHeight = 0.5;
static float fPlaneHeight = 0;
static int nPlaneHeightCounter = 0;

static float fPlaneDist = 0;
static float fTargetPlaneDist = 0.6;    //与桌子之间的目标距离
static float fTargetGrabX = 0.8;        //抓取时目标物品的x坐标
static float fTargetGrabY = 0.0;        //抓取时目标物品的y坐标

static std::vector<stBoxMarker> vObj;        
static stBoxMarker boxLastObject;
static int nObjDetectCounter = 0;
static int nTimeOut = 0;

void ProcCloudCB(const sensor_msgs::PointCloud2 &input)
{
    // 如果第一次放下完成且不在原点附近，则不处理点云
    if(bFirstDropCompleted && !isNearOrigin())
    {
        result_msg.data = "等待返回原点...";
        result_pub.publish(result_msg);
        return;
    }

    if(nStep == STEP_WAIT)
        return;

    // 转换点云到base_footprint坐标系
    sensor_msgs::PointCloud2 pc_footprint;
    tf_listener->waitForTransform("/base_footprint", input.header.frame_id, input.header.stamp, ros::Duration(5.0));
    pcl_ros::transformPointCloud("/base_footprint", input, pc_footprint, *tf_listener);

    // 处理点云
    pcl::PointCloud<pcl::PointXYZRGB> cloud_src;
    pcl::fromROSMsg(pc_footprint , cloud_src);
    pcl::PointCloud<pcl::PointXYZRGB> new_point_cloud;
    int nSize = cloud_src.points.size();
    for(int i=0;i<nSize;i++)
    {
        pcl::PointXYZRGB p = cloud_src.points[i];
        if(
            p.x < 1.2 &&
            p.y > -1.0 &&
            p.y < 1.0  &&
            p.z > 0.6 &&
            p.z < 1.5 
        )
        {
            new_point_cloud.push_back(p);
        }
    }
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_source_ptr = new_point_cloud.makeShared(); 
    
    /* 点云数据处理 */
    if( nStep == STEP_FIND_PLANE || nStep == STEP_FIND_OBJ)
    {
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr plane(new pcl::PointCloud<pcl::PointXYZRGB>);
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr convexHull(new pcl::PointCloud<pcl::PointXYZRGB>);

        pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
        pcl::SACSegmentation<pcl::PointXYZRGB> segmentation;
        segmentation.setInputCloud(cloud_source_ptr);
        segmentation.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
        segmentation.setMethodType(pcl::SAC_RANSAC);
        segmentation.setDistanceThreshold(0.005);
        segmentation.setOptimizeCoefficients(true);
        Eigen::Vector3f axis = Eigen::Vector3f(0.0,0.0,1.0);
        segmentation.setAxis(axis);
        segmentation.setEpsAngle(  10.0f * (M_PI/180.0f) );
        pcl::PointIndices::Ptr planeIndices(new pcl::PointIndices);
        segmentation.segment(*planeIndices, *coefficients);
        pcl::ExtractIndices<pcl::PointXYZRGB> extract;

        RemoveBoxes();
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_f (new pcl::PointCloud<pcl::PointXYZRGB>);
        int i = 0, nr_points = (int) cloud_source_ptr->points.size ();
        while (cloud_source_ptr->points.size () > 0.03 * nr_points)
        {
            segmentation.setInputCloud (cloud_source_ptr);
            segmentation.segment (*planeIndices, *coefficients);
            if (planeIndices->indices.size () == 0)
            {
                ROS_WARN("Could not estimate a planar model for the given dataset.");
                break;
            }

            extract.setInputCloud (cloud_source_ptr);
            extract.setIndices (planeIndices);
            extract.setNegative (false);
            extract.filter (*plane);
            float plane_height = 0;
            for(int k=0; k<plane->width * plane->height ;k ++ )
            {
                plane_height += plane->points[k].z;
            }
            plane_height /= plane->width * plane->height;
            fPlaneHeight = plane_height;
           
            bool bFirstPoint = true;
            for (int j = 0; j < plane->points.size(); j++) 
            {
                pcl::PointXYZRGB p = plane->points[j];
                if(bFirstPoint == true)
                {
                    boxPlane.xMax = boxPlane.xMin = p.x;
                    boxPlane.yMax = boxPlane.yMin = p.y;
                    boxPlane.zMax = boxPlane.zMin = p.z;
                    bFirstPoint = false;
                }

                if(p.x < boxPlane.xMin) { boxPlane.xMin = p.x;}
                if(p.x > boxPlane.xMax) { boxPlane.xMax = p.x;}
                if(p.y < boxPlane.yMin) { boxPlane.yMin = p.y;}
                if(p.y > boxPlane.yMax) { boxPlane.yMax = p.y;}
                if(p.z < boxPlane.zMin) { boxPlane.zMin = p.z;}
                if(p.z > boxPlane.zMax) { boxPlane.zMax = p.z;}
            } 
            DrawBox(boxPlane.xMin, boxPlane.xMax, boxPlane.yMin, boxPlane.yMax, boxPlane.zMin, boxPlane.zMax, 1, 0, 1);
            
            if(plane_height > 0.5 && plane_height < 0.85) 
            break;

            extract.setNegative (true);
            extract.filter (*cloud_f);
            cloud_source_ptr.swap (cloud_f);
            i++;
        }

        if (planeIndices->indices.size() == 0)
        {
            std::cout << "Could not find a plane in the scene." << std::endl;
            nTimeOut ++;
            if(nTimeOut > 10)
                nStep = STEP_DONE;
        }
        else
        {
            extract.setInputCloud(cloud_source_ptr);
            extract.setIndices(planeIndices);
            extract.filter(*plane);

            pcl::ConvexHull<pcl::PointXYZRGB> hull;
            hull.setInputCloud(plane);
            hull.setDimension(2);
            hull.reconstruct(*convexHull);

            if (hull.getDimension() == 2)
            {
                segmented_plane.publish(plane);
                if(nStep == STEP_FIND_OBJ )
                {
                    pcl::PointCloud<pcl::PointXYZRGB>::Ptr objects(new pcl::PointCloud<pcl::PointXYZRGB>);
                    pcl::ExtractPolygonalPrismData<pcl::PointXYZRGB> prism;
                    prism.setInputCloud(cloud_source_ptr);
                    prism.setInputPlanarHull(convexHull);
                    prism.setHeightLimits(-0.30, -0.05);
                    pcl::PointIndices::Ptr objectIndices(new pcl::PointIndices);

                    prism.segment(*objectIndices);
                    extract.setIndices(objectIndices);
                    extract.filter(*objects);
                    segmented_objects.publish(objects);

                    pcl::search::KdTree<pcl::PointXYZRGB>::Ptr tree (new pcl::search::KdTree<pcl::PointXYZRGB>);
                    pcl::EuclideanClusterExtraction<pcl::PointXYZRGB> ec;
                    std::vector<pcl::PointIndices> cluster_indices;
                    ec.setClusterTolerance (0.02);
                    ec.setMinClusterSize (500);
                    ec.setMaxClusterSize (10000000);
                    ec.setSearchMethod (tree);
                    ec.setInputCloud (objects);
                    ec.extract (cluster_indices);

                    pcl::ExtractIndices<pcl::PointXYZRGB> extract_object_indices;
                    std::vector<pcl::PointCloud<pcl::PointXYZRGB> > objectf;
                    cv::Mat element;

                    vObj.clear();
                    int nObjCnt = 0;
                    for(int i = 0; i<cluster_indices.size(); ++i)
                    {
                        pcl::PointCloud<pcl::PointXYZRGB>::Ptr object_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
                        extract_object_indices.setInputCloud(objects);
                        extract_object_indices.setIndices(boost::make_shared<const pcl::PointIndices>(cluster_indices[i]));
                        extract_object_indices.filter(*object_cloud);
                        objectf.push_back(*object_cloud);

                        bool bFirstPoint = true;
                        for (int j = 0; j < object_cloud->points.size(); j++) 
                        {
                            pcl::PointXYZRGB p = object_cloud->points[j];
                            if(bFirstPoint == true)
                            {
                                boxMarker.xMax = boxMarker.xMin = p.x;
                                boxMarker.yMax = boxMarker.yMin = p.y;
                                boxMarker.zMax = boxMarker.zMin = p.z;
                                bFirstPoint = false;
                            }

                            if(p.x < boxMarker.xMin) { boxMarker.xMin = p.x;}
                            if(p.x > boxMarker.xMax) { boxMarker.xMax = p.x;}
                            if(p.y < boxMarker.yMin) { boxMarker.yMin = p.y;}
                            if(p.y > boxMarker.yMax) { boxMarker.yMax = p.y;}
                            if(p.z < boxMarker.zMin) { boxMarker.zMin = p.z;}
                            if(p.z > boxMarker.zMax) { boxMarker.zMax = p.z;}

                        }
                        if(boxMarker.xMin < 1.5 && boxMarker.yMin > -0.5 && boxMarker.yMax < 0.5)
                        {
                            DrawBox(boxMarker.xMin, boxMarker.xMax, boxMarker.yMin, boxMarker.yMax, boxMarker.zMin, boxMarker.zMax, 0, 1, 0);

                            std::ostringstream stringStream;
                            stringStream << "obj_" << nObjCnt;
                            std::string obj_id = stringStream.str();
                            DrawText(obj_id,0.08, boxMarker.xMax,(boxMarker.yMin+boxMarker.yMax)/2,boxMarker.zMax + 0.04, 1,0,1);
                            nObjCnt++;
                            vObj.push_back(boxMarker);
                        } 
                    }
                    if(nObjCnt > 0)
                    {
                        if(nObjDetectCounter == 0)
                        {
                            int nNumObj = vObj.size();
                            if(nNumObj > 0)
                            {
                                float fMidY = (vObj[0].yMin + vObj[0].yMax)/2;
                                boxLastObject = vObj[0];
                                for(int i=0;i<nNumObj;i++)
                                {
                                    float fTmpMidY = (vObj[i].yMin + vObj[i].yMax)/2;
                                    if(fabs(fTmpMidY) < fabs(fMidY))
                                    {
                                        boxLastObject = vObj[i];
                                    }
                                }
                                nObjDetectCounter ++;
                            }
                        }
                        else
                        {
                            float fMidY = (boxLastObject.yMin + boxLastObject.yMax)/2;
                            int nNearIndex = 0;
                            float fNearDiff = fabs((vObj[0].yMin + vObj[0].yMax)/2 - fMidY);
                            int nNumObj = vObj.size();
                            if(nNumObj > 0)
                            {
                                for(int i=0;i<nNumObj;i++)
                                {
                                    float fTmpMidY = (vObj[i].yMin + vObj[i].yMax)/2;
                                    float fTmpDiff = fabs(fTmpMidY - fMidY);
                                    if( fabs(fTmpDiff) <= fNearDiff )
                                    {
                                        boxLastObject = vObj[i];
                                        fNearDiff = fabs(fTmpDiff);
                                        if(nStep == STEP_FIND_OBJ)
                                        {
                                            nObjDetectCounter ++;
                                        }
                                    }
                                }
                            }
                        }
                    }
                    else
                    {
                        nObjDetectCounter = 0;
                        nTimeOut ++;
                        if(nTimeOut > 10)
                            nStep = STEP_DONE;
                    }
                }
                else
                {
                    segmented_plane.publish(plane);
                }
            }
            else std::cout << "The chosen hull is not planar." << std::endl;
        }
    }

    /* 有限状态机处理 */
    if(nStep == STEP_FIND_PLANE)
    {
        // 检查是否允许执行（第一次放下后必须在原点附近）
        if(bFirstDropCompleted && !isNearOrigin())
        {
            result_msg.data = "不在原点附近，暂停抓取";
            result_pub.publish(result_msg);
            return;
        }

        mani_ctrl_msg.position[0] = 0;
        mani_ctrl_msg.position[1] = 0.16;
        mani_ctrl_pub.publish(mani_ctrl_msg);
        VelCmd(0,0,0);
        ctrl_msg.data = "pose_diff reset";
        ctrl_pub.publish(ctrl_msg);
        if(fabs(fPlaneHeight - fLastPlaneHeight) < 0.05)
        {
            nPlaneHeightCounter ++;
        }
        else
        {
            nPlaneHeightCounter = 0;
        }
        fLastPlaneHeight = fPlaneHeight;
        if(nPlaneHeightCounter > 10)
        {
            nPlaneHeightCounter = 0;
            nTimeDelayCounter = 0;
            nStep = STEP_PLANE_DIST;
            fMoveTargetX = boxPlane.xMin - 0.7;
            fMoveTargetY = 0;
        }
        result_msg.data = "find plane";
        result_pub.publish(result_msg);
    }

    if(nStep == STEP_PLANE_DIST && nPlaneDistMode == 1)
    {
        // 检查是否允许执行
        if(bFirstDropCompleted && !isNearOrigin())
        {
            result_msg.data = "不在原点附近，暂停抓取";
            result_pub.publish(result_msg);
            VelCmd(0,0,0);
            return;
        }

        float fMinDist = 100;
        for (int i = 0; i < cloud_source_ptr->points.size(); i++) 
        {
            pcl::PointXYZRGB p = cloud_source_ptr->points[i];
            if(
                p.y > -0.2 && p.y < 0.2 && 
                p.z > fPlaneHeight-0.05 && p.z < fPlaneHeight+0.05 && 
                p.x < fMinDist)
            {
                fMinDist = p.x;
            }
        }
        fPlaneDist = fMinDist;
        float diff = fPlaneDist - fTargetPlaneDist;
        if(fabs(diff) < 0.02)
        {
            nObjDetectCounter = 0;
            nStep = STEP_FIND_OBJ;
            VelCmd(0,0,0);
        } 
        else
        {
            if(diff > 0)
            {
                VelCmd(0.1,0,0);
            }
            else
            {
                VelCmd(-0.1,0,0);
            }
        }

        result_msg.data = "plane dist";
        result_pub.publish(result_msg);
    }

    if(nStep == STEP_FIND_OBJ)
    {
        // 检查是否允许执行
        if(bFirstDropCompleted && !isNearOrigin())
        {
            result_msg.data = "不在原点附近，暂停抓取";
            result_pub.publish(result_msg);
            VelCmd(0,0,0);
            return;
        }

        VelCmd(0,0,0);
        ctrl_msg.data = "pose_diff reset";
        ctrl_pub.publish(ctrl_msg);
        if(nObjDetectCounter > 3)
        {
            nObjDetectCounter = 0;
            fObjGrabX = boxLastObject.xMin;
            fObjGrabY = (boxLastObject.yMin+boxLastObject.yMax)/2;
            fObjGrabZ = boxLastObject.zMax;

            if(fabs(fObjGrabX - fTargetPlaneDist) > 0.4 )
            {
                ROS_WARN("[OBJ_TO_GRAB] Object is hard to reach !!!");
                nStep = STEP_DONE;
            }
            else
            {
                fMoveTargetX = 0.0f;
                fMoveTargetY = fObjGrabY - fTargetGrabY + grab_y_offset;
                nStep = STEP_OBJ_DIST;
            }
        }

        result_msg.data = "find objects";
        result_pub.publish(result_msg);
    }
}

void PoseDiffCallback(const geometry_msgs::Pose2D::ConstPtr& msg)
{
    pose_diff.x = msg->x;
    pose_diff.y = msg->y;
    pose_diff.theta = msg->theta;
}

void DrawBox(float inMinX, float inMaxX, float inMinY, float inMaxY, float inMinZ, float inMaxZ, float inR, float inG, float inB)
{
    line_box.header.frame_id = "base_footprint";
    line_box.ns = "line_box";
    line_box.action = visualization_msgs::Marker::ADD;
    line_box.id = 0;
    line_box.type = visualization_msgs::Marker::LINE_LIST;
    line_box.scale.x = 0.005;
    line_box.color.r = inR;
    line_box.color.g = inG;
    line_box.color.b = inB;
    line_box.color.a = 1.0;

    geometry_msgs::Point p;
    p.z = inMinZ;
    p.x = inMinX; p.y = inMinY; line_box.points.push_back(p);
    p.x = inMinX; p.y = inMaxY; line_box.points.push_back(p);

    p.x = inMinX; p.y = inMaxY; line_box.points.push_back(p);
    p.x = inMaxX; p.y = inMaxY; line_box.points.push_back(p);

    p.x = inMaxX; p.y = inMaxY; line_box.points.push_back(p);
    p.x = inMaxX; p.y = inMinY; line_box.points.push_back(p);

    p.x = inMaxX; p.y = inMinY; line_box.points.push_back(p);
    p.x = inMinX; p.y = inMinY; line_box.points.push_back(p);

    p.z = inMaxZ;
    p.x = inMinX; p.y = inMinY; line_box.points.push_back(p);
    p.x = inMinX; p.y = inMaxY; line_box.points.push_back(p);

    p.x = inMinX; p.y = inMaxY; line_box.points.push_back(p);
    p.x = inMaxX; p.y = inMaxY; line_box.points.push_back(p);

    p.x = inMaxX; p.y = inMaxY; line_box.points.push_back(p);
    p.x = inMaxX; p.y = inMinY; line_box.points.push_back(p);

    p.x = inMaxX; p.y = inMinY; line_box.points.push_back(p);
    p.x = inMinX; p.y = inMinY; line_box.points.push_back(p);

    p.x = inMinX; p.y = inMinY; p.z = inMinZ; line_box.points.push_back(p);
    p.x = inMinX; p.y = inMinY; p.z = inMaxZ; line_box.points.push_back(p);

    p.x = inMinX; p.y = inMaxY; p.z = inMinZ; line_box.points.push_back(p);
    p.x = inMinX; p.y = inMaxY; p.z = inMaxZ; line_box.points.push_back(p);

    p.x = inMaxX; p.y = inMaxY; p.z = inMinZ; line_box.points.push_back(p);
    p.x = inMaxX; p.y = inMaxY; p.z = inMaxZ; line_box.points.push_back(p);

    p.x = inMaxX; p.y = inMinY; p.z = inMinZ; line_box.points.push_back(p);
    p.x = inMaxX; p.y = inMinY; p.z = inMaxZ; line_box.points.push_back(p);
    marker_pub.publish(line_box);
}

static int nTextNum = 2;
void DrawText(std::string inText, float inScale, float inX, float inY, float inZ, float inR, float inG, float inB)
{
    text_marker.header.frame_id = "base_footprint";
    text_marker.ns = "line_obj";
    text_marker.action = visualization_msgs::Marker::ADD;
    text_marker.id = nTextNum;
    nTextNum ++;
    text_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    text_marker.scale.z = inScale;
    text_marker.color.r = inR;
    text_marker.color.g = inG;
    text_marker.color.b = inB;
    text_marker.color.a = 1.0;

    text_marker.pose.position.x = inX;
    text_marker.pose.position.y = inY;
    text_marker.pose.position.z = inZ;
    
    text_marker.pose.orientation=tf::createQuaternionMsgFromYaw(1.0);

    text_marker.text = inText;

    marker_pub.publish(text_marker);
}

void RemoveBoxes()
{
    line_box.action = 3;
    line_box.points.clear();
    marker_pub.publish(line_box);
    line_follow.action = 3;
    line_follow.points.clear();
    marker_pub.publish(line_follow);
    text_marker.action = 3;
    marker_pub.publish(text_marker);
}

float VelFixed(float inVel,float inMax)
{
    float retVel = inVel;
    if(retVel > inMax)
        retVel = inMax;
    if(retVel < -inMax)
        retVel = -inMax;
    return retVel;
}

void VelCmd(float inVx , float inVy, float inTz)
{
    geometry_msgs::Twist vel_cmd;
    vel_cmd.linear.x = VelFixed(inVx , vel_max);
    vel_cmd.linear.y = VelFixed(inVy , vel_max);
    vel_cmd.angular.z = VelFixed(inTz , vel_max);
    vel_pub.publish(vel_cmd);
}

void BehaviorCB(const std_msgs::String::ConstPtr &msg)
{
    int nFindIndex = 0;
    nFindIndex = msg->data.find("grab start");
    if( nFindIndex >= 0 )
    {
        // 只有在原点附近才能开始抓取（第一次执行除外）
        if(!bFirstDropCompleted || isNearOrigin())
        {
            nTimeOut = 0;
            VelCmd(0,0,0);
            nStep = STEP_FIND_PLANE;
            ROS_WARN("[grab_start] 开始抓取流程");
        }
        else
        {
            ROS_WARN("[grab_start] 不在原点附近，无法开始抓取");
            result_msg.data = "不在原点附近，无法开始抓取";
            result_pub.publish(result_msg);
        }
    }

    nFindIndex = msg->data.find("grab stop");
    if( nFindIndex >= 0 )
    {
        ROS_WARN("[grab_stop] 停止抓取流程");
        nTimeOut = 0;
        nStep = STEP_WAIT;
        geometry_msgs::Twist vel_cmd;
        vel_cmd.linear.x = 0;
        vel_cmd.linear.y = 0;
        vel_cmd.linear.z = 0;
        vel_cmd.angular.x = 0;
        vel_cmd.angular.y = 0;
        vel_cmd.angular.z = 0;
        vel_pub.publish(vel_cmd);
    }

}

void NavDoneCallback(const actionlib::SimpleClientGoalState& state, const move_base_msgs::MoveBaseResultConstPtr& result)
{
   
    if(state == actionlib::SimpleClientGoalState::SUCCEEDED)
    {
        bNavSuccess = true;
        ROS_WARN("导航到目标位置成功");
    }
    else
    {
        bNavSuccess = false;
        ROS_WARN("导航到目标位置失败");
    } 
    bNavFinished = true;
}

int main(int argc, char **argv)
{
    setlocale(LC_ALL,"");
    ros::init(argc, argv, "wpb_home_grab_server");
    ROS_INFO("wpb_home_grab_server");
    
    // 初始化导航action客户端
    ac_nav = new MoveBaseClient("move_base", true);
    ROS_INFO("Waiting for move_base action server...");
    ac_nav->waitForServer();
    ROS_INFO("Connected to move_base action server");
    
    tf_listener = new tf::TransformListener(); 
    ros::NodeHandle nh_param("~");
    nh_param.param<std::string>("topic", pc_topic, "/kinect2/sd/points");
    bool start_flag = false;
    nh_param.param<bool>("start", start_flag, false);
    if(start_flag == true && (!bFirstDropCompleted || isNearOrigin()))
    {
        nStep = STEP_FIND_PLANE;
    }

    // 初始化第一个目标位置
    fCurrentTargetX = fTargetPosX1;

    ros::NodeHandle nh;
    ros::Subscriber pc_sub = nh.subscribe(pc_topic, 10 , ProcCloudCB);

    pc_pub = nh.advertise<sensor_msgs::PointCloud2>("obj_pointcloud",1);
    marker_pub = nh.advertise<visualization_msgs::Marker>("obj_marker", 10);

    segmented_objects = nh.advertise<PointCloud> ("segmented_objects",1);
    segmented_plane = nh.advertise<PointCloud> ("segmented_plane",1);
    vel_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 30);
    mani_ctrl_pub = nh.advertise<sensor_msgs::JointState>("/wpb_home/mani_ctrl", 30);
    result_pub = nh.advertise<std_msgs::String>("/wpb_home/grab_result", 30);

    ros::Subscriber sub_sr = nh.subscribe("/wpb_home/behaviors", 30, BehaviorCB);
    ctrl_pub = nh.advertise<std_msgs::String>("/wpb_home/ctrl", 30);
    ros::Subscriber pose_diff_sub = nh.subscribe("/wpb_home/pose_diff", 1, PoseDiffCallback);

    mani_ctrl_msg.name.resize(2);
    mani_ctrl_msg.position.resize(2);
    mani_ctrl_msg.velocity.resize(2);
    mani_ctrl_msg.name[0] = "lift";
    mani_ctrl_msg.name[1] = "gripper";
    mani_ctrl_msg.position[0] = 0;
    mani_ctrl_msg.velocity[0] = 0.5;     //升降速度(单位:米/秒)
    mani_ctrl_msg.position[1] = 0.16;    //手爪初始张开宽度
    mani_ctrl_msg.velocity[1] = 5;       //手爪开合角速度(单位:度/秒)

    nh_param.getParam("grab/grab_y_offset", grab_y_offset);
    nh_param.getParam("grab/grab_lift_offset", grab_lift_offset);
    nh_param.getParam("grab/grab_forward_offset", grab_forward_offset);
    nh_param.getParam("grab/grab_gripper_value", grab_gripper_value);

    bool bActive = false;
    nh_param.param<bool>("start", bActive, false);
    if(bActive == true && (!bFirstDropCompleted || isNearOrigin()))
    {
        VelCmd(0,0,0);
        nStep = STEP_FIND_PLANE;
    }

    ros::Rate r(30);
    while(nh.ok())
    {
        // 状态机处理前先检查是否允许执行（第一次放下后必须在原点附近）
        if(bFirstDropCompleted && !isNearOrigin() && 
           (nStep == STEP_FIND_PLANE || nStep == STEP_PLANE_DIST || 
            nStep == STEP_FIND_OBJ || nStep == STEP_OBJ_DIST))
        {
            result_msg.data = "不在原点附近，暂停任务";
            result_pub.publish(result_msg);
            VelCmd(0,0,0);
            ros::spinOnce();
            r.sleep();
            continue;
        }

        if(nStep == STEP_PLANE_DIST && nPlaneDistMode == 2)
        {
            float vx,vy;
            vx = (fMoveTargetX - pose_diff.x)/2;
            vy = (fMoveTargetY - pose_diff.y)/2;

            VelCmd(vx,vy,0);

            if(fabs(vx) < 0.01 && fabs(vy) < 0.01)
            {
                VelCmd(0,0,0);
                ctrl_msg.data = "pose_diff reset";
                ctrl_pub.publish(ctrl_msg);
                nStep = STEP_FIND_OBJ;
            }

            result_msg.data = "plane dist";
            result_pub.publish(result_msg);
        }
    
        if(nStep == STEP_OBJ_DIST)
        {
            float vx,vy;
            vx = (fMoveTargetX - pose_diff.x)/2;
            vy = (fMoveTargetY - pose_diff.y)/2;

            VelCmd(vx,vy,0);

            if(fabs(vx) < 0.01 && fabs(vy) < 0.01)
            {
                VelCmd(0,0,0);
                ctrl_msg.data = "pose_diff reset";
                ctrl_pub.publish(ctrl_msg);
                nStep = STEP_HAND_UP;
            }

            result_msg.data = "object x";
            result_pub.publish(result_msg);
        }

        if(nStep == STEP_HAND_UP)
        {
            if(nTimeDelayCounter == 0)
            {
                mani_ctrl_msg.position[0] = fPlaneHeight + grab_lift_offset;
                mani_ctrl_msg.position[1] = 0.16;
                mani_ctrl_pub.publish(mani_ctrl_msg);
                ROS_WARN("[MANI_CTRL] lift= %.2f  gripper= %.2f " ,mani_ctrl_msg.position[0], mani_ctrl_msg.position[1]);
                result_msg.data = "hand up";
                result_pub.publish(result_msg);
            }
            nTimeDelayCounter ++;
            VelCmd(0,0,0);
            mani_ctrl_pub.publish(mani_ctrl_msg);
            if(nTimeDelayCounter > 20*30)
            {
                fMoveTargetX = fObjGrabX -0.55 + grab_forward_offset;
                fMoveTargetY = 0;
                ROS_WARN("[STEP_FORWARD] x = %.2f y= %.2f " ,fMoveTargetX, fMoveTargetY);
                nTimeDelayCounter = 0;
                nStep = STEP_FORWARD;
            }
        }
    
        if(nStep == STEP_FORWARD)
        {
            float vx,vy;
            vx = (fMoveTargetX - pose_diff.x)/2;
            vy = (fMoveTargetY - pose_diff.y)/2;

            VelCmd(vx,vy,0);

            if(fabs(vx) < 0.01 && fabs(vy) < 0.01)
            {
                VelCmd(0,0,0);
                ctrl_msg.data = "pose_diff reset";
                ctrl_pub.publish(ctrl_msg);
                nStep = STEP_GRAB;
            }

            result_msg.data = "forward";
            result_pub.publish(result_msg);
        }

        if(nStep == STEP_GRAB)
        {
            if(nTimeDelayCounter == 0)
            {
                result_msg.data = "grab";
                result_pub.publish(result_msg);
            }
            mani_ctrl_msg.position[1] = grab_gripper_value;
            mani_ctrl_pub.publish(mani_ctrl_msg);

            nTimeDelayCounter++;
            VelCmd(0,0,0);
            if(nTimeDelayCounter > 8*30)
            {
                nTimeDelayCounter = 0;
                nStep = STEP_OBJ_UP;
            }
        }

        if(nStep == STEP_OBJ_UP)
        {
            if(nTimeDelayCounter == 0)
            {
                mani_ctrl_msg.position[0] += 0.03;
                mani_ctrl_pub.publish(mani_ctrl_msg);
                result_msg.data = "object up";
                result_pub.publish(result_msg);
            }
            nTimeDelayCounter++;
            VelCmd(0,0,0);
            mani_ctrl_pub.publish(mani_ctrl_msg);
            if(nTimeDelayCounter > 3*30)
            {
                fMoveTargetX = -(fTargetGrabX-0.4);
                fMoveTargetY = 0;

                nTimeDelayCounter = 0;
                nStep = STEP_BACKWARD;
            }
        }

        if(nStep == STEP_BACKWARD)
        {
            float vx,vy;
            vx = (fMoveTargetX - pose_diff.x)/2;
            vy = (fMoveTargetY - pose_diff.y)/2;

            VelCmd(vx,vy,0);

            if(fabs(vx) < 0.01 && fabs(vy) < 0.01)
            {
                VelCmd(0,0,0);
                ctrl_msg.data = "pose_diff reset";
                ctrl_pub.publish(ctrl_msg);
                nTimeDelayCounter = 0;
                ROS_WARN("[STEP_PAUSE] 开始停顿3秒");
                nStep = STEP_PAUSE;
            }

            result_msg.data = "backward";
            result_pub.publish(result_msg);
        }

        if(nStep == STEP_PAUSE)
        {
            VelCmd(0,0,0);  // 保持静止
            nTimeDelayCounter++;
            if(nTimeDelayCounter > 3*30)  // 3秒=90次循环（30Hz）
            {
                nTimeDelayCounter = 0;
                ROS_WARN("[STEP_NAV_TO_TARGET] 开始导航到目标位置");
                nStep = STEP_NAV_TO_TARGET;
            }
        }

        if(nStep == STEP_NAV_TO_TARGET)
        {
            if(nTimeDelayCounter == 0)
            {
                // 设置导航目标
                move_base_msgs::MoveBaseGoal goal;
                
                // 设置目标坐标系（通常是地图坐标系）
                goal.target_pose.header.frame_id = "map";
                goal.target_pose.header.stamp = ros::Time::now();
                
                // 设置目标位置（使用当前交替的X坐标）
                goal.target_pose.pose.position.x = fCurrentTargetX;
                goal.target_pose.pose.position.y = fTargetPosY;
                goal.target_pose.pose.position.z = 0.0;
                
                // 设置目标朝向
                goal.target_pose.pose.orientation = 
                    tf::createQuaternionMsgFromYaw(fTargetOrientation);
                
                // 发送导航目标
                ac_nav->sendGoal(goal, 
                               boost::bind(&NavDoneCallback, _1, _2),
                               MoveBaseClient::SimpleActiveCallback(),
                               MoveBaseClient::SimpleFeedbackCallback());
                
                bNavFinished = false;
                bNavSuccess = false;
                
                ROS_WARN("[NAV_TO_TARGET] 发送导航目标: (%.2f, %.2f)", 
                         fCurrentTargetX, fTargetPosY);
                result_msg.data = "navigating to target";
                result_pub.publish(result_msg);
            }
            
            nTimeDelayCounter++;
            
            // 检查导航是否完成
            if(bNavFinished)
            {
                if(bNavSuccess)
                {
                    ROS_WARN("[NAV_TO_TARGET] 导航成功，准备放下物体");
                    nTimeDelayCounter = 0;
                    nStep = STEP_DROP;
                }
                else
                {
                    ROS_WARN("[NAV_TO_TARGET] 导航失败，重试...");
                    nTimeDelayCounter = 0;
                    nStep = STEP_NAV_TO_TARGET;
                }
            }
            
            // 超时处理（60秒超时）
            if(nTimeDelayCounter > 60*30)
            {
                ROS_WARN("[NAV_TO_TARGET] 导航超时，取消任务");
                ac_nav->cancelGoal();
                nTimeDelayCounter = 0;
                nStep = STEP_DROP;
            }
        }

        if(nStep == STEP_DROP)
        {
            if(nTimeDelayCounter == 0)
            {
                // 第一步：先下降之前上升的0.03米
                mani_ctrl_msg.position[0] -= 0.03;  // 下降0.03米
                mani_ctrl_pub.publish(mani_ctrl_msg);
                result_msg.data = "dropping: lowering";
                result_pub.publish(result_msg);
                ROS_WARN("[STEP_DROP] 下降到原始高度");
            }
            else if(nTimeDelayCounter > 5*30)  // 5秒后打开手爪
            {
                mani_ctrl_msg.position[1] = 0.16;  // 打开手爪
                mani_ctrl_pub.publish(mani_ctrl_msg);
                result_msg.data = "dropping: opening gripper";
                result_pub.publish(result_msg);
                ROS_WARN("[STEP_DROP] 打开手爪放下物体");
            }
            
            nTimeDelayCounter++;
            VelCmd(0,0,0);
            mani_ctrl_pub.publish(mani_ctrl_msg);
            
            // 10秒后完成放下动作
            if(nTimeDelayCounter > 10*30)
            {
                // 标记第一次放下完成
                bFirstDropCompleted = true;
                
                // 交替目标位置
                place_count++;
                if(place_count % 2 == 0)
                    fCurrentTargetX = fTargetPosX1;
                else
                    fCurrentTargetX = fTargetPosX2;
                    
                nTimeDelayCounter = 0;
                nStep = STEP_BACK_AFTER_DROP;
            }
        }

        if(nStep == STEP_BACK_AFTER_DROP)
        {
            // 后退0.1米
            fMoveTargetX = -0.1;
            fMoveTargetY = 0;
            
            float vx, vy;
            vx = (fMoveTargetX - pose_diff.x)/2;
            vy = (fMoveTargetY - pose_diff.y)/2;
            
            VelCmd(vx, vy, 0);
            
            if(fabs(vx) < 0.01 && fabs(vy) < 0.01)
            {
                VelCmd(0, 0, 0);
                ctrl_msg.data = "pose_diff reset";
                ctrl_pub.publish(ctrl_msg);
                nTimeDelayCounter = 0;
                nStep = STEP_NAV_TO_ORIGIN;
                ROS_WARN("[STEP_BACK_AFTER_DROP] 放下后后退完成，准备返回原点");
            }
            
            result_msg.data = "back after drop";
            result_pub.publish(result_msg);
        }

        if(nStep == STEP_NAV_TO_ORIGIN)
        {
            if(nTimeDelayCounter == 0)
            {
                // 设置返回原点的导航目标
                move_base_msgs::MoveBaseGoal goal;
                goal.target_pose.header.frame_id = "map";
                goal.target_pose.header.stamp = ros::Time::now();
                goal.target_pose.pose.position.x = fOriginX;
                goal.target_pose.pose.position.y = fOriginY;
                goal.target_pose.pose.position.z = 0.0;
                goal.target_pose.pose.orientation = tf::createQuaternionMsgFromYaw(fOriginOrientation);
                
                ac_nav->sendGoal(goal, boost::bind(&NavDoneCallback, _1, _2));
                bNavFinished = false;
                bNavSuccess = false;
                ROS_WARN("[STEP_NAV_TO_ORIGIN] 开始返回原点");
                result_msg.data = "navigating to origin";
                result_pub.publish(result_msg);
            }
            
            nTimeDelayCounter++;
            
            if(bNavFinished)
            {
                if(bNavSuccess)
                {
                    ROS_WARN("[STEP_NAV_TO_ORIGIN] 返回原点成功");
                    result_msg.data = "returned to origin";
                    result_pub.publish(result_msg);
                }
                else
                {
                    ROS_WARN("[STEP_NAV_TO_ORIGIN] 返回原点失败");
                    result_msg.data = "failed to return to origin";
                    result_pub.publish(result_msg);
                }
                nTimeDelayCounter = 0;
                nStep = STEP_DONE;
            }
            
            // 超时处理（60秒）
            if(nTimeDelayCounter > 60*30)
            {
                ROS_WARN("[STEP_NAV_TO_ORIGIN] 返回原点超时");
                ac_nav->cancelGoal();
                nTimeDelayCounter = 0;
                nStep = STEP_DONE;
            }
        }

        if(nStep == STEP_DONE)
        {
            result_msg.data = "task done";
            result_pub.publish(result_msg);
            // 如果已经完成第一次放下且在原点附近，才允许重新开始
            if(bFirstDropCompleted)
            {
                if(isNearOrigin())
                {
                    ROS_WARN("[STEP_DONE] 在原点附近，等待下一次抓取指令");
                }
                else
                {
                    ROS_WARN("[STEP_DONE] 不在原点附近，等待返回原点");
                }
            }
            else
            {
                ROS_WARN("[STEP_DONE] 首次任务完成，等待下一次指令");
            }
            nStep = STEP_WAIT;
        }

        ros::spinOnce();
        r.sleep();
    }

    return 0;
}/home/songfei/catkin_turtlebot3/src/wpb_home/wpb_home_behaviors/src/wpb_home_grab_server.cpp