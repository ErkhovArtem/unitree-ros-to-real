/************************************************************************
Copyright (c) 2018-2019, Unitree Robotics.Co.Ltd. All rights reserved.
Use of this source code is governed by the MPL-2.0 license, see LICENSE.
************************************************************************/

#include <ros/ros.h>
#include <pthread.h>
#include <string>
#include <unitree_legged_msgs/HighState.h>
#include "convert.h"

// This node is intended for Unitree SDK 3_2 only.
// The build system must define SDK3_2 and provide UNITREE_LEGGED_SDK headers/libs.
using namespace UNITREE_LEGGED_SDK;

template <typename TLCM>
void* update_loop(void* param)
{
    TLCM* data = (TLCM*)param;
    while (ros::ok()) {
        data->Recv();
        usleep(2000);
    }
    return nullptr;
}

int mainHelper(UNITREE_LEGGED_SDK::LCM& roslcm)
{
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    std::string topic;
    pnh.param<std::string>("topic", topic, std::string("high_cmd"));

    int rate_hz;
    pnh.param<int>("rate", rate_hz, 500);
    if (rate_hz <= 0) rate_hz = 500;
    ros::Rate loop_rate(rate_hz);

    bool wait_for_enter;
    pnh.param<bool>("wait_for_enter", wait_for_enter, false);
    if (wait_for_enter) {
        std::cout << "Publishing robot HighState to ROS topic '" << topic << "'." << std::endl
                  << "Press Enter to continue..." << std::endl;
        std::cin.ignore();
    }

    ros::Publisher state_pub = nh.advertise<unitree_legged_msgs::HighState>(topic, 10);

    UNITREE_LEGGED_SDK::HighState recv_lcm = {0};
    unitree_legged_msgs::HighState recv_ros;

    roslcm.SubscribeState();

    pthread_t tid;
    pthread_create(&tid, NULL, update_loop<UNITREE_LEGGED_SDK::LCM>, &roslcm);

    while (ros::ok()) {
        roslcm.Get(recv_lcm);
        recv_ros = ToRos(recv_lcm);
        state_pub.publish(recv_ros);

        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;
}

int main(int argc, char* argv[])
{
    ros::init(argc, argv, "high_state_publisher");

    // Note: in this repo other examples just construct LCM(HIGHLEVEL) and don't use Control.
    UNITREE_LEGGED_SDK::LCM roslcm(UNITREE_LEGGED_SDK::HIGHLEVEL);
    return mainHelper(roslcm);
}

