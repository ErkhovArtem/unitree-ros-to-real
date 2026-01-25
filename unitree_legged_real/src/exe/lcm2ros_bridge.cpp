/************************************************************************
Copyright (c) 2018-2019, Unitree Robotics.Co.Ltd. All rights reserved.
Use of this source code is governed by the MPL-2.0 license, see LICENSE.
************************************************************************/

#include <ros/ros.h>
#include <pthread.h>
#include <string>
#include <boost/bind.hpp>
#include <unitree_legged_msgs/HighState.h>
#include <unitree_legged_msgs/HighCmd.h>
#include "convert.h"

// This node is intended for Unitree SDK 3_2 only.
// The build system must define SDK3_2 and provide UNITREE_LEGGED_SDK headers/libs.
using namespace UNITREE_LEGGED_SDK;
using namespace boost::placeholders;

void* update_loop(void* param)
{
    LCM* data = (LCM*)param;
    while (ros::ok()) {
        data->Recv();
        usleep(2000);
    }
    return nullptr;
}

void highCmdCallback(const unitree_legged_msgs::HighCmd::ConstPtr& msg, LCM* roslcm)
{
    HighCmd send_lcm = {0};
    send_lcm = ToLcm(*msg, send_lcm);
    roslcm->Send(send_lcm);
}

int mainHelper(LCM& roslcm)
{
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    std::string topic;
    pnh.param<std::string>("topic", topic, std::string("high_state"));

    std::string cmd_topic;
    pnh.param<std::string>("cmd_topic", cmd_topic, std::string("high_cmd"));

    int rate_hz;
    pnh.param<int>("rate", rate_hz, 500);
    if (rate_hz <= 0) rate_hz = 500;
    ros::Rate loop_rate(rate_hz);

    bool wait_for_enter;
    pnh.param<bool>("wait_for_enter", wait_for_enter, false);
    if (wait_for_enter) {
        std::cout << "Publishing robot HighState to ROS topic '" << topic << "'." << std::endl
                  << "Subscribing to HighCmd on topic '" << cmd_topic << "'." << std::endl
                  << "Press Enter to continue..." << std::endl;
        std::cin.ignore();
    }

    ros::Publisher state_pub = nh.advertise<unitree_legged_msgs::HighState>(topic, 10);
    ros::Subscriber cmd_sub = nh.subscribe<unitree_legged_msgs::HighCmd>(
        cmd_topic, 10, boost::bind(highCmdCallback, _1, &roslcm));

    HighState recv_lcm = {0};
    unitree_legged_msgs::HighState recv_ros;

    roslcm.SubscribeState();

    pthread_t tid;
    pthread_create(&tid, NULL, update_loop, &roslcm);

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

    LCM roslcm(HIGHLEVEL);
    return mainHelper(roslcm);
}

