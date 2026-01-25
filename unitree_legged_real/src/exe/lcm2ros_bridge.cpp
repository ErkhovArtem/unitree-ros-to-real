/************************************************************************
Copyright (c) 2018-2019, Unitree Robotics.Co.Ltd. All rights reserved.
Use of this source code is governed by the MPL-2.0 license, see LICENSE.
************************************************************************/

#include <ros/ros.h>
#include <pthread.h>
#include <string>
#include <boost/bind.hpp>
#include <boost/thread/mutex.hpp>
#include <unitree_legged_msgs/HighState.h>
#include <unitree_legged_msgs/HighCmd.h>
#include "convert.h"

// This node is intended for Unitree SDK 3_2 only.
// The build system must define SDK3_2 and provide UNITREE_LEGGED_SDK headers/libs.
using namespace UNITREE_LEGGED_SDK;
using namespace boost::placeholders;

// Глобальные переменные для хранения последней команды
boost::mutex cmd_mutex;
ros::Time last_cmd_time;
unitree_legged_msgs::HighCmd last_cmd;
bool cmd_received = false;

void* update_loop(void* param)
{
    LCM* data = (LCM*)param;
    while (ros::ok()) {
        data->Recv();
        usleep(2000);
    }
    return nullptr;
}

void highCmdCallback(const unitree_legged_msgs::HighCmd::ConstPtr& msg)
{
    boost::mutex::scoped_lock lock(cmd_mutex);
    last_cmd = *msg;
    last_cmd_time = ros::Time::now();
    cmd_received = true;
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
        cmd_topic, 10, highCmdCallback);

    HighState recv_lcm = {0};
    unitree_legged_msgs::HighState recv_ros;

    // Инициализация безопасной команды (mode=1, все скорости 0)
    HighCmd safe_cmd = {0};
    safe_cmd.mode = 1;  // режим стояния
    safe_cmd.forwardSpeed = 0.0f;
    safe_cmd.sideSpeed = 0.0f;
    safe_cmd.rotateSpeed = 0.0f;
    safe_cmd.bodyHeight = 0.0f;
    safe_cmd.footRaiseHeight = 0.0f;
    safe_cmd.yaw = 0.0f;
    safe_cmd.pitch = 0.0f;
    safe_cmd.roll = 0.0f;

    // Инициализация времени последней команды
    last_cmd_time = ros::Time::now();

    roslcm.SubscribeState();

    pthread_t tid;
    pthread_create(&tid, NULL, update_loop, &roslcm);

    HighCmd send_cmd = safe_cmd;
    const double timeout_seconds = 1.0;

    while (ros::ok()) {
        roslcm.Get(recv_lcm);
        recv_ros = ToRos(recv_lcm);
        state_pub.publish(recv_ros);

        ros::Time current_time = ros::Time::now();
        bool use_safe_cmd = false;

        {
            boost::mutex::scoped_lock lock(cmd_mutex);
            double time_since_last_cmd = (current_time - last_cmd_time).toSec();
            
            if (cmd_received && time_since_last_cmd < timeout_seconds) {
                // Используем последнюю полученную команду
                send_cmd = ToLcm(last_cmd, send_cmd);
            } else {
                // Прошло более 1 секунды - используем безопасную команду
                use_safe_cmd = true;
            }
        }

        if (use_safe_cmd) {
            send_cmd = safe_cmd;
        }

        // Отправляем команду на каждой итерации (500 Гц)
        roslcm.Send(send_cmd);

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

