#include "ros/ros.h"
#include "std_msgs/String.h"
#include "sensor_msgs/Image.h"

#include <sstream>

void cameraCallBack(const sensor_msgs::Image& img) {
    ROS_INFO("[%i]", img.width);
}

int main(int argc, char **argv)
{
	ROS_INFO("[%i]", "HELLO");
    ros::init(argc, argv, "core");

    ros::NodeHandle n;
    ros::Subscriber s;

    std::string camera_topic;
ROS_INFO("not Listening to");
    if (ros::param::get("camera_topic", camera_topic)) {
        s = n.subscribe(camera_topic, 1000, cameraCallBack);
        ROS_INFO("Listening to [%s]", camera_topic.c_str());
    } else 
         ROS_INFO("not Listening to [%s]", camera_topic.c_str());
    ros::spin();
    return 0;
}
