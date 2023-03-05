#include 	<ros/ros.h>
#include 	<geometry_msgs/PoseStamped.h>
#include	<uav_controller.hpp>

int main(int argc, char **argv)
{
	ros::init(argc, argv, "uav_controller_node");
	ros::NodeHandle n;
	geometry_msgs::PoseStamped		desPose;
	ros::Rate 				rate(30);

	// Тут нужно создать экземпляр класса системы управления БЛА
	while(ros::ok())
	{
		// В этом цикле нужно делать шаг работы вашей системы управления
		// 
	}

}