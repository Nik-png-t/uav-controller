#include 	<ros/ros.h>
#include 	<geometry_msgs/PoseStamped.h>
#include	<uav_controller.hpp>

int main(int argc, char **argv)
{
	ros::init(argc, argv, "uav_controller_node");
	ros::NodeHandle n;
	geometry_msgs::PoseStamped		desPose;
	ros::Rate 				rate(30);
	double dt = 0.01;
	double stack_time = 0.01;
	const std::string b = "UavController";
	// Тут нужно создать экземпляр класса системы управления БЛА
	UavController UavController(n, b);
	for(int i = 0; ros::ok() && i > 0; --i){
        UavController.calculateAndSendSetpoint(dt);
        ros::spinOnce();
        rate.sleep();
	}
	ros::Time last_request = ros::Time::now();
	UavController.arm(true);
	while(ros::ok())
	{
		if((ros::Time::now() - last_request > ros::Duration(5.0))){
            UavController.arm(true);
            last_request = ros::Time::now();
        }

		// В этом цикле нужно делать шаг работы вашей системы управления
		// 
		UavController.calculateAndSendSetpoint(stack_time);
		dt += stack_time;
		ros::spinOnce();
        rate.sleep();
	}

}