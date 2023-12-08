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
	const std::string b = "uav";
	// Тут нужно создать экземпляр класса системы управления БЛА
	UavController UavController0(n, "uav0/");
    UavController UavController1(n, "uav1/");
    UavController UavController2(n, "uav2/");
    UavController UavController3(n, "uav3/");
    UavController UavController4(n, "uav4/");
    // preflight setup
	for(int i = 0; ros::ok() && i > 0; --i){
        UavController0.calculateAndSendSetpoint(dt);
        UavController1.calculateAndSendSetpoint(dt);
        UavController2.calculateAndSendSetpoint(dt);
        UavController3.calculateAndSendSetpoint(dt);
        UavController4.calculateAndSendSetpoint(dt);
        ros::spinOnce();
        rate.sleep();
	}
	ros::Time last_request = ros::Time::now();
	while(ros::ok())
	{
		if((ros::Time::now() - last_request > ros::Duration(5.0))){
            UavController0.arm(true);
            UavController1.arm(true);
            UavController2.arm(true);
            UavController3.arm(true);
            UavController4.arm(true);
            last_request = ros::Time::now();
        }

		// В этом цикле нужно делать шаг работы вашей системы управления
		// 
		UavController0.calculateAndSendSetpoint(stack_time);
        UavController1.calculateAndSendSetpoint(stack_time);
        UavController2.calculateAndSendSetpoint(stack_time);
        UavController3.calculateAndSendSetpoint(stack_time);
        UavController4.calculateAndSendSetpoint(stack_time);
		dt += stack_time;
		ros::spinOnce();
        rate.sleep();
	}

}