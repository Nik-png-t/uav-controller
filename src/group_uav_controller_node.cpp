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
	UavController *a  = new UavController(n, "uav0/", 0, 0, 0);
    UavController *a2 = new UavController(n, "uav1/", 1, 0, 0);
    UavController *a3 = new UavController(n, "uav2/", 2, 0, 0);
    UavController *a4 = new UavController(n, "uav3/", 3, 0, 0);
    UavController *a5 = new UavController(n, "uav4/", 4, 0, 0);
    // preflight setup
	for(int i = 0; ros::ok() && i > 0; --i){
        (*a).calculateAndSendSetpoint(dt);
        (*a2).calculateAndSendSetpoint(dt);
        (*a3).calculateAndSendSetpoint(dt);
        (*a4).calculateAndSendSetpoint(dt);
        (*a5).calculateAndSendSetpoint(dt);
        ros::spinOnce();
        rate.sleep();
	}
	ros::Time last_request = ros::Time::now();
	while(ros::ok())
	{
		if((ros::Time::now() - last_request > ros::Duration(5.0))){
            (*a).arm(true);
            (*a2).arm(true);
            (*a3).arm(true);
            (*a4).arm(true);
            (*a5).arm(true);
            last_request = ros::Time::now();
        }

		// В этом цикле нужно делать шаг работы вашей системы управления
		// 
		(*a).calculateAndSendSetpoint(stack_time);
        (*a2).calculateAndSendSetpoint(stack_time);
        (*a3).calculateAndSendSetpoint(stack_time);
        (*a4).calculateAndSendSetpoint(stack_time);
        (*a5).calculateAndSendSetpoint(stack_time);
        
		dt += stack_time;
		ros::spinOnce();
        rate.sleep();
	}

}