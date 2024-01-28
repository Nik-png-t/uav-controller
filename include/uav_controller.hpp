#ifndef uavController_HPP
#define uavController_HPP

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/PositionTarget.h>
#include <iostream>
using namespace std;
// Обьявим класс для контроллера БЛА
// этот класс включает методы для управления аппаратом 
// 
struct PID{
	PID();
	PID(double k_p, double k_i, double k_d, double controlLimit);
	void setDesiredPosition(double desiredPosition_);
	double pid(double currentPosition, double dt);
	double saturation(double inputVal);
	private:
        double error;
        double desiredPosition;
        double error_past;
        double integral;
        double k_p, k_i, k_d, controlLimit;
};
class UavController
{
	public:
		ros::NodeHandle		n;

		UavController(const ros::NodeHandle &n, const std::string &uavName, double x_start=0, double y_start=0, double z_start=0);

		/**
		 * @brief Метод переводит аппарат в состояние arm/disarm
		 * Состояние arm - аппарат готов к движению при получении комманд
		 * управления начинает движение
		 * 
		 * Состояние disarm - аппарат не готов к движению при поступлении
		 * комманд управления не начинает движение
		 * 
		 * @param cmd - смена состояния
		 * True - перевод аппарата в состояние arm
		 * 
		 * False - перевод аппарата в состояние disarm
		 */
		void							arm(const bool cmd);
		/**
		 * @brief метод производит рассчет желаемых управляющих воздействий
		 *  и пересылает сообщение типа mavros_msgs::PositionTarget
		 * в топик <имя_ла>/setpoint_raw/local (как правило mavros/setpoint_raw/local)
		 */
		void    						calculateAndSendSetpoint(double dt);
	private:
		double                          x_start, y_start, z_start, siny_cosp, cosy_cosp;
		geometry_msgs::Quaternion 		q;
		PID 							pidX;
		PID 							pidY;
		PID 							pidZ;
		PID 							pidroll;
		PID 							pidpitch;
		PID 							pidW;
		std::string 					uavName;
		geometry_msgs::PoseStamped		currentPoseLocal;
		mavros_msgs::PositionTarget		setPoint; // объект сообщения для задающего воздействия
		mavros_msgs::State				currentState; // объект сообщения о состоянии аппарата
		geometry_msgs::PoseStamped		desirePoseLocal; // объект сообщения о положении и ориентации
		ros::Publisher					setPointPub;
		ros::Subscriber					localPositionSub;
		ros::Subscriber					stateSub;
		ros::ServiceClient 				arming_client;
		ros::Subscriber					needPositionSub;
		ros::ServiceClient				setModeClient;
		mavros_msgs::SetMode 			setModeName;
		void							rosNodeInit();
		void 							bodyPositionCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
		void 							setPointTypeInit();				
		void							uavStateCallback(const mavros_msgs::State::ConstPtr	&msg);
		void    						desiredPositionCallback(const geometry_msgs::PoseStamped::ConstPtr& desPose);



};

#endif