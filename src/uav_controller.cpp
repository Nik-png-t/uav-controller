#include "uav_controller.hpp"

PID::PID(){};
PID::PID(double k_p, double k_i, double k_d, double controlLimit) : k_p(k_p), k_i(k_i), k_d(k_d), controlLimit(controlLimit){
        double error = 0;
        double desiredPosition = 0;
        double error_past = 0;
        double integral = 0;

    }
void PID::setDesiredPosition(double desiredPosition_){
        this->desiredPosition = desiredPosition_;
    }
double PID::pid(double currentPosition, double dt){
        this->error = this->desiredPosition - currentPosition;
        this->integral += this->error * dt;
        double u = this->k_p * this->error + this->k_i * this->integral + this->k_d * ((this->error - this->error_past) / dt);
        this->error_past = this->error;
        return saturation(u);
    }
double PID::saturation(double inputVal){
        if (inputVal > this->controlLimit){
            inputVal = this->controlLimit;
        }
        if (inputVal < -this->controlLimit){
            inputVal = -this->controlLimit;
        }
        return inputVal;
}
        


UavController::UavController(const ros::NodeHandle &n, const std::string &uavName, double x_start, double y_start, double z_start)
{
	this->n = n;
	this->uavName = uavName;
	this->x_start = x_start;
	this->y_start = y_start;
	this->z_start = z_start;
	rosNodeInit();
	setPointTypeInit();
	this->pidX = PID(2, 0, 2, 1000); // 1 0 4
	this->pidY = PID(2, 0, 2, 1000); 
	this->pidZ = PID(1.6, 0.3, 0.5, 1000); 
	this->pidW = PID(1, 0.001, 0.001, 1000);
	this->pidroll = PID(0, 75, 0.16, 1000); // 1.7, 60, 0.1
	this->pidpitch = PID(0, 75, 0.16, 1000);  
}

void	UavController::arm(const bool cmd)
{
		setModeName.request.custom_mode = "OFFBOARD";
	mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = cmd;
	if	(currentState.mode != "OFFBOARD" ){
        if( setModeClient.call(setModeName) &&
            setModeName.response.mode_sent){
            ROS_INFO("Offboard enabled");
        }
	}
	if(!currentState.armed){
        if(arming_client.call(arm_cmd) &&
            arm_cmd.response.success){
            ROS_INFO("Vehicle armed");
        }
	}
    

}

void	UavController::rosNodeInit()
{
	// здесь должна быть инициализация объектов издателя и подписчика для получения информации из необходимых топиков
	// пример инициализации подписки на топик желаемого положения ЛА
	needPositionSub = n.subscribe<geometry_msgs::PoseStamped>(uavName +"vehicle/desPose", 10, &UavController::desiredPositionCallback, this);
	stateSub = n.subscribe<mavros_msgs::State>(uavName + "mavros/state", 10, &UavController::uavStateCallback, this);
	localPositionSub = n.subscribe<geometry_msgs::PoseStamped>(uavName + "/mavros/local_position/pose", 10, &UavController::bodyPositionCallback, this);
	setPointPub = n.advertise<mavros_msgs::PositionTarget>(uavName + "/mavros/setpoint_raw/local", 10, this);
	setModeClient = n.serviceClient<mavros_msgs::SetMode>(uavName + "mavros/set_mode");
	arming_client = n.serviceClient<mavros_msgs::CommandBool>(uavName + "mavros/cmd/arming");
}

void  UavController::uavStateCallback(const mavros_msgs::State::ConstPtr& msg)
{
	currentState = *msg;
}

void    UavController::bodyPositionCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
	currentPoseLocal = *msg;
	currentPoseLocal.pose.position.x += x_start;
	currentPoseLocal.pose.position.y += y_start;
	currentPoseLocal.pose.position.z += z_start;
}

void    UavController::desiredPositionCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
	desirePoseLocal = *msg;
}



void	UavController::calculateAndSendSetpoint(double dt)
{
	q = currentPoseLocal.pose.orientation;
	// roll (x-axis rotation)
    double sinr_cosp = 2 * (q.w * q.x + q.y * q.z);
    double cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y);
    double roll = std::atan2(sinr_cosp, cosr_cosp);

    // pitch (y-axis rotation)
    double sinp = std::sqrt(1 + 2 * (q.w * q.y - q.x * q.z));
    double cosp = std::sqrt(1 - 2 * (q.w * q.y - q.x * q.z));
    double pitch = 2 * std::atan2(sinp, cosp) - M_PI / 2;

	// yaw (z-axis rotation)
	siny_cosp = 2 * (q.w * q.z + q.x * q.y);
    cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z);
    double yaw = atan2(siny_cosp, cosy_cosp);
	

	// desired yaw
    double yaw_desired = desirePoseLocal.pose.orientation.w;
	if (yaw_desired >= 180){
		yaw_desired = yaw_desired-360;
	}
	//cout << "yaw: " << yaw  << ", yaw desired: " << yaw_desired/180*M_PI << endl;

	// set position
	pidX.setDesiredPosition(desirePoseLocal.pose.position.x); 
	pidY.setDesiredPosition(desirePoseLocal.pose.position.y);
	pidZ.setDesiredPosition(desirePoseLocal.pose.position.z);
	pidW.setDesiredPosition(yaw_desired/180*M_PI);	
	// PID control angle
	double pitch_desired = pidX.pid(currentPoseLocal.pose.position.x, dt)/100;
	double roll_desired = pidY.pid(currentPoseLocal.pose.position.y, dt)/100;
	double velocityZ = pidZ.pid(currentPoseLocal.pose.position.z, dt);
	double velocityW = pidW.pid(yaw, dt);
	// set angle
	pidpitch.setDesiredPosition(pitch_desired);
	pidroll.setDesiredPosition(roll_desired);
	
	cout <<"Desired Angle: " <<  pitch_desired << " " << roll_desired << endl;
	cout <<"Current Angle: " << pitch*cos(yaw) + roll*sin(yaw) << " " << -roll*cos(yaw) + pitch*sin(yaw) << endl;
	// PID control velocity
	double velocityX = pidpitch.pid(pitch*cos(yaw) + roll*sin(yaw), dt);
	
	double velocityY = pidroll.pid(-roll*cos(yaw) + pitch*sin(yaw), dt);
	cout << "Velocity: " << velocityX <<  " " << velocityY << endl;
	// set
	setPoint.velocity.x = velocityX;
	setPoint.velocity.y = velocityY;
	setPoint.velocity.z = velocityZ;
	setPoint.yaw_rate = velocityW;
	setPoint.header.stamp = ros::Time::now(); 
	// publish
	setPointPub.publish(setPoint);
}

void 	UavController::setPointTypeInit()
{
	// задаем тип используемого нами сообщения для желаемых параметров управления аппаратом
	// приведенная ниже конфигурация соответствует управлению линейной скоростью ЛА
	// и угловой скоростью аппарата в канале рыскания(yaw)
	unsigned int setpointTypeMask = mavros_msgs::PositionTarget::IGNORE_PX  +
									mavros_msgs::PositionTarget::IGNORE_PY  +
									mavros_msgs::PositionTarget::IGNORE_PZ  +
									mavros_msgs::PositionTarget::IGNORE_AFX +
									mavros_msgs::PositionTarget::IGNORE_AFY +
									mavros_msgs::PositionTarget::IGNORE_AFZ +
									mavros_msgs::PositionTarget::IGNORE_YAW;
	// при помощи конфигурации вышеприведенным образом переменной setpointTypeMask
	// можно настроить управление аппаратом посредством передачи(положения аппарата и углового положения в канале рыскания, )

	// конфигурация системы координат в соответствии с которой задаются параметры управления ЛА
	// при setpointCoordinateFrame = 1 управление происходит в неподвижной СК (локальная неподвижная СК инициализируемая при работе навигационной системы)
	// при импользовании ГНСС или optical flow является стартовой, при использовании других НС начало координат соответствует таковому у выбранной
	//  навигационной системы(например оси выходят из центра реперного маркера).
	// setpointCoordinateFrame = 8 соответствует управлению аппаратом в связных нормальных осях (подвижная СК центр которой находится в центре масс ЛА)
	// в действительности без какой либо настройки, совпадает с системой координат инерциальной навигационной системы.
	unsigned int setpointCoordinateFrame = 1;

	// присваевам наши параметры задающего воздействия полям класса нашего сообщения
	setPoint.type_mask = setpointTypeMask;
	setPoint.coordinate_frame = setpointCoordinateFrame;
}