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
        


UavController::UavController(const ros::NodeHandle &n, const std::string &uavName)
{
	this->n = n;
	this->uavName = uavName;
	rosNodeInit();
	setPointTypeInit();
	this->pidX = PID(24, 1, 4, 1000);
	this->pidY = PID(24, 1, 4, 1000); //1209
	this->pidZ = PID(1.6, 0, 0, 1000);
	this->pidW = PID(2, 0, 0, 1000);
	this->pidroll = PID(3, 0, 0, 1000);
	this->pidpitch = PID(3, 0, 0, 1000);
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
	localPositionSub = n.subscribe<geometry_msgs::PoseStamped>(uavName + "mavros/local_position/pose", 10, &UavController::bodyPositionCallback, this);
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
	bodyPose = *msg;
}

void    UavController::desiredPositionCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
	currentPoseLocal = *msg;
}



void	UavController::calculateAndSendSetpoint(double dt)
{
	//set position
	pidX.setDesiredPosition(currentPoseLocal.pose.position.x); // currentPoseLocal.pose.position.y
	pidY.setDesiredPosition(currentPoseLocal.pose.position.y);
	pidZ.setDesiredPosition(currentPoseLocal.pose.position.z);
	pidW.setDesiredPosition(currentPoseLocal.pose.orientation.w);
	//
	// PID control
	double angleX = pidX.pid(bodyPose.pose.position.x, dt)/100;
	double angleY = pidY.pid(bodyPose.pose.position.y, dt)/100;
	double velocityZ = pidZ.pid(bodyPose.pose.position.z, dt);
	double velocityW = pidW.pid(bodyPose.pose.orientation.w, dt);
	//
	//set angle
	//angleX* std::cos(currentPoseLocal.pose.orientation.w) + angleY* std::sin(currentPoseLocal.pose.orientation.w)
	pidpitch.setDesiredPosition(angleX* std::cos(currentPoseLocal.pose.orientation.w) + angleY* std::sin(currentPoseLocal.pose.orientation.w));
	pidroll.setDesiredPosition(angleY* std::cos(currentPoseLocal.pose.orientation.w) + angleX* std::sin(currentPoseLocal.pose.orientation.w));
	//
	// PID control
	double velocityX = pidpitch.pid(-bodyPose.pose.orientation.y, dt);
	double velocityY = pidroll.pid(bodyPose.pose.orientation.x, dt);
	//
	// set
	setPoint.velocity.x = velocityX;
	setPoint.velocity.y = velocityY;
	setPoint.velocity.z = velocityZ;
	setPoint.yaw_rate = velocityW;
	//
	setPoint.header.stamp = ros::Time::now(); 
	// здесь необходимо выполнить рассчет желаемой линейной скорости ЛА
	// можно пользоваться алгоритмами систем управления которые мы изучили ранее (например П ПД или ПИД регуляторами)
	// вместо заданного значения должен быть рассчет скорости // вместо заданного значения должен быть рассчет скорости
	// при публикации такой скорости аппарат б10удет лететь вдоль оси Z
	// стартовой СК(по направлению вверх) со скоростью 1 м/сек // вместо заданного значения должен быть рассчет скорости
	// здесь необходимо выполнить рассчет желаемой угловой скорости ЛА
	 // вместо заданного значения должен быть рассчет угловой скорости
	// отправка 
	setPointPub.publish(setPoint);
}

void 	UavController::setPointTypeInit()
{
	// задаем тип используемого нами сообщения для желаемых параметров управления аппаратом
	// приведенная ниже конфигурация соответствует управлению линейной скоростью ЛА
	// и угловой скоростью аппарата в канале рыскания(yaw)
	unsigned int setpointTypeMask =	mavros_msgs::PositionTarget::IGNORE_PX  +
									mavros_msgs::PositionTarget::IGNORE_PY  +
									mavros_msgs::PositionTarget::IGNORE_PZ  +
									mavros_msgs::PositionTarget::IGNORE_AFX +
									mavros_msgs::PositionTarget::IGNORE_AFY +
									mavros_msgs::PositionTarget::IGNORE_AFZ +
									mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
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