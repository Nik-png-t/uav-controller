#include "uav_controller.hpp"

UavController::UavController(const ros::NodeHandle &n, const std::string &uavName)
{
	this->n = n;
	this->uavName = uavName;
	rosNodeInit();
}

void	UavController::arm(const bool cmd)
{
	
}

void	UavController::rosNodeInit()
{
	// здесь должна быть инициализация объектов издателя и подписчика для получения информации из необходимых топиков
	// пример инициализации подписки на топик желаемого положения ЛА
	desPoseSub = n.subscribe<geometry_msgs::PoseStamped>("vehicle/des_pose", 1, &UavController::desiredPositionCallback, this);
}


void	UavController::uavStateCallback(const mavros_msgs::State::ConstPtr& msg)
{

}


void    UavController::desiredPositionCallback(const geometry_msgs::PoseStamped desPose)
{
	
}


void	UavController::calculateAndSendSetpoint()
{
	// здесь необходимо выполнить рассчет желаемой линейной скорости ЛА
	// можно пользоваться алгоритмами систем управления которые мы изучили ранее (например П ПД или ПИД регуляторами)
	setPoint.velocity.x = 0; // вместо заданного значения должен быть рассчет скорости
	setPoint.velocity.y = 0; // вместо заданного значения должен быть рассчет скорости
	// при публикации такой скорости аппарат будет лететь вдоль оси Z
	// стартовой СК(по направлению вверх) со скоростью 1 м/сек
	setPoint.velocity.z = 1; // вместо заданного значения должен быть рассчет скорости
	// здесь необходимо выполнить рассчет желаемой угловой скорости ЛА
	setPoint.yaw_rate = 0; // вместо заданного значения должен быть рассчет угловой скорости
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
									mavros_msgs::PositionTarget::IGNORE_PX  +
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