#!/bin/bash

source ~/Documents/Proyecto_Grado_/robot_ws/install/setup.bash

export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET


echo "========================"
echo "INICIANDO ROBOT"
echo "========================"




cd ~/Documents/Proyecto_Grado_/robot_ws

colcon build

source install/setup.bash

# -----------------------
# MICRO ROS AGENT
# -----------------------
echo "Iniciando micro ROS..."
# Detectar automáticamente el puerto real al que apunta el enlace simbólico
REAL_PORT=$(basename $(readlink /dev/esp32))
echo "ESP32 detectada en el puerto físico asociado a: /dev/$REAL_PORT"

docker rm -f micro_ros_agent 2>/dev/null

if [ $? -eq 0 ]; then

    echo "Contenedor anterior eliminado"

fi


# Lanzar Docker usando dinámicamente el puerto detectado
docker run -d \
--name micro_ros_agent \
--restart unless-stopped \
--privileged \
--net=host \
--device=/dev/esp32:/dev/esp32 \
microros/micro-ros-agent:jazzy \
serial --dev /dev/$REAL_PORT -b 115200


if [ $? -eq 0 ]; then
    echo "Micro-ROS-agent creado correctamente"
else
    echo "Error creando Micro-ROS-agent"
fi

#COMPOBACION MICRO ROS
while true
do

ODOM=$(ros2 topic list | grep /odom)
IMU=$(ros2 topic list | grep /imu)

if [ -n "$ODOM" ] && [ -n "$IMU" ]; then
    echo "MicroROS OK"
    break
fi

echo "Esperando ESP32..."
sleep 5

done



