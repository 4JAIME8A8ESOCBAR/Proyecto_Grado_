/*
 Variables Velocidad angular (Filtradas)
rpmR_f
rpmL
# Velocidad Lineal Ruedas
vR
vL
# Velocidad Angular y Lineal Totoal
linear
angular_encoder


# Variables IMU - MPU6050

ax_f  , gx_f , roll
ay_f  , gy_f , pitch
az_f  , gz_f, yaw

# Filtrado
gx_offset
gy_offset
gz_offset


Filtro datos pequeños angular_imu 
//if (fabs(angular_imu) < 0.03) {angular_imu = 0.0;}
Linea 1083

====RESUMEN DE CÓDIGO====
Delcaración librerias
38
Declaraciónes de variables
328
Creación de operadores modulos
838
SETUP
911
MAIN CONTROL LOOP
1271
LOOP
1353


*/