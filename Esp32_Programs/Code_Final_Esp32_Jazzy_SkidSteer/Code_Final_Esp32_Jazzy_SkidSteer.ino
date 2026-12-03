// ======================================================
// STAGE 5.2 FINAL STABLE + AUTO RECONNECT
// micro-ROS + TF + ODOM + IMU + DHT22
// STABLE FOR RVIZ2 + SLAM + NAV2
// ======================================================

#include <micro_ros_arduino.h>

#include <Wire.h>
#include <DHT.h>

#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/transform_stamped.h>

#include <nav_msgs/msg/odometry.h>

#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/temperature.h>
#include <sensor_msgs/msg/relative_humidity.h>

#include <tf2_msgs/msg/tf_message.h>

#include <builtin_interfaces/msg/time.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <rmw_microros/rmw_microros.h>
#include <rosidl_runtime_c/string_functions.h>  //TIEMPO

// /joint_states en micro-ROS
#include <sensor_msgs/msg/joint_state.h>
#include <rosidl_runtime_c/string_functions.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>

#include <math.h>


// ======================================================
// MACROS
// ======================================================

#define RCCHECK(fn) \
  { \
    rcl_ret_t temp_rc = fn; \
    if ((temp_rc != RCL_RET_OK)) { \
      return false; \
    } \
  }

#define EXECUTE_EVERY_N_MS(MS, X) \
  do { \
    static volatile int64_t init = -1; \
    if (init == -1) { \
      init = uxr_millis(); \
    } \
    if (uxr_millis() - init > MS) { \
      X; \
      init = uxr_millis(); \
    } \
  } while (0)

// ======================================================
// CONNECTION STATES
// ======================================================

enum states {
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
};

states state;

// ======================================================
// DHT22
// ======================================================

#define DHTPIN 19
#define DHTTYPE DHT22

DHT dht(DHTPIN, DHTTYPE);

// ======================================================
// MPU6050
// ======================================================

#define MPU6050_ADDR 0x68

// ======================================================
// MOTORS
// ======================================================

#define PWMB 26
#define BIN1 27
#define BIN2 14

#define PWMA 32
#define AIN1 33
#define AIN2 25

#define STBY 13

// ======================================================
// ENCODERS
// ======================================================

#define ENC_R_A 34
#define ENC_R_B 35

// Cambiado de GPIO 39 y 36 a GPIO 16 y 17 (evita capacitores integrados y permite INPUT_PULLUP)
#define ENC_L_A 16
#define ENC_L_B 17

volatile long encR = 0;
volatile long encL = 0;
long prevR = 0;
long prevL = 0;

// ======================================================
// PWM
// ======================================================

#define PWM_FREQ 5000
#define PWM_RES 8

#define CH_R 0
#define CH_L 1

// ======================================================
// ROBOT PARAMETERS
// ======================================================

const float WHEEL_RADIUS = 0.03235;

// [SKID] Separación GEOMÉTRICA entre ruedas motrices (medida con regla).
const float WHEEL_BASE_GEO = 0.18;

// [SKID] Factor de derrape (skid-steer por las 2 ruedas traseras fijas).
//   Se obtiene con calib_skid_steer.py:  SKID_FACTOR = L_efectiva / WHEEL_BASE_GEO
//   Con 1.0 el comportamiento es el mismo que antes.  <-- CAMBIAR tras calibrar
const float SKID_FACTOR = 1.0;

// [SKID] Separación EFECTIVA: se usa en /cmd_vel y en la odometría de ruedas.
const float WHEEL_BASE = WHEEL_BASE_GEO * SKID_FACTOR;

// [SKID] Límite de giro (el derrape crece mucho con giros bruscos)
const float MAX_ANGULAR = 4.0;  // rad/s

// [SKID] Máx. ticks/s plausibles por rueda (filtro de saltos de encoder).
//   Ajusta: RPM_max_real * PPR / 60 * 1.3
const float MAX_TICKS_PER_SEC = 12000.0;

// [SKID] 0 = el TF odom->base_footprint lo publica SOLO el EKF (recomendado)
#define PUBLISH_TF_FROM_ESP32 0
const float PPR = 3866.0;  // Calibrado empíricamente (1 vuelta completa = ~3866 pulsos)

// ======================================================
// MOTOR INVERSION
// ======================================================

#define INVERT_RIGHT false
#define INVERT_LEFT true

// Inversión de encoders para sincronizar dirección de giro (deben ser positivos al avanzar)
#define INVERT_ENC_RIGHT false
#define INVERT_ENC_LEFT true

// ======================================================
// CONTROL
// ======================================================

float targetRPM_R = 0.0;
float targetRPM_L = 0.0;

float smoothTargetR = 0.0;
float smoothTargetL = 0.0;

float rpmR = 0.0;
float rpmL = 0.0;

float rpmR_f = 0.0;
float rpmL_f = 0.0;

float alphaRPM = 0.10f;  // Aumentado de 0.15: filtro más responsivo reduce integral windup

float dt;

// ======================================================
// PID
// ======================================================
  
float kpR = 1.78;   //0.8;
float kiR = 0.88;   //0.4;
float kdR = 0.025;  //0.08;

float kpL = 1.88;   //0.8;   // empieza bajo porque el izquierdo vibra
float kiL = 0.88;   //0.4;
float kdL = 0.025;  //0.07;   // más derivativo para frenar la oscilación

float eR = 0;
float eL = 0;

float eR_prev = 0;
float eL_prev = 0;

float iR = 0; 
float iL = 0;

int pwmR = 0;


int pwmL = 0;

unsigned long lastControl = 0;
unsigned long prev_T;

// ======================================================
// PWM LIMITS
// ======================================================

const int MAX_PWM = 220;
const int MIN_PWM = 20;  // Aumentado para vencer fricción estática de la reductora al instante

// ======================================================
// RAMP
// ======================================================

const float TARGET_RAMP = 8.0;

// ======================================================
// ODOM
// ======================================================

float x = 0.0;
float y = 0.0;
volatile float theta = 0.0;

float vL = 0;
float vR = 0;

bool odom_initialized = true;  // Inicio datos x , y, y yaw en 0

double theta_offset = 0;  // Ayuda en datos peuqeños de theta(yaw)


double theta_pub = 0;

// ======================================================
// YAW FUSION
// ======================================================

float theta_encoder = 0.0;
float theta_imu = 0.0;

// [SKID] 0.0 = heading solo de encoders, 1.0 = heading solo del gyro.
// En skid-steer el yaw de las ruedas no es fiable -> heading del gyro.
float fusionAlpha = 1.00;

// ======================================================
// IMU RAW
// ======================================================

int16_t AcX, AcY, AcZ;
int16_t GyX, GyY, GyZ;

// ======================================================
// IMU REAL
// ======================================================

float ax, ay, az;
float gx, gy, gz;

// ======================================================
// FILTERED
// ======================================================

float ax_f = 0;
float ay_f = 0;
float az_f = 0;

float gx_f = 0;
float gy_f = 0;
float gz_f = 0;

// ======================================================
// OFFSETS
// ======================================================

float gx_offset = 0;
float gy_offset = 0;
float gz_offset = 0;

// Offsets del acelerómetro (calibración al inicio)
float ax_offset = 0;
float ay_offset = 0;
float az_offset = 0;

// ======================================================
// ORIENTATION
// ======================================================

float roll = 0;
float pitch = 0;
float yaw = 0;
float yaw_filtered = 0;
float yawAlpha = 0.97;

// ======================================================
// FILTERS
// ======================================================

float alphaIMU = 0.95;

float accelLowPass = 0.97;
float gyroLowPass = 0.5;  // [SKID] antes 0.88 (añadía ~0.15 s de retraso)

// ======================================================
// DHT
// ======================================================

float humidity = 0;
float temperature = 0;

// ======================================================
// ROS
// ======================================================

rcl_node_t node;
rclc_executor_t executor;
rcl_allocator_t allocator;
rclc_support_t support;

rcl_subscription_t sub_cmd;

rcl_publisher_t pub_odom;
rcl_publisher_t pub_imu;
rcl_publisher_t pub_temp;
rcl_publisher_t pub_humidity;
rcl_publisher_t pub_tf;

geometry_msgs__msg__Twist cmd_msg;

nav_msgs__msg__Odometry odom_msg;

sensor_msgs__msg__Imu imu_msg;
sensor_msgs__msg__Temperature temp_msg;
sensor_msgs__msg__RelativeHumidity humidity_msg;

tf2_msgs__msg__TFMessage tf_msg;

geometry_msgs__msg__TransformStamped tf_transforms[1];
rosidl_runtime_c__String joint_names_storage[2];
double joint_pos_storage[2] = { 0.0, 0.0 };
double joint_vel_storage[2] = { 0.0, 0.0 };
double joint_eff_storage[2] = { 0.0, 0.0 };

// #### OBOJETOS JOINTS ########### de mensaje y publicador
sensor_msgs__msg__JointState joint_states_msg;
rcl_publisher_t pub_joint_states;
rosidl_runtime_c__String joint_names[2];
double joint_pos[2] = { 0.0, 0.0 };
double joint_vel[2] = { 0.0, 0.0 };
double joint_eff[2] = { 0.0, 0.0 };
// Acumuladores de posición articular (en radianes)
double Left_Gear_pos = 0.0;
double Right_Gear_pos = 0.0;

// ======================================================
// WATCHDOG
// ======================================================

unsigned long last_cmd_time = 0;

const unsigned long CMD_TIMEOUT = 900;

// ======================================================
// ROS TIME
// ======================================================

builtin_interfaces__msg__Time getTime() {
  builtin_interfaces__msg__Time t;

  int64_t time_ns =
    rmw_uros_epoch_nanos();

  if (time_ns <= 0) {
    t.sec = 0;
    t.nanosec = 0;
    return t;
  }

  t.sec =
    (int32_t)(time_ns / 1000000000ULL);

  t.nanosec =
    (uint32_t)(time_ns % 1000000000ULL);

  return t;
}

// ======================================================
// ISR ENCODERS
// ======================================================

void IRAM_ATTR encR_A_ISR() {
  bool A = digitalRead(ENC_R_A);
  bool B = digitalRead(ENC_R_B);
  if (A == B)
    encR++;
  else
    encR--;
}

void IRAM_ATTR encR_B_ISR() {
  bool A = digitalRead(ENC_R_A);
  bool B = digitalRead(ENC_R_B);
  if (A != B)
    encR++;
  else
    encR--;
}

void IRAM_ATTR encL_A_ISR() {
  bool A = digitalRead(ENC_L_A);
  bool B = digitalRead(ENC_L_B);
  if (A == B)
    encL++;
  else
    encL--;
}

void IRAM_ATTR encL_B_ISR() {
  bool A = digitalRead(ENC_L_A);
  bool B = digitalRead(ENC_L_B);
  if (A != B)
    encL++;
  else
    encL--;
}

// ======================================================
// CMD CALLBACK
// ======================================================

void cmdVelCallback(const void *msgin) {
  const geometry_msgs__msg__Twist *msg =
    (const geometry_msgs__msg__Twist *)msgin;

  last_cmd_time = millis();

  float linear =
    constrain(
      msg->linear.x,
      -0.50,
      0.50);

  float angular =
    constrain(
      msg->angular.z,
      -MAX_ANGULAR,
      MAX_ANGULAR);

  float vR =
    linear + (WHEEL_BASE / 2.0) * angular;

  float vL =
    linear - (WHEEL_BASE / 2.0) * angular;

  targetRPM_R =
    (vR * 60.0) / (2.0 * PI * WHEEL_RADIUS);

  targetRPM_L =
    (vL * 60.0) / (2.0 * PI * WHEEL_RADIUS);
}

// ======================================================
// MOTOR
// ======================================================

void driveMotor(int pwm, int in1, int in2, int channel, bool invert) {
  if (pwm == 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    ledcWrite(channel, 0);
    return;
  }

  bool dir = pwm >= 0;
  if (invert) dir = !dir;

  int value = constrain(abs(pwm), 0, MAX_PWM);

  if (dir) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  } else {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  }

  ledcWrite(channel, value);
}

// ======================================================
// RAMP
// ======================================================

float rampTarget(
  float current,
  float target,
  float step) {
  if (current < target) {
    current += step;

    if (current > target)
      current = target;
  } else if (current > target) {
    current -= step;

    if (current < target)
      current = target;
  }

  return current;
}

// ======================================================
// MPU
// ======================================================

void setupI2C() {
  Wire.begin(22, 21);
  Wire.setClock(400000);
}

void setupMPU() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission(true);

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission(true);

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission(true);
}

void readMPU() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);

  // LECTURA LIMPIA: Convertimos la dirección y la cantidad a (uint8_t)
  Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)14, (bool)true);
  //Wire.requestFrom(MPU6050_ADDR, 14, true);

  AcX = Wire.read() << 8 | Wire.read();
  AcY = Wire.read() << 8 | Wire.read();
  AcZ = Wire.read() << 8 | Wire.read();

  Wire.read();
  Wire.read();

  GyX = Wire.read() << 8 | Wire.read();
  GyY = Wire.read() << 8 | Wire.read();
  GyZ = Wire.read() << 8 | Wire.read();
}

void convertRawData() {
  ax = (AcX / 16384.0) - ax_offset;
  ay = (AcY / 16384.0) - ay_offset;
  az = (AcZ / 16384.0) - az_offset;

  gx = (GyX - gx_offset) / 131.0;
  gy = (GyY - gy_offset) / 131.0;
  gz = (GyZ - gz_offset) / 131.0;
}

void applyFilters() {
  // Filtrado Aceleración
  ax_f =
    accelLowPass * ax_f + (1 - accelLowPass) * ax;

  ay_f =
    accelLowPass * ay_f + (1 - accelLowPass) * ay;

  az_f =
    accelLowPass * az_f + (1 - accelLowPass) * az;
  // FIltrado Giroscópio
  gx_f =
    gyroLowPass * gx_f + (1 - gyroLowPass) * gx;

  gy_f =
    gyroLowPass * gy_f + (1 - gyroLowPass) * gy;

  gz_f =
    gyroLowPass * gz_f + (1 - gyroLowPass) * gz;
}

void integrateGyro(float dt) {
  roll += gx_f * dt;
  pitch += gy_f * dt;
  yaw += gz_f * dt;

  yaw_filtered = yawAlpha * yaw_filtered + (1 - yawAlpha) * yaw;
}


void processIMU(float dt) {
  convertRawData();

  applyFilters();

  integrateGyro(dt);
}

void readRawGyro() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x43);
  Wire.endTransmission(false);

  // LECTURA LIMPIA: 6 bytes a leer
  Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)6, (bool)true);
  //Wire.requestFrom(MPU6050_ADDR, 6, true);

  GyX =
    Wire.read() << 8 | Wire.read();

  GyY =
    Wire.read() << 8 | Wire.read();

  GyZ =
    Wire.read() << 8 | Wire.read();
}

void calibrateGyro() {
  long gx_sum = 0;
  long gy_sum = 0;
  long gz_sum = 0;

  const int samples = 2000;

  delay(3000);

  for (int i = 0; i < samples; i++) {
    readRawGyro();

    gx_sum += GyX;
    gy_sum += GyY;
    gz_sum += GyZ;

    delay(2);
  }

  gx_offset =
    gx_sum / (float)samples;

  gy_offset =
    gy_sum / (float)samples;

  gz_offset =
    gz_sum / (float)samples;
}

// ======================================================
// CALIBRACIÓN ACELERÓMETRO
// ======================================================
// El robot debe quedar quieto y nivelado (eje Z hacia arriba)
void calibrateAccel() {
  long ax_sum = 0;
  long ay_sum = 0;
  long az_sum = 0;
  const int samples = 2000;

  delay(100);

  for (int i = 0; i < samples; i++) {
    readMPU();
    ax_sum += AcX;
    ay_sum += AcY;
    az_sum += AcZ;
    delay(2);
  }

  ax_offset = ax_sum / (float)samples / 16384.0;
  ay_offset = ay_sum / (float)samples / 16384.0;
  // Como Z apunta hacia arriba, en reposo debería leer 1.0 g
  az_offset = (az_sum / (float)samples / 16384.0) - 1.0;

  Serial.println("Acelerómetro calibrado");
}

// ======================================================
// DHT
// ======================================================

void setupDHT() {
  dht.begin();
}

void readDHT() {
  humidity =
    dht.readHumidity();

  temperature =
    dht.readTemperature();
}

void publishDHT() {
  static unsigned long lastDHT = 0;
  if (millis() - lastDHT >= 5000) {
    lastDHT = millis();

    readDHT();
    builtin_interfaces__msg__Time current_time = getTime();

    temp_msg.header.stamp = current_time;
    temp_msg.temperature = temperature;

    humidity_msg.header.stamp = current_time;
    humidity_msg.relative_humidity = humidity / 100.0;

    rcl_publish(&pub_temp, &temp_msg, NULL);
    rcl_publish(&pub_humidity, &humidity_msg, NULL);
  }
}

// ======================================================
// CREATE ENTITIES
// ======================================================

bool createEntities() {
  allocator = rcl_get_default_allocator();

  //lastControlMicros = micros();
  last_cmd_time = millis();

  targetRPM_R = 0.0f;
  targetRPM_L = 0.0f;

  smoothTargetR = 0.0f;
  smoothTargetL = 0.0f;

  iR = 0.0f;
  iL = 0.0f;

  eR_prev = 0.0f;
  eL_prev = 0.0f;

  // Reiniciar contadores y odometría al conectar nueva sesión
  noInterrupts();
  encR = 0;
  encL = 0;
  interrupts();
  prevR = 0;
  prevL = 0;
  x = 0.0f;
  y = 0.0f;
  theta = 0.0f;
  theta_encoder = 0.0f;
  theta_imu = 0.0f;
  odom_initialized = true;

  RCCHECK(
    rclc_support_init(
      &support,
      0,
      NULL,
      &allocator));

  RCCHECK(
    rclc_node_init_default(
      &node,
      "esp32_robot",
      "",
      &support));

  RCCHECK(
    rclc_subscription_init_best_effort(
      &sub_cmd,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(
        geometry_msgs,
        msg,
        Twist),
      "/cmd_vel"));

  RCCHECK(
    rclc_publisher_init_default(
      &pub_odom,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(
        nav_msgs,
        msg,
        Odometry),
      "/odom"));

  RCCHECK(
    rclc_publisher_init_default(
      &pub_imu,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(
        sensor_msgs,
        msg,
        Imu),
      "/imu"));

  RCCHECK(
    rclc_publisher_init_default(
      &pub_temp,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(
        sensor_msgs,
        msg,
        Temperature),
      "/temperature"));

  RCCHECK(
    rclc_publisher_init_default(
      &pub_humidity,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(
        sensor_msgs,
        msg,
        RelativeHumidity),
      "/humidity"));

#if PUBLISH_TF_FROM_ESP32
  RCCHECK(
    rclc_publisher_init_default(
      &pub_tf,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(
        tf2_msgs,
        msg,
        TFMessage),
      "/tf"));
#endif
  RCCHECK(
    rclc_publisher_init_default(
      &pub_joint_states,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(
        sensor_msgs,
        msg,
        JointState),
      "/joint_states"));

  executor = rclc_executor_get_zero_initialized_executor();

  RCCHECK(
    rclc_executor_init(
      &executor,
      &support.context,
      1,
      &allocator));

  RCCHECK(
    rclc_executor_add_subscription(
      &executor,
      &sub_cmd,
      &cmd_msg,
      &cmdVelCallback,
      ON_NEW_DATA));

  // 4. Asignación de Frames estáticos
  rosidl_runtime_c__String__assign(&odom_msg.header.frame_id, "odom");
  rosidl_runtime_c__String__assign(&odom_msg.child_frame_id, "base_footprint");
  rosidl_runtime_c__String__assign(&imu_msg.header.frame_id, "IMU_link");

#if PUBLISH_TF_FROM_ESP32
  tf_msg.transforms.data = tf_transforms;
  tf_msg.transforms.size = 1;
  tf_msg.transforms.capacity = 1;
  // Inicializar cadenas internas de la transformada 0
  rosidl_runtime_c__String__assign(&tf_msg.transforms.data[0].header.frame_id, "odom");
  rosidl_runtime_c__String__assign(&tf_msg.transforms.data[0].child_frame_id, "base_footprint");
#endif


  // --- CONFIGURACIÓN ESTÁTICA JOINT STATES ---
  rosidl_runtime_c__String__assign(&joint_names_storage[0], "left_wheel_joint");
  rosidl_runtime_c__String__assign(&joint_names_storage[1], "right_wheel_joint");

  joint_states_msg.name.data = joint_names_storage;
  joint_states_msg.name.size = 2;
  joint_states_msg.name.capacity = 2;

  joint_states_msg.position.data = joint_pos_storage;
  joint_states_msg.position.size = 2;
  joint_states_msg.position.capacity = 2;

  joint_states_msg.velocity.data = joint_vel_storage;
  joint_states_msg.velocity.size = 2;
  joint_states_msg.velocity.capacity = 2;

  joint_states_msg.effort.data = joint_eff_storage;
  joint_states_msg.effort.size = 2;
  joint_states_msg.effort.capacity = 2;

  rmw_uros_sync_session(100);

  return true;
}

// ======================================================
// DESTROY ENTITIES
// ======================================================

void destroyEntities() {
  rmw_context_t *rmw_context =
    rcl_context_get_rmw_context(
      &support.context);

  (void)
    rmw_uros_set_context_entity_destroy_session_timeout(
      rmw_context,
      0);

  rcl_publisher_fini(
    &pub_odom,
    &node);

  rcl_publisher_fini(
    &pub_imu,
    &node);

  rcl_publisher_fini(
    &pub_temp,
    &node);

  rcl_publisher_fini(
    &pub_humidity,
    &node);

#if PUBLISH_TF_FROM_ESP32
  rcl_publisher_fini(
    &pub_tf,
    &node);
#endif
  rcl_publisher_fini(
    &pub_joint_states,
    &node);

  rcl_subscription_fini(
    &sub_cmd,
    &node);

  rclc_executor_fini(
    &executor);

  rcl_node_fini(
    &node);

  rclc_support_fini(
    &support);

  // [SKID] Eliminado free(tf_msg.transforms.data): apuntaba al arreglo ESTÁTICO
  // tf_transforms (no a heap) y corrompía la memoria al reconectar.
  // Liberar memoria de cadenas/secuencias /**/
  //rosidl_runtime_c__String__Sequence__fini((rosidl_runtime_c__String__Sequence*)&joint_states_msg.name);
  //rosidl_runtime_c__double__Sequence__fini(&joint_states_msg.position);
  //rosidl_runtime_c__double__Sequence__fini(&joint_states_msg.velocity);
  //rosidl_runtime_c__double__Sequence__fini(&joint_states_msg.effort);
#if PUBLISH_TF_FROM_ESP32
  rosidl_runtime_c__String__fini(&tf_transforms[0].header.frame_id);
  rosidl_runtime_c__String__fini(&tf_transforms[0].child_frame_id);
  tf_msg.transforms.data = NULL;
  tf_msg.transforms.size = 0;
  tf_msg.transforms.capacity = 0;
#endif
  rosidl_runtime_c__String__fini(&joint_names_storage[0]);
  rosidl_runtime_c__String__fini(&joint_names_storage[1]);
}

//=========DELCARACIÓN /JOINT STATES============
//=============================================
void setupMicroROSComponents() {
  // 1. Crear el publicador
  rclc_publisher_init_default(
    &pub_joint_states,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    "/joint_states");

  // 2. Reservar memoria para 2 joints (Rueda Izquierda y Rueda Derecha)
  joint_states_msg.name.size = 2;
  joint_states_msg.name.capacity = 2;
  joint_states_msg.name.data = (rosidl_runtime_c__String *)malloc(2 * sizeof(rosidl_runtime_c__String));

  // Asignar los nombres exactos definidos en tu URDF (<joint name="...">)
  //rosidl_runtime_c__String__assign(&joint_states_msg.name.data[0], "left_wheel_joint");
  //rosidl_runtime_c__String__assign(&joint_states_msg.name.data[1], "right_wheel_joint");

  // Reservar memoria para posiciones (2 elementos)
  rosidl_runtime_c__double__Sequence__init(&joint_states_msg.position, 2);
  // Reservar memoria para velocidades (2 elementos)
  rosidl_runtime_c__double__Sequence__init(&joint_states_msg.velocity, 2);
  rosidl_runtime_c__double__Sequence__init(&joint_states_msg.effort, 2);
}

// ======================================================
// SETUP
// ======================================================

void setup() {
  vL = 0;
  vR = 0;

  x = 0;
  y = 0;
  theta = 0;

  Serial.begin(115200);

  setupI2C();

  setupDHT();

  setupMPU();

  calibrateGyro();

  calibrateAccel();

  set_microros_transports();

  //setupMicroROSComponents();

  pinMode(STBY, OUTPUT);

  digitalWrite(STBY, HIGH);

  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  ledcSetup(CH_R, PWM_FREQ, PWM_RES);
  ledcAttachPin(PWMB, CH_R);

  ledcSetup(CH_L, PWM_FREQ, PWM_RES);
  ledcAttachPin(PWMA, CH_L);

  pinMode(ENC_R_A, INPUT);
  pinMode(ENC_R_B, INPUT);

  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(ENC_R_A),
    encR_A_ISR,
    CHANGE);

  attachInterrupt(
    digitalPinToInterrupt(ENC_R_B),
    encR_B_ISR,
    CHANGE);

  attachInterrupt(
    digitalPinToInterrupt(ENC_L_A),
    encL_A_ISR,
    CHANGE);

  attachInterrupt(
    digitalPinToInterrupt(ENC_L_B),
    encL_B_ISR,
    CHANGE);

  last_cmd_time = millis();

  state = WAITING_AGENT;

  Serial.println("STAGE 5.2 READY");
}

// ======================================================
// MAIN CONTROL LOOP
// ======================================================

void robotControlLoop() {
  //static unsigned long lastControl = micros();
  //unsigned long nowMicros = micros();
  /************* TIEMPOS ENCODER *************/

  static unsigned long lastControlMicros = 0;
  unsigned long curr_T = micros();
  
  // Inicializar la primera vez para evitar saltos extraños de dt
  if (lastControlMicros == 0) {
    lastControlMicros = curr_T;
    return;
  }

  unsigned long elapsed = curr_T - lastControlMicros;

  // Ejecutar estrictamente cada 20,000 microsegundos (20 ms = 50 Hz)
  if (elapsed < 20000UL) return;
  
  float dt = elapsed / 1000000.0f; // Será exactamente ~0.02s
  lastControlMicros = curr_T;

  // Protección de dt contra saltos imprevistos
  if (dt <= 0.0001f || dt > 0.1f) {
    dt = 0.02f;
  }

  //if (delta_T < 50000UL) return;

  // Protección de dt contra saltos
  //if (dt <= 0.0001f || dt > 0.1f) {
  //  dt = 0.02f; // Forzar a 20ms si hubo un salto
  //}

  // Protección de dt contra saltos o congelamientos
  //lastControl = nowMicros;
  //if (dt <= 0.00f) return;
  //if (dt > 0.1) dt = 0.02; // Limita dt a máximo 20ms en imprevistos
  //bool intervaloLargo = dt > 0.1f;

  // WATCHDOG

  if (millis() - last_cmd_time > CMD_TIMEOUT) {
    targetRPM_R = 0.0f;
    targetRPM_L = 0.0f;

    iR = 0.0f;
    iL = 0.0f;
  }

  // RAMP
  smoothTargetR = rampTarget(smoothTargetR, targetRPM_R, TARGET_RAMP);
  smoothTargetL = rampTarget(smoothTargetL, targetRPM_L, TARGET_RAMP);


  /************* POSITION ENCODERS*************/
  // Lectura atómica deshabilitando interrupciones brevemente
  noInterrupts();
  long currentR = encR;
  long currentL = encL;
  interrupts();

  long deltaR = currentR - prevR;
  prevR = currentR;

  long deltaL = currentL - prevL;
  prevL = currentL;
  

  if (INVERT_ENC_RIGHT) deltaR = -deltaR;
  if (INVERT_ENC_LEFT) deltaL = -deltaL;
  // FILTRO DE RUIDO: descartar saltos imposibles en 20 ms
  // [SKID] El límite depende de dt (antes fijo en 500: si el lazo se alargaba
  // a ~100 ms se descartaba movimiento real y se perdía distancia).
  const long MAX_DELTA = (long)(MAX_TICKS_PER_SEC * dt) + 20;
  if (abs(deltaL) > MAX_DELTA) deltaL = 0;
  if (abs(deltaR) > MAX_DELTA) deltaR = 0;
  // RPM

  rpmR = (deltaR / PPR) * (60.0f / dt);

  rpmL = (deltaL / PPR) * (60.0f / dt);

  // FILTER RPM

  rpmR_f = alphaRPM * rpmR + (1.0 - alphaRPM) * rpmR_f;

  rpmL_f = alphaRPM * rpmL + (1.0 - alphaRPM) * rpmL_f;





  // =====================================
  // PID RIGHT
  // =====================================
  //if (fabs(rpmR_f) < 0.1) rpmR_f = 0.0;

  if (abs(smoothTargetR) < 0.1f) {
    pwmR = 0;
    iR = 0.0f;
    eR_prev = 0.0f;
  } 
  else 
  {
    eR = smoothTargetR - rpmR_f;
    if (abs(eR) < 0.5f) {
      pwmR = 0;
      iR = 0.0f;
      eR_prev = eR;
    } else {
      float dR = (eR - eR_prev) / dt;
      eR_prev = eR;

      // Calcular salida sin limitar para detectar saturación
      float pwmTempR = kpR * eR + kiR * iR + kdR * dR;

      // ANTI-WINDUP: si el PID está saturado (pidiendo más de MAX_PWM)
      // y el error sigue empujando en la misma dirección, NO acumular integral
      bool satR_pos = (pwmTempR >= (float)MAX_PWM) && (eR > 0.0f);
      bool satR_neg = (pwmTempR <= (float)(-MAX_PWM)) && (eR < 0.0f);

      if (!satR_pos && !satR_neg) {
        iR += eR * dt;
        iR = constrain(iR, -130.0f, 130.0f);
      }

      pwmR = (int)constrain(pwmTempR, (float)-MAX_PWM, (float)MAX_PWM);
    }
  }

  // =====================================
  // PID LEFT
  // =====================================
  if (abs(smoothTargetL) < 0.1f) {
    pwmL = 0;
    iL = 0.0f;
    eL_prev = 0.0f;
  } 
  else 
  {
    eL = smoothTargetL - rpmL_f;
     if (abs(eL) < 0.5f) {
      pwmL = 0;
      iL = 0.0f;
      eL_prev = eL;
    } else {
      float dL = (eL - eL_prev) / dt;
      eL_prev = eL;

      // Calcular salida sin limitar para detectar saturación
      float pwmTempL = kpL * eL + kiL * iL + kdL * dL;

      // ANTI-WINDUP
      bool satL_pos = (pwmTempL >= (float)MAX_PWM) && (eL > 0.0f);
      bool satL_neg = (pwmTempL <= (float)(-MAX_PWM)) && (eL < 0.0f);

      if (!satL_pos && !satL_neg) {
        iL += eL * dt;
        iL = constrain(iL, -130.0f, 130.0f);
      }

      pwmL = (int)constrain(pwmTempL, (float)-MAX_PWM, (float)MAX_PWM);
    }
  }

  pwmR = constrain(pwmR, -MAX_PWM, MAX_PWM);

  pwmL = constrain(pwmL, -MAX_PWM, MAX_PWM);

  // DRIVE

  driveMotor(
    pwmR,
    BIN1,
    BIN2,
    CH_R,
    INVERT_RIGHT);

  driveMotor(
    pwmL,
    AIN1,
    AIN2,
    CH_L,
    INVERT_LEFT);

  // =#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=
  //         IMU
  // =#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=

  readMPU();

  processIMU(dt);

  // VELOCITIES

  float vR = (rpmR_f * 2.0f * PI * WHEEL_RADIUS) / 60.0f;  //Rad/seg

  float vL = (rpmL_f * 2.0f * PI * WHEEL_RADIUS) / 60.0f;  //Rad/seg

  float linear = (vR + vL) / 2.0f;

  float angular_encoder = (vR - vL) / WHEEL_BASE;

  float angular_imu = gz_f * PI / 180.0f;  // rad/s

  // [SKID] "Reposo" = AMBAS ruedas quietas. Antes se usaba |linear| < 0.005,
  // pero al girar en sitio linear ~ 0 y se ANULABA el gyro justo al girar.
  bool ruedas_quietas = (fabs(vR) < 0.005f && fabs(vL) < 0.005f);

  // [SKID] Re-calibración lenta del bias del gyro tras 1 s en reposo
  static unsigned long t_ult_mov = 0;
  if (!ruedas_quietas) t_ult_mov = millis();
  if (ruedas_quietas && (millis() - t_ult_mov > 1000)) {
    gz_offset += 0.002f * ((float)GyZ - gz_offset);
  }

  if (ruedas_quietas) {
    angular_imu = 0.0f;  // evita integrar el bias cuando no hay movimiento
  }

  theta_encoder += angular_encoder * dt;

  theta_imu += angular_imu * dt;

  theta = fusionAlpha * theta_imu + (1.0f - fusionAlpha) * theta_encoder;

  x += linear * cos(theta) * dt;

  y += linear * sin(theta) * dt;

  // =#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=
  // ====ODOM========
  // =#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=

  // Calculamos el cuaternión 2D
  double qz = sin(theta / 2.0);
  double qw = cos(theta / 2.0);
  builtin_interfaces__msg__Time current_time = getTime();

  odom_msg.header.stamp = current_time;

  rosidl_runtime_c__String__assign(&odom_msg.header.frame_id, "odom");
  rosidl_runtime_c__String__assign(&odom_msg.child_frame_id, "base_footprint");

  //odom_msg.header.frame_id.data = (char *)"odom";
  //odom_msg.child_frame_id.data = (char *)"base_footprint";

  odom_msg.pose.pose.position.x = x;
  odom_msg.pose.pose.position.y = y;
  odom_msg.pose.pose.position.z = 0.0;

  odom_msg.pose.pose.orientation.x = 0.0;
  odom_msg.pose.pose.orientation.y = 0.0;
  // [SKID] Mismo theta con el que se integran x, y (con fusionAlpha=1 es el del gyro)
  odom_msg.pose.pose.orientation.z = qz;
  odom_msg.pose.pose.orientation.w = qw;

  // ==============================
  // FILTRO DE REPOSO
  // ==============================

  if (fabs(linear) < 0.005) {
    linear = 0.0;
  }

  if (fabs(angular_encoder) < 0.01) {
    angular_encoder = 0.0;
  }

  odom_msg.twist.twist.linear.x = linear;
  odom_msg.twist.twist.linear.y = 0.0;
  odom_msg.twist.twist.linear.z = 0.0;

  odom_msg.twist.twist.angular.x = 0.0;
  odom_msg.twist.twist.angular.y = 0.0;
  odom_msg.twist.twist.angular.z = angular_encoder;

  // COVARIANZAS ODOM y Twist (6x6)
  for (int i = 0; i < 36; i++) {
    odom_msg.pose.covariance[i] = 0.0;
    odom_msg.twist.covariance[i] = 0.0;
  }
  // Covarianzas de Pose (6x6)
  // [SKID] Más realistas para un robot que derrapa
  odom_msg.pose.covariance[0] = 0.05;   // X
  odom_msg.pose.covariance[7] = 0.05;   // Y
  odom_msg.pose.covariance[14] = 1e-9;  // Z (No medido)
  odom_msg.pose.covariance[21] = 1e-9;  // Roll
  odom_msg.pose.covariance[28] = 1e-9;  // Pitch
  odom_msg.pose.covariance[35] = 0.1;   // Yaw (viene del gyro, deriva despacio)

  // Covarianzas de Twist (6x6)
  for (int i = 0; i < 36; i++) { odom_msg.twist.covariance[i] = 0.0; }
  odom_msg.twist.covariance[0] = 0.02;   // Vx (ruedas: confiable en recta)
  odom_msg.twist.covariance[7] = 1.0;    // [SKID] Vy: con derrape NO es 0 -> sin confianza
  odom_msg.twist.covariance[14] = 1e-9;  // Vz
  odom_msg.twist.covariance[21] = 1e-9;  // Vroll
  odom_msg.twist.covariance[28] = 1e-9;  // Vpitch
  odom_msg.twist.covariance[35] = 0.5;   // [SKID] Vyaw de ruedas: poca confianza (usar el gyro)

  /*
  odom_msg.pose.covariance[0] = 0.02;   // x
  odom_msg.pose.covariance[7] = 0.02;   // y
  odom_msg.pose.covariance[35] = 0.05;  // yaw

  odom_msg.twist.covariance[0] = 0.02;
  odom_msg.twist.covariance[7] = 0.02;
  odom_msg.twist.covariance[35] = 0.05;
  */

  rcl_publish(&pub_odom, &odom_msg, NULL);

#if PUBLISH_TF_FROM_ESP32
  // =#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=
  // =====TF=====
  // =#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=
  tf_transforms[0].header.stamp = current_time;
  rosidl_runtime_c__String__assign(&tf_transforms[0].header.frame_id, "odom");
  rosidl_runtime_c__String__assign(&tf_transforms[0].child_frame_id, "base_footprint");
  //tf_transforms[0].header.frame_id.data = (char *)"odom";
  //tf_transforms[0].child_frame_id.data = (char *)"base_footprint";

  if (odom_initialized) {
    theta_offset = theta;
    odom_initialized = false;
  }


  double theta_pub = theta - theta_offset;


  tf_transforms[0].transform.translation.x = x;
  tf_transforms[0].transform.translation.y = y;
  tf_transforms[0].transform.translation.z = 0.0;

  tf_transforms[0].transform.rotation.x = 0.0;
  tf_transforms[0].transform.rotation.y = 0.0;
  tf_transforms[0].transform.rotation.z = qz;
  tf_transforms[0].transform.rotation.w = qw;

  rcl_publish(&pub_tf, &tf_msg, NULL);
#endif

  // =#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=
  //  IMU===== USING THETA FUSION
  // =#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=

  imu_msg.header.stamp = current_time;
  rosidl_runtime_c__String__assign(&imu_msg.header.frame_id, "IMU_link");
  //imu_msg.header.frame_id.data = (char *)"imu_link";

  // [SKID] El MPU6050 no tiene magnetómetro: no hay yaw absoluto confiable.
  // Se publica orientación identidad y se marca "sin orientación" (REP-145).
  imu_msg.orientation.x = 0.0;
  imu_msg.orientation.y = 0.0;
  imu_msg.orientation.z = 0.0;
  imu_msg.orientation.w = 1.0;

  //imu_msg.orientation.z = sin(theta_pub / 2.0);
  //imu_msg.orientation.w = cos(theta_pub / 2.0);

  imu_msg.angular_velocity.x = 0.0;
  imu_msg.angular_velocity.y = 0.0;
  imu_msg.angular_velocity.z = angular_imu;

  imu_msg.linear_acceleration.x = ax_f * 9.81;
  imu_msg.linear_acceleration.y = ay_f * 9.81;
  imu_msg.linear_acceleration.z = az_f * 9.81;

    // COVARIAZAS IMU (3x3)
  for (int i = 0; i < 9; i++) {
    imu_msg.orientation_covariance[i] = 0.0;
    imu_msg.angular_velocity_covariance[i] = 0.0;
    imu_msg.linear_acceleration_covariance[i] = 0.0;
  }

  imu_msg.orientation_covariance[0] = -1;  // [SKID] -1 = orientación no disponible

  imu_msg.angular_velocity_covariance[0] = 0.0001;
  imu_msg.angular_velocity_covariance[4] = 0.0001;
  imu_msg.angular_velocity_covariance[8] = 0.001;

  imu_msg.linear_acceleration_covariance[0] = 0.01;
  imu_msg.linear_acceleration_covariance[4] = 0.01;
  imu_msg.linear_acceleration_covariance[8] = 0.1;

  rcl_publish(&pub_imu, &imu_msg, NULL);

  /*
  // =#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=
  //       DHT
  // =#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=
  static unsigned long lastDHT = millis();

  if (millis() - lastDHT >= 5000) {
    lastDHT = millis();

    readDHT();

    temp_msg.header.stamp = current_time;

    temp_msg.temperature = temperature;

    humidity_msg.header.stamp = current_time;

    humidity_msg.relative_humidity = humidity / 100.0;

    rcl_publish(&pub_temp, &temp_msg, NULL);

    rcl_publish(&pub_humidity, &humidity_msg, NULL);
  }
  */

  // =#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=
  // CALCULOS /joint_states
  // =#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=#=

  // Posición angular directa desde los pulsos acumulados del encoder (exacta y sin retardo)
  long posL = INVERT_ENC_LEFT ? -currentL : currentL;
  long posR = INVERT_ENC_RIGHT ? -currentR : currentR;

  Left_Gear_pos = ((double)posL / PPR) * (2.0 * PI);
  Right_Gear_pos = ((double)posR / PPR) * (2.0 * PI);

  // v_left y v_right en m/s; WHEEL_RADIUS en metros
  double w_left = vL / WHEEL_RADIUS;   // velocidad angular rueda izq (rad/s). Conver de V_lineal
  double w_right = vR / WHEEL_RADIUS;  // velocidad angular rueda der (rad/s). Conver de V_lineal

  joint_states_msg.header.stamp = current_time;  // Asignar al mensaje de JointState

  joint_states_msg.position.data[0] = Left_Gear_pos;   // Posición izq en radianes
  joint_states_msg.position.data[1] = Right_Gear_pos;  // Posición der en radianes

  joint_states_msg.velocity.data[0] = w_left;   // Velocidad Ang izq rad/s RUEDA IZQUIERDA
  joint_states_msg.velocity.data[1] = w_right;  // Velocidad Ang der rad/s RUEDA DERECHA

  joint_states_msg.effort.data[0] = (double)posL;  // TICKS ENCODER IZQ ALINEADOS (Diagnóstico en vivo)
  joint_states_msg.effort.data[1] = (double)posR;  // TICKS ENCODER DER ALINEADOS (Diagnóstico en vivo)

  joint_eff_storage[0] = (double)pwmL;
  joint_eff_storage[1] = (double)pwmR;

  rcl_publish(&pub_joint_states, &joint_states_msg, NULL);
  

}

// ======================================================
// LOOP
// ======================================================

void loop() {
  switch (state) {
    case WAITING_AGENT:

      EXECUTE_EVERY_N_MS(
        1000,
        state =
          (RMW_RET_OK == rmw_uros_ping_agent(100, 1))
            ? AGENT_AVAILABLE
            : WAITING_AGENT;);

      break;

    case AGENT_AVAILABLE:
      // Crear nodo, publicadores, etc.
      if (createEntities()) {
        state = AGENT_CONNECTED;
        lastControl = millis();  // REINICIO CRÍTICO DEL TEMPORIZADOR
        Serial.println("micro-ROS connected!");
      } else {
        destroyEntities();
        state = WAITING_AGENT;
      }
      break;

    case AGENT_CONNECTED:

      EXECUTE_EVERY_N_MS(
        2000,
        state =
          (RMW_RET_OK == rmw_uros_ping_agent(100, 1))
            ? AGENT_CONNECTED
            : AGENT_DISCONNECTED;);

      if (state == AGENT_CONNECTED) {
        rclc_executor_spin_some(
          &executor,
          RCL_MS_TO_NS(5));

        robotControlLoop();
        publishDHT();
      }  //else {
      //  destroyEntities();
      //}

      break;

    case AGENT_DISCONNECTED:

      //Serial.println("Agent disconnected!");

      destroyEntities();

      targetRPM_R = 0;
      targetRPM_L = 0;

      driveMotor(
        0,
        BIN1,
        BIN2,
        CH_R,
        INVERT_RIGHT);

      driveMotor(
        0,
        AIN1,
        AIN2,
        CH_L,
        INVERT_LEFT);

      state = WAITING_AGENT;

      break;

    default:
      break;
  }
}