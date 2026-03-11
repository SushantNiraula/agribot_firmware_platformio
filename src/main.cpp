#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>

// Include our custom classes
#include "BTS7960Motor.h"
#include "WheelEncoder.h"
#include "MotorPID.h"
#include "DifferentialDrive.h"

// ==========================================
// GLOBALS & ISRs
// ==========================================
volatile int32_t left_ticks = 0;
volatile int32_t right_ticks = 0;

#define L_ENC_A 12
#define L_ENC_B 13
#define R_ENC_A 14
#define R_ENC_B 27

void IRAM_ATTR leftEncoderISR() {
  if (digitalRead(L_ENC_B) == HIGH) left_ticks++; else left_ticks--;
}
void IRAM_ATTR rightEncoderISR() {
  if (digitalRead(R_ENC_B) == HIGH) right_ticks--; else right_ticks++;
}

// ==========================================
// HARDWARE INITIALIZATION
// ==========================================
BTS7960Motor leftMotor(4, 2, 23, 33, 0, 1);
BTS7960Motor rightMotor(18, 5, 19, 32, 2, 3);
WheelEncoder leftEncoder(&left_ticks, 140);
WheelEncoder rightEncoder(&right_ticks, 140);

MotorPID leftPID(1.0, 2.0, 0.0);
MotorPID rightPID(1.0, 2.0, 0.0);

DifferentialDrive kinematics(0.053, 0.51, 140);

// ==========================================
// MICRO-ROS SETUP
// ==========================================
rcl_subscription_t twist_sub;
rcl_publisher_t odom_pub;
geometry_msgs__msg__Twist twist_msg;
nav_msgs__msg__Odometry odom_msg;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

float target_v = 0.0;
float target_w = 0.0;

// Watchdog timer to stop robot if PC disconnects or lags
unsigned long last_cmd_time = 0; 
unsigned long last_pid_time = 0;
unsigned long last_odom_time = 0;

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){while(1){}} }
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

void twist_callback(const void * msgin) {
  const geometry_msgs__msg__Twist * msg = (const geometry_msgs__msg__Twist *)msgin;
  target_v = msg->linear.x;
  target_w = msg->angular.z;
  last_cmd_time = millis(); // Reset the watchdog timer
}

void setup() {
  Serial.begin(115200);
  set_microros_serial_transports(Serial);
  
  leftMotor.begin(20000, 8);
  rightMotor.begin(20000, 8);
  pinMode(L_ENC_A, INPUT_PULLUP); pinMode(L_ENC_B, INPUT_PULLUP);
  pinMode(R_ENC_A, INPUT_PULLUP); pinMode(R_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), leftEncoderISR, RISING);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), rightEncoderISR, RISING);

  delay(2000);

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "esp32_base_node", "", &support));

  RCCHECK(rclc_subscription_init_default(
    &twist_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));

  RCCHECK(rclc_publisher_init_default(
    &odom_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));

  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &twist_sub, &twist_msg, &twist_callback, ON_NEW_DATA));
}

void loop() {
  unsigned long now = millis();

  // 1. Process incoming ROS 2 messages (Reduced timeout so it doesn't block the PID!)
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(2)); 

  // --- WATCHDOG TIMER ---
  // If we haven't received a cmd_vel in 500ms, force stop!
  if (now - last_cmd_time > 500) {
    target_v = 0.0;
    target_w = 0.0;
  }

  // --- FAST LOOP: Motor Control (Runs every 50ms / 20Hz) ---
  if (now - last_pid_time >= 50) {
    last_pid_time = now;

    float target_rpm_l, target_rpm_r;
    kinematics.getWheelRPMs(target_v, target_w, target_rpm_l, target_rpm_r);

    float actual_rpm_l = leftEncoder.getRPM();
    float actual_rpm_r = rightEncoder.getRPM();

    int pwm_l = 0;
    int pwm_r = 0;

    if (abs(target_rpm_l) < 0.1) { 
      leftPID.reset();
      pwm_l = 0;
    } else {
      pwm_l = leftPID.compute(target_rpm_l, actual_rpm_l);
    }

    if (abs(target_rpm_r) < 0.1) {
      rightPID.reset();
      pwm_r = 0;
    } else {
      pwm_r = rightPID.compute(target_rpm_r, actual_rpm_r);
    }

    leftMotor.setSpeed(pwm_l);
    rightMotor.setSpeed(pwm_r);

    // Update Odometry Math internally at 20Hz
    noInterrupts();
    int32_t curr_l_ticks = left_ticks;
    int32_t curr_r_ticks = right_ticks;
    interrupts();
    kinematics.updateOdometry(curr_l_ticks, curr_r_ticks);
  }

  // --- SLOW LOOP: ROS 2 Publishing (Runs every 100ms / 10Hz) ---
  // Publishing slower prevents the serial connection from bottlenecking
  if (now - last_odom_time >= 100) {
    last_odom_time = now;

    odom_msg.pose.pose.position.x = kinematics.getX();
    odom_msg.pose.pose.position.y = kinematics.getY();
    odom_msg.pose.pose.position.z = 0.0;
    
    float theta = kinematics.getTheta();
    odom_msg.pose.pose.orientation.z = sin(theta / 2.0);
    odom_msg.pose.pose.orientation.w = cos(theta / 2.0);

    RCSOFTCHECK(rcl_publish(&odom_pub, &odom_msg, NULL));
  }
}