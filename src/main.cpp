#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>

#include <sensor_msgs/msg/laser_scan.h>

#include <rmw_microros/rmw_microros.h>

#include <FreeRTOS.h>
#include <task.h>

#include <math.h>

// ================= Stepper =================

#define IN1 2
#define IN2 3
#define IN3 4
#define IN4 5

#define STEP_DELAY 2

#define MOTOR_STEPS_PER_REV 4096
#define LIDAR_POINTS 360

#define STEP_PER_SAMPLE ((float)MOTOR_STEPS_PER_REV / LIDAR_POINTS)

int step_index = 0;

// ================= TOF =================

String buffer = "";
int distance_cm = 0;

// ================= LaserScan buffer =================

float ranges[LIDAR_POINTS];

float step_accumulator = 0.0f;
int lidar_index = 0;

// ================= micro-ROS =================

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_publisher_t scan_pub;

sensor_msgs__msg__LaserScan scan_msg;


// =================================================
// Stepper control
// =================================================

int step_seq[8][4] =
{
 {1,0,0,0},
 {1,1,0,0},
 {0,1,0,0},
 {0,1,1,0},
 {0,0,1,0},
 {0,0,1,1},
 {0,0,0,1},
 {1,0,0,1}
};

void stepMotor()
{
 digitalWrite(IN1, step_seq[step_index][0]);
 digitalWrite(IN2, step_seq[step_index][1]);
 digitalWrite(IN3, step_seq[step_index][2]);
 digitalWrite(IN4, step_seq[step_index][3]);

 step_index++;

 if(step_index >= 8)
   step_index = 0;

 delay(STEP_DELAY);
}


// =================================================
// TOF UART read
// =================================================

void readTOF()
{
 while (Serial1.available())
 {
  char c = Serial1.read();

  if (c == '\n')
  {
    distance_cm = buffer.toInt();
    buffer = "";
  }
  else
  {
    buffer += c;
  }
 }
}


// =================================================
// Setup
// =================================================

void setup()
{
 // ---------- UART TOF ----------
 Serial1.setTX(0);
 Serial1.setRX(1);
 Serial1.begin(9600);

 // ---------- micro-ROS transport ----------
 set_microros_serial_transports(Serial);

 // ---------- Stepper pins ----------
 pinMode(IN1, OUTPUT);
 pinMode(IN2, OUTPUT);
 pinMode(IN3, OUTPUT);
 pinMode(IN4, OUTPUT);

 // ---------- micro-ROS init ----------
 allocator = rcl_get_default_allocator();

 rclc_support_init(&support, 0, NULL, &allocator);

 rclc_node_init_default(
   &node,
   "pico_lidar",
   "",
   &support
 );

 rclc_publisher_init_default(
   &scan_pub,
   &node,
   ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
   "/scan"
 );

 // ---------- LaserScan message ----------
 scan_msg.header.frame_id.data = (char*)"laser_frame";
 scan_msg.header.frame_id.size = strlen("laser_frame");
 scan_msg.header.frame_id.capacity = 20;

 scan_msg.angle_min = 0.0;
 scan_msg.angle_max = 2 * M_PI;
 scan_msg.angle_increment = (2 * M_PI) / LIDAR_POINTS;

 scan_msg.time_increment =
     ((float)STEP_DELAY * STEP_PER_SAMPLE) / 1000.0;

 scan_msg.scan_time =
     ((float)MOTOR_STEPS_PER_REV * STEP_DELAY) / 1000.0;

 scan_msg.range_min = 0.0;
 scan_msg.range_max = 2.5;

 scan_msg.ranges.data = ranges;
 scan_msg.ranges.size = LIDAR_POINTS;
 scan_msg.ranges.capacity = LIDAR_POINTS;
}


// =================================================
// Loop
// =================================================

void loop()
{
 stepMotor();

 step_accumulator += 1.0f;

 if(step_accumulator >= STEP_PER_SAMPLE)
 {
  step_accumulator -= STEP_PER_SAMPLE;

  readTOF();

  float dist_m = (float)distance_cm / 100.0f;

  if (distance_cm <= 0 || dist_m > scan_msg.range_max)
  {
   ranges[lidar_index] = INFINITY;
  }
  else if (dist_m < scan_msg.range_min)
  {
   ranges[lidar_index] = NAN;
  }
  else
  {
   ranges[lidar_index] = dist_m;
  }

  lidar_index++;

  if(lidar_index >= LIDAR_POINTS)
  {
   int64_t time_ms = rmw_uros_epoch_millis();

   scan_msg.header.stamp.sec = time_ms / 1000;
   scan_msg.header.stamp.nanosec =
       (time_ms % 1000) * 1000000;

   rcl_publish(&scan_pub, &scan_msg, NULL);

   lidar_index = 0;
  }
 }

 vTaskDelay(pdMS_TO_TICKS(1));
}