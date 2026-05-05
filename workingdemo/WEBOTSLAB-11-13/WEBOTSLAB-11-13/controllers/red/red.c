#include <stdio.h>
#include <string.h>
#include <stdlib.h>   // rand(), srand()
#include <time.h>     // time()
#include <webots/distance_sensor.h>
#include <webots/emitter.h>
#include <webots/motor.h>
#include <webots/receiver.h>
#include <webots/robot.h>

#define SPEED 6
#define TIME_STEP 64
#define COMMUNICATION_CHANNEL 1

typedef enum { EMITTER, RECEIVER } robot_types;

int main() {
  WbDeviceTag ds0, ds1, communication, left_motor, right_motor;
  robot_types robot_type;
  int message_printed = 0; 
  double left_speed, right_speed;

  wb_robot_init();
  srand((unsigned int)time(NULL));  

  
  left_motor = wb_robot_get_device("left wheel motor");
  right_motor = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);

 
  if (strncmp(wb_robot_get_name(), "MyBot emitter", 13) == 0) {
    robot_type = EMITTER;
    communication = wb_robot_get_device("emitter");

   //correct channel
    const int channel = wb_emitter_get_channel(communication);
    if (channel != COMMUNICATION_CHANNEL) {
      wb_emitter_set_channel(communication, COMMUNICATION_CHANNEL);
    }
  } else if (strncmp(wb_robot_get_name(), "MyBot receiver", 14) == 0) {
    robot_type = RECEIVER;
    communication = wb_robot_get_device("receiver");
    wb_receiver_enable(communication, TIME_STEP);
  } else {
    printf("Unrecognized robot name '%s'. Exiting...\n", wb_robot_get_name());
    wb_robot_cleanup();
    return 0;
  }


  ds0 = wb_robot_get_device("ds0");
  ds1 = wb_robot_get_device("ds1");
  wb_distance_sensor_enable(ds0, TIME_STEP);
  wb_distance_sensor_enable(ds1, TIME_STEP);

  while (wb_robot_step(TIME_STEP) != -1) {
   

    if (robot_type == EMITTER) {
     
      const char *message = "Red";
      wb_emitter_send(communication, message, strlen(message) + 1);
    } else {
     
      if (wb_receiver_get_queue_length(communication) > 0) {
        /
        const char *buffer = wb_receiver_get_data(communication);
        if (message_printed != 1) {
          
          printf("Communicating: received \"%s\"\n", buffer);
          message_printed = 1;
        }
        //next packet
        wb_receiver_next_packet(communication);
      } else {
        if (message_printed != 2) {
          printf("Communication broken!\n");
          message_printed = 2;
        }
      }
    }

    const double ds0_value = wb_distance_sensor_get_value(ds0);
    const double ds1_value = wb_distance_sensor_get_value(ds1);

    left_speed = SPEED;
    right_speed = SPEED;

    //avoid logic
    const double OBSTACLE = 500.0;   // you can tweak this threshold

    if (ds0_value > OBSTACLE && ds1_value > OBSTACLE) {
      if (rand() % 2) {
        left_speed =  SPEED;
        right_speed = -SPEED;
      } else {
        left_speed = -SPEED;
        right_speed =  SPEED;
      }
    } else if (ds0_value > OBSTACLE) {
      left_speed =  SPEED;
      right_speed = 0.5 * SPEED;
    } else if (ds1_value > OBSTACLE) {
      left_speed = 0.5 * SPEED;
      right_speed =  SPEED;
    }

    wb_motor_set_velocity(left_motor, left_speed);
    wb_motor_set_velocity(right_motor, right_speed);
  }

  wb_robot_cleanup();
  return 0;
}
