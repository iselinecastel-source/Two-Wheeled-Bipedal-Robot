#include <Arduino.h>
#include "imu.h"
#include "web_controller.h"
#include "wheel_motor.h"
#include "hip_motor.h"
#include "pid.h"

const float MAX_SPEED = 5.0f;

IMUData imu;

float current_wheel_speed;


void setup() {

  Serial.begin(115200);

  wheel_motor_init();

  imu_init(false);

  balance_init();

  web_controller_init(false);
}



void loop()
{

    // FOC must run as fast as possible
    wheel_motor_move();


    // PID tuning commands
    balance_serial();



    static uint32_t lastBalance = 0;


    if(micros() - lastBalance >= 10000)
    {

        lastBalance += 10000;


        imu = imu_read();


        current_wheel_speed = wheel_speed();



        float cmd =
            balance_update(
                imu.pitch,
                current_wheel_speed,
                controller.ly * 3.0f
            );


        wheel_motor_setSpeed(cmd, cmd);

    }





  //cleanup_clients();

  //watchdog();

}

