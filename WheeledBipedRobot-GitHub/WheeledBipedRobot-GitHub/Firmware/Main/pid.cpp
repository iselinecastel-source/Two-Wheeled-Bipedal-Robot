#include <Arduino.h>
#include <PID_v1.h>


double desired_velocity = 0;
double measured_velocity = 0;

double desired_pitch = 0;
double pitch = 0;

double angle_output = 0;


// Angle PID gains
double Kp_angle = 0;
double Ki_angle = 0;
double Kd_angle = 0;


// Velocity PID gains
double Kp_velocity = 0;
double Ki_velocity = 0;
double Kd_velocity = 0;


double angle_limit = 10;
double velocity_limit = 2;


PID anglePID(
    &pitch,
    &angle_output,
    &desired_pitch,
    Kp_angle,
    Ki_angle,
    Kd_angle,
    DIRECT
);


PID velocityPID(
    &measured_velocity,
    &desired_pitch,
    &desired_velocity,
    Kp_velocity,
    Ki_velocity,
    Kd_velocity,
    DIRECT
);



void balance_init()
{

    anglePID.SetTunings(
        Kp_angle,
        Ki_angle,
        Kd_angle
    );

    velocityPID.SetTunings(
        Kp_velocity,
        Ki_velocity,
        Kd_velocity
    );


    anglePID.SetMode(AUTOMATIC);
    anglePID.SetSampleTime(10);
    anglePID.SetOutputLimits(
        -angle_limit,
        angle_limit
    );


    velocityPID.SetMode(AUTOMATIC);
    velocityPID.SetSampleTime(100);
    velocityPID.SetOutputLimits(
        -velocity_limit,
        velocity_limit
    );


    Serial.println("[BALANCE READY]");
    Serial.println("Commands:");
    Serial.println("AP[value] angle Kp");
    Serial.println("AI[value] angle Ki");
    Serial.println("AD[value] angle Kd");
    Serial.println("VP[value] velocity Kp");
    Serial.println("VI[value] velocity Ki");
    Serial.println("VD[value] velocity Kd");
}



void balance_serial()
{
    if(!Serial.available())
        return;


    String command = Serial.readStringUntil('\n');
    command.trim();


    if(command.length() < 3)
        return;


    char loopType = command.charAt(0);
    char gainType = command.charAt(1);

    float value = command.substring(2).toFloat();



    if(loopType == 'A')
    {
        if(gainType == 'P')
            Kp_angle = value;

        else if(gainType == 'I')
            Ki_angle = value;

        else if(gainType == 'D')
            Kd_angle = value;


        anglePID.SetTunings(
            Kp_angle,
            Ki_angle,
            Kd_angle
        );
    }



    else if(loopType == 'V')
    {
        if(gainType == 'P')
            Kp_velocity = value;

        else if(gainType == 'I')
            Ki_velocity = value;

        else if(gainType == 'D')
            Kd_velocity = value;


        velocityPID.SetTunings(
            Kp_velocity,
            Ki_velocity,
            Kd_velocity
        );
    }


    // reset PID states after gain changes
    anglePID.SetMode(MANUAL);
    velocityPID.SetMode(MANUAL);

    anglePID.SetMode(AUTOMATIC);
    velocityPID.SetMode(AUTOMATIC);



    Serial.println("[PID UPDATE]");

    Serial.print("Angle PID: ");
    Serial.print(Kp_angle);
    Serial.print(" ");
    Serial.print(Ki_angle);
    Serial.print(" ");
    Serial.println(Kd_angle);


    Serial.print("Velocity PID: ");
    Serial.print(Kp_velocity);
    Serial.print(" ");
    Serial.print(Ki_velocity);
    Serial.print(" ");
    Serial.println(Kd_velocity);
}




float balance_update(
    float robot_pitch,
    float wheel_velocity,
    float joystick_velocity
)
{

    pitch = robot_pitch;
    measured_velocity = wheel_velocity;

    desired_velocity = joystick_velocity;


    // 10Hz velocity loop
    velocityPID.Compute();


    // 100Hz angle loop
    anglePID.Compute();


    return angle_output;
}