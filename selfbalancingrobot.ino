//Micontroller device is Arduino Nano ATMega328P(Old Bootloader)
#include <Wire.h>//enable I2C Communication and use of MPU6050
#include <I2Cdev.h>
#include "MPU6050_6Axis_MotionApps20.h"

//-----------------------
// Define the pins to use
//-----------------------
constexpr uint8_t IN4{A0};    // Input#1 pin for direction motor A
constexpr uint8_t IN3{A1};    // Input#2 pin for direction motor A
constexpr uint8_t IN2{A2};    // Input#1 pin for direction motor B
constexpr uint8_t IN1{A3};    // Input#2 pin for direction motor B
constexpr uint8_t EN_1{5};   // PWM pin for speed control,EN1
constexpr uint8_t EN_2{6};   // PWM pin for speed control,EN2
constexpr uint8_t INTERRUPT_PIN{2};   // Interrupt pin for MPU6050, A4-SDA, A5-SCL pins connected
//-----------------------
//Declare constants at compile time
//-----------------------
constexpr float K_P{12.75};
constexpr float K_I{70};
constexpr float K_D{0.3};//0.2
constexpr uint8_t MAX_PWM{255};
constexpr uint8_t MAX_ANGLE{90};
constexpr uint8_t BASE_PWM{40};//9V battery
constexpr uint16_t MAX_I_ERROR{400};
constexpr uint16_t FREQ_TIME{100};
constexpr float SAMPLE_TIME{1.0/FREQ_TIME};//period of interrupt corresponding to 100Hz
//* To get offests it was used the example script "IMU_ZERO.ino" from the library MPU6050 by ElectronicCats
// More info at   https://github.com/ElectronicCats/mpu6050/wiki
constexpr int16_t OFFSET_ACCEL_X{-339};
constexpr int16_t OFFSET_ACCEL_Y{637};
constexpr int16_t OFFSET_ACCEL_Z{1153};
constexpr int16_t OFFSET_GYRO_X{163};
constexpr int16_t OFFSET_GYRO_Y{-73};
constexpr int16_t OFFSET_GYRO_Z{31};
constexpr float TARGET_ANGLE{-2.5};
//-----------------------
//Define static variables
//-----------------------
MPU6050 mpu;// instance of sensor to srt
static float error{0.0};
static float prev_error{0.0};
static float sum_error{0.0};
static float pitch{0.0};
static float motor_speed{0.0};
static float pitch_imu{0.0};
/*---MPU6050 Control/Status Variables---*/
bool DMP_ready = false;  // Set true if DMP has data
uint8_t MPU_int_status;   // Holds actual interrupt status byte from MPU
uint8_t dev_status{0};      // Return status after each device operation (0 = success, !0 = error)
uint16_t packet_size{0};    // Expected DMP packet size (default is 42 bytes)
uint8_t FIFOBuffer[42]; // FIFO storage buffer

/*---Orientation/Motion Variables---*/
Quaternion quaternion;   // [w, x, y, z]    Quaternion container
VectorFloat gravity;    // [x, y, z]            Gravity vector
float euler[3];         // [psi, theta, phi]    Euler angle container
float ypr[3];           // [yaw, roll, pitch]   Yaw/Pitch/Roll container and gravity vector

//-----------------------
//Functions
//-----------------------

//use to control trigger of interrupt
void ready_DMP(){
    DMP_ready = true;
}
void setup() {
// Initialize I2C
    Wire.begin();
    Wire.setClock(400000); // 400 kHz I2C, as in DMP6 example
    //Check serial port we are going to read the input of the MPU6050
    Serial.begin(9600);//set baud rate
    while(!Serial){
        delay(10);
    }
    //motor driver pins
    pinMode(EN_1, OUTPUT);
    pinMode(EN_2, OUTPUT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);
    pinMode(LED_BUILTIN, OUTPUT);
    pinMode(INTERRUPT_PIN, INPUT);

    //Initialize sensor
    mpu.initialize();
    Serial.println("MPU6050 has started");
    Serial.print("Accel range set to g of  +-");
    Serial.println(mpu.get_acce_resolution());
    Serial.print("Gyro range set to deg/s of +- ");
    Serial.println(mpu.get_gyro_resolution());
    mpu.setDLPFMode(MPU6050_DLPF_BW_42);
    Serial.print("Filter bandwidth set to 44 Hz ");
    Serial.println("Testing MPU6050 connection...");
    if(!mpu.testConnection()){
        //end point of program infinite loop
        while(true){
            Serial.println("ERROR: MPU6050 No found");
            delay(10);
        }
    }

    //Initializate and configure the DMP
    Serial.println(F("Initializing DMP..."));
    dev_status = mpu.dmpInitialize();
    Serial.print(F("DMP Initialization status: "));
    Serial.println(dev_status);
    //setting offsets
    mpu.setXAccelOffset(OFFSET_ACCEL_X);
    mpu.setYAccelOffset(OFFSET_ACCEL_Y);
    mpu.setZAccelOffset(OFFSET_ACCEL_Z);
    mpu.setXGyroOffset(OFFSET_GYRO_X);
    mpu.setYGyroOffset(OFFSET_GYRO_Y);
    mpu.setZGyroOffset(OFFSET_GYRO_Z);
    Serial.println("MPU6050 Found and offsets set!");

    //setting DMP and interrupt, check FIFO
    if(dev_status == 0){
        Serial.print(F("Setting frequency for DMP..."));
        mpu.setRate(1);//100 Hz
        Serial.println(F("Calibrating MPU6050..."));
        Serial.println(F("Active offsets: "));
        mpu.PrintActiveOffsets();
        mpu.setDMPEnabled(true);
        Serial.println(F("DMP Enabled..."));   //Turning ON DMP
        /*Enable Arduino interrupt detection*/
        Serial.print(F("Enabling interrupt detection (Arduino external interrupt "));
        Serial.print(digitalPinToInterrupt(INTERRUPT_PIN));
        Serial.println(F(")..."));
        attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), ready_DMP , RISING);
        MPU_int_status = mpu.getIntStatus();
        Serial.print("Interrupt DMP status is....");
        Serial.println(MPU_int_status);
        /* Set the DMP Ready flag so the main loop() function knows it is okay to use it */
        Serial.print(F("DMP ready! Waiting for first interrupt, rate taget is..."));
        Serial.print(200 / (1 + mpu.getRate()));  // Display calculated rate
        Serial.println(F(" Hz"));
        Serial.print("Packet Size DMP is....");
        packet_size = mpu.dmpGetFIFOPacketSize();
        Serial.print("Packet size is  ");
        Serial.println(packet_size);
    }else{
        Serial.print(F("DMP Initialization failed (code ")); //Print the error code
        Serial.print(dev_status);
        Serial.println(F(")"));
    }
}

//Using L298N module
void setVelocity(int pwm_pin ,int duty_cycle){
    analogWrite(pwm_pin, duty_cycle);
}
void setBackward(int duty_cycle){
    digitalWrite(IN1,LOW);
    digitalWrite(IN2,HIGH);
    digitalWrite(IN3,LOW);
    digitalWrite(IN4,HIGH);
    setVelocity(EN_1 , duty_cycle);
    setVelocity(EN_2 , duty_cycle);
}
void setForward(int duty_cycle){
    digitalWrite(IN1,HIGH);
    digitalWrite(IN2,LOW);
    digitalWrite(IN3,HIGH);
    digitalWrite(IN4,LOW);
    setVelocity(EN_1 , duty_cycle);
    setVelocity(EN_2 , duty_cycle);
}

static void PIDcontrollerBalance(){
    error = TARGET_ANGLE - pitch_imu;
    //get proportional
    const float proportional_error = K_P * error;
    //get derivative
    const float diff_error = error - prev_error;
    const float derivative_error = K_D * (diff_error / SAMPLE_TIME);
    //get integral
    sum_error += error;
    // Reset sum_error if near balance to avoid windup carryover
    if (abs(error) < 1.5) {  // Small error threshold
        sum_error = 0;
    }
    // the integral error may drift if not constrained
    sum_error = constrain(sum_error, -MAX_I_ERROR, MAX_I_ERROR);
    const float integral_error = K_I * (sum_error * SAMPLE_TIME);
    //Get control signal
    motor_speed = proportional_error + integral_error + derivative_error;
    //save error
    prev_error = error;
}


static void readMPUfromDMP(){
    //Read a packet from FIFO
    if (mpu.dmpGetCurrentFIFOPacket(FIFOBuffer)) { // Get the Latest packet
    /* Display Euler angles in degrees */
    mpu.dmpGetQuaternion(&quaternion, FIFOBuffer);
    mpu.dmpGetGravity(&gravity, &quaternion);
    mpu.dmpGetYawPitchRoll(ypr, &quaternion, &gravity);
    pitch_imu = ypr[2] * RAD_TO_DEG;
    pitch_imu = constrain(pitch_imu, -MAX_ANGLE, MAX_ANGLE);//don't let angle overflow
    } else if (mpu.getFIFOCount() >= 1024) {
    mpu.resetFIFO();
    //Serial.println("FIFO overflow!");
    }
}

//-----------------------
//Main function
//-----------------------

void loop() {
    if (!DMP_ready) return;
    DMP_ready = false;  // Reset flag
    readMPUfromDMP();
    PIDcontrollerBalance();
    // Map to motor speed (90-255), preserving direction intent
    motor_speed = abs(constrain(motor_speed, -MAX_PWM, MAX_PWM));
    if(motor_speed < BASE_PWM){
    motor_speed = BASE_PWM;
    }
    //Direction of motors
    if(error > 0 ){// if falling forward, move forward
        setForward((int)motor_speed);
    }else{
        setBackward((int)motor_speed);
    }
    // Optional for debugging
    // Serial.print("Pitch: ");
    // Serial.print(" | Control: ");
    // Serial.print(motor_speed);
    // Serial.print(" | Error: ");
    // Serial.println(error);

    //Uncomment for save in csv format or display at serial plotter
    Serial.print(pitch_imu);
    Serial.print(",");
    Serial.print(motor_speed);
    Serial.print(",");
    Serial.print(error);
    Serial.println();

}
