///////////////////////////////////////////////////////////////////////////////////////
//Terms of use
///////////////////////////////////////////////////////////////////////////////////////
//THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
//IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
//FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
//AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
//LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
//OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
//THE SOFTWARE.
///////////////////////////////////////////////////////////////////////////////////////
//Safety note
///////////////////////////////////////////////////////////////////////////////////////
//Always remove the propellers and stay away from the motors unless you 
//are 100% certain of what you are doing.
///////////////////////////////////////////////////////////////////////////////////////

#include <Wire.h>                          //Include the Wire.h library so we can communicate with the gyro.
#include <EEPROM.h>                        //Include the EEPROM.h library so we can store information onto the EEPROM

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Constants & Timing definitions
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
#define LOOP_PERIOD_US            4000     // 250 Hz loop frequency (4000 microseconds)
#define GYRO_LSB_PER_DPS          65.5     // Sensitivity for MPU-6050 configured at +/- 500 deg/s
#define GYRO_ANGLE_FACTOR         (LOOP_PERIOD_US / 1000000.0 / GYRO_LSB_PER_DPS)  // 0.0000610687: traveled angle per loop iteration
#define GYRO_ANGLE_FACTOR_RAD     (GYRO_ANGLE_FACTOR * 3.14159265 / 180.0)         // 0.0000010658: for yaw transfer calculation (radians)
#define RECEIVER_TIMEOUT_US       100000UL // 100 ms threshold for radio signal loss detection
#define PID_I_THROTTLE_MIN        1100     // Minimum throttle required to enable integral accumulation
#define FAILSAFE_DESCENT_STEP_US  1        // Throttle decrement step during failsafe descent
#define FAILSAFE_LOOPS_PER_STEP   4        // Number of loops (4 * 4ms = 16ms) per descent step (~62.5 us/s)

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//PID gain and limit settings
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
float pid_p_gain_roll = 1.0;               //Gain setting for the roll P-controller
float pid_i_gain_roll = 0.01;              //Gain setting for the roll I-controller
float pid_d_gain_roll = 12.0;              //Gain setting for the roll D-controller
int pid_max_roll = 400;                    //Maximum output of the PID-controller (+/-)

float pid_p_gain_pitch = pid_p_gain_roll;  //Gain setting for the pitch P-controller.
float pid_i_gain_pitch = pid_i_gain_roll;  //Gain setting for the pitch I-controller.
float pid_d_gain_pitch = pid_d_gain_roll;  //Gain setting for the pitch D-controller.
int pid_max_pitch = pid_max_roll;          //Maximum output of the PID-controller (+/-)

float pid_p_gain_yaw = 4.0;                //Gain setting for the yaw P-controller.
float pid_i_gain_yaw = 0.02;               //Gain setting for the yaw I-controller.
float pid_d_gain_yaw = 0.0;                //Gain setting for the yaw D-controller.
int pid_max_yaw = 400;                     //Maximum output of the PID-controller (+/-)

boolean auto_level = true;                 //Auto level on (true) or off (false)

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Declaring global variables
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
byte last_channel_1, last_channel_2, last_channel_3, last_channel_4;
byte eeprom_data[36];
byte highByte, lowByte;
int receiver_input_channel_1, receiver_input_channel_2, receiver_input_channel_3, receiver_input_channel_4;
int counter_channel_1, counter_channel_2, counter_channel_3, counter_channel_4, loop_counter;
int esc_1, esc_2, esc_3, esc_4;
int throttle, battery_voltage;
int cal_int, start, gyro_address;

// Receiver input variables written by ISR
volatile int receiver_input[5];
volatile unsigned long receiver_last_edge_us = 0;

// Failsafe state variables
boolean failsafe_active = false;
int failsafe_throttle = 1500;
byte failsafe_loop_counter = 0;

int temperature;
int acc_axis[4], gyro_axis[4];
float roll_level_adjust, pitch_level_adjust;

long acc_x, acc_y, acc_z, acc_total_vector;
unsigned long timer_channel_1, timer_channel_2, timer_channel_3, timer_channel_4, esc_timer, esc_loop_timer;
unsigned long timer_1, timer_2, timer_3, timer_4, current_time;
unsigned long loop_timer;
double gyro_pitch, gyro_roll, gyro_yaw;
double gyro_axis_cal[4];
float pid_error_temp;

// PID state variables (using Derivative on Measurement)
float pid_i_mem_roll, pid_roll_setpoint, gyro_roll_input, pid_output_roll, pid_last_roll_d_input;
float pid_i_mem_pitch, pid_pitch_setpoint, gyro_pitch_input, pid_output_pitch, pid_last_pitch_d_input;
float pid_i_mem_yaw, pid_yaw_setpoint, gyro_yaw_input, pid_output_yaw, pid_last_yaw_d_input;

float angle_roll_acc, angle_pitch_acc, angle_pitch, angle_roll;
boolean gyro_angles_set;

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Setup routine
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void setup(){
  //Copy the EEPROM data for fast access data.
  for(start = 0; start <= 35; start++)eeprom_data[start] = EEPROM.read(start);
  start = 0;                                                                //Set start back to zero.
  gyro_address = eeprom_data[32];                                           //Store the gyro address in the variable.

  Wire.begin();                                                             //Start the I2C as master.
  TWBR = 12;                                                                //Set the I2C clock speed to 400kHz.
  Wire.setWireTimeout(3000, true);                                          //Enable Wire timeout to prevent I2C bus lockup.

  //Arduino (Atmega) pins default to inputs, so they don't need to be explicitly declared as inputs.
  DDRD |= B11110000;                                                        //Configure digital port 4, 5, 6 and 7 as output.
  DDRB |= B00110000;                                                        //Configure digital port 12 and 13 as output.

  //Use the led on the Arduino for startup indication.
  digitalWrite(12,HIGH);                                                    //Turn on the warning led.

  //Check the EEPROM signature to make sure that the setup program was executed.
  while(eeprom_data[33] != 'J' || eeprom_data[34] != 'M' || eeprom_data[35] != 'B'){
    digitalWrite(12, HIGH);
    delay(200);
    digitalWrite(12, LOW);
    delay(200);
  }

  //The flight controller strictly requires the MPU-6050 (eeprom_data[31] == 1).
  //If setup was completed without MPU-6050, halt safely with warning LED flashing.
  if(eeprom_data[31] != 1){
    while(1){
      digitalWrite(12, HIGH);
      delay(100);
      digitalWrite(12, LOW);
      delay(100);
    }
  }

  set_gyro_registers();                                                     //Set the specific gyro registers.

  for (cal_int = 0; cal_int < 1250 ; cal_int ++){                           //Wait 5 seconds before continuing.
    PORTD |= B11110000;                                                     //Set digital port 4, 5, 6 and 7 high.
    delayMicroseconds(1000);                                                //Wait 1000us.
    PORTD &= B00001111;                                                     //Set digital port 4, 5, 6 and 7 low.
    delayMicroseconds(3000);                                                //Wait 3000us.
  }

  //Let's take multiple gyro data samples so we can determine the average gyro offset (calibration).
  for (cal_int = 0; cal_int < 2000 ; cal_int ++){                           //Take 2000 readings for calibration.
    if(cal_int % 15 == 0)digitalWrite(12, !digitalRead(12));                //Change the led status to indicate calibration.
    gyro_signalen();                                                        //Read the gyro output.
    gyro_axis_cal[1] += gyro_axis[1];                                       //Add roll value to gyro_roll_cal.
    gyro_axis_cal[2] += gyro_axis[2];                                       //Add pitch value to gyro_pitch_cal.
    gyro_axis_cal[3] += gyro_axis[3];                                       //Add yaw value to gyro_yaw_cal.
    //We don't want the esc's to be beeping annoyingly. So let's give them a 1000us puls while calibrating the gyro.
    PORTD |= B11110000;                                                     //Set digital port 4, 5, 6 and 7 high.
    delayMicroseconds(1000);                                                //Wait 1000us.
    PORTD &= B00001111;                                                     //Set digital port 4, 5, 6 and 7 low.
    delay(3);                                                               //Wait 3 milliseconds before the next loop.
  }
  //Now that we have 2000 measures, we need to divide by 2000 to get the average gyro offset.
  gyro_axis_cal[1] /= 2000;                                                 //Divide the roll total by 2000.
  gyro_axis_cal[2] /= 2000;                                                 //Divide the pitch total by 2000.
  gyro_axis_cal[3] /= 2000;                                                 //Divide the yaw total by 2000.

  PCICR |= (1 << PCIE0);                                                    //Set PCIE0 to enable PCMSK0 scan.
  PCMSK0 |= (1 << PCINT0);                                                  //Set PCINT0 (digital input 8) to trigger an interrupt on state change.
  PCMSK0 |= (1 << PCINT1);                                                  //Set PCINT1 (digital input 9) to trigger an interrupt on state change.
  PCMSK0 |= (1 << PCINT2);                                                  //Set PCINT2 (digital input 10) to trigger an interrupt on state change.
  PCMSK0 |= (1 << PCINT3);                                                  //Set PCINT3 (digital input 11) to trigger an interrupt on state change.

  //Wait until the receiver is active and the throttle is set to the lower position.
  while(receiver_input_channel_3 < 990 || receiver_input_channel_3 > 1020 || receiver_input_channel_4 < 1400){
    receiver_input_channel_3 = convert_receiver_channel(3);                 //Convert receiver signals for throttle to standard 1000 - 2000us
    receiver_input_channel_4 = convert_receiver_channel(4);                 //Convert receiver signals for yaw to standard 1000 - 2000us
    start ++;                                                               //While waiting increment start with every loop.
    PORTD |= B11110000;                                                     //Set digital port 4, 5, 6 and 7 high.
    delayMicroseconds(1000);                                                //Wait 1000us.
    PORTD &= B00001111;                                                     //Set digital port 4, 5, 6 and 7 low.
    delay(3);                                                               //Wait 3 milliseconds before the next loop.
    if(start == 125){                                                       //Every 125 loops (500ms).
      digitalWrite(12, !digitalRead(12));                                   //Change the led status.
      start = 0;                                                            //Start again at 0.
    }
  }
  start = 0;                                                                //Set start back to 0.

  //Load the battery voltage to the battery_voltage variable.
  //65 is the voltage compensation for the diode. 12.6V equals ~5V @ Analog 0.
  battery_voltage = (analogRead(0) + 65) * 1.2317;

  receiver_last_edge_us = micros();                                         //Initialize receiver timestamp.
  loop_timer = micros();                                                    //Set the timer for the next loop.

  //When everything is done, turn off the led.
  digitalWrite(12,LOW);                                                     //Turn off the warning led.
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Main program loop
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void loop(){

  //Check receiver failsafe status (safe copy of ISR timestamp)
  unsigned long last_rc_edge;
  noInterrupts();
  last_rc_edge = receiver_last_edge_us;
  interrupts();

  if(micros() - last_rc_edge > RECEIVER_TIMEOUT_US){
    if(start == 2){
      if(!failsafe_active){
        failsafe_active = true;
        failsafe_throttle = receiver_input_channel_3;
        if(failsafe_throttle > 1500) failsafe_throttle = 1500;              //Cap start descent throttle to 1500us
        failsafe_loop_counter = 0;
      }
    }
  } else {
    if(failsafe_active){
      failsafe_active = false;                                              //Signal recovered before full descent/disarm
    }
  }

  //Execute failsafe behavior if active
  if(failsafe_active){
    digitalWrite(12, HIGH);                                                 //Turn warning LED on during failsafe
    receiver_input_channel_1 = 1500;                                        //Neutral roll
    receiver_input_channel_2 = 1500;                                        //Neutral pitch
    receiver_input_channel_4 = 1500;                                        //Neutral yaw

    failsafe_loop_counter++;
    if(failsafe_loop_counter >= FAILSAFE_LOOPS_PER_STEP){
      failsafe_loop_counter = 0;
      if(failsafe_throttle > 1100) failsafe_throttle -= FAILSAFE_DESCENT_STEP_US;
      else {
        start = 0;                                                          //Disarm motors safely on touchdown
        failsafe_active = false;
      }
    }
    receiver_input_channel_3 = failsafe_throttle;
  }

  //65.5 = 1 deg/sec (check the datasheet of the MPU-6050 for more information).
  gyro_roll_input = (gyro_roll_input * 0.7) + ((gyro_roll / GYRO_LSB_PER_DPS) * 0.3);   //Gyro pid input is deg/sec.
  gyro_pitch_input = (gyro_pitch_input * 0.7) + ((gyro_pitch / GYRO_LSB_PER_DPS) * 0.3);//Gyro pid input is deg/sec.
  gyro_yaw_input = (gyro_yaw_input * 0.7) + ((gyro_yaw / GYRO_LSB_PER_DPS) * 0.3);      //Gyro pid input is deg/sec.

  //Gyro angle calculations
  angle_pitch += gyro_pitch * GYRO_ANGLE_FACTOR;                            //Calculate traveled pitch angle and add to angle_pitch variable.
  angle_roll += gyro_roll * GYRO_ANGLE_FACTOR;                              //Calculate traveled roll angle and add to angle_roll variable.

  //Arduino sin function is in radians: gyro_yaw * GYRO_ANGLE_FACTOR_RAD
  angle_pitch -= angle_roll * sin(gyro_yaw * GYRO_ANGLE_FACTOR_RAD);        //If IMU has yawed transfer roll angle to pitch angle.
  angle_roll += angle_pitch * sin(gyro_yaw * GYRO_ANGLE_FACTOR_RAD);        //If IMU has yawed transfer pitch angle to roll angle.

  //Accelerometer angle calculations
  acc_total_vector = sqrt((acc_x*acc_x)+(acc_y*acc_y)+(acc_z*acc_z));       //Calculate the total accelerometer vector.
  
  if(abs(acc_y) < acc_total_vector){                                        //Prevent the asin function to produce a NaN
    angle_pitch_acc = asin((float)acc_y/acc_total_vector)* 57.296;          //Calculate the pitch angle.
  }
  if(abs(acc_x) < acc_total_vector){                                        //Prevent the asin function to produce a NaN
    angle_roll_acc = asin((float)acc_x/acc_total_vector)* -57.296;          //Calculate the roll angle.
  }
  
  angle_pitch = angle_pitch * 0.9996 + angle_pitch_acc * 0.0004;            //Correct drift of gyro pitch angle with accelerometer.
  angle_roll = angle_roll * 0.9996 + angle_roll_acc * 0.0004;               //Correct drift of gyro roll angle with accelerometer.

  pitch_level_adjust = angle_pitch * 15;                                    //Calculate the pitch angle correction
  roll_level_adjust = angle_roll * 15;                                      //Calculate the roll angle correction

  if(!auto_level){                                                          //If the quadcopter is not in auto-level mode
    pitch_level_adjust = 0;                                                 //Set the pitch angle correction to zero.
    roll_level_adjust = 0;                                                  //Set the roll angle correction to zero.
  }

  //For starting the motors: throttle low and yaw left (step 1).
  //Prevent arming if failsafe is active or signal is lost.
  if(receiver_input_channel_3 < 1050 && receiver_input_channel_4 < 1050 && !failsafe_active && (micros() - last_rc_edge <= RECEIVER_TIMEOUT_US)){
    start = 1;
  }
  
  //When yaw stick is back in the center position start the motors (step 2).
  if(start == 1 && receiver_input_channel_3 < 1050 && receiver_input_channel_4 > 1450 && !failsafe_active && (micros() - last_rc_edge <= RECEIVER_TIMEOUT_US)){
    start = 2;

    angle_pitch = angle_pitch_acc;                                          //Set gyro pitch angle equal to accelerometer on startup.
    angle_roll = angle_roll_acc;                                            //Set gyro roll angle equal to accelerometer on startup.
    gyro_angles_set = true;                                                 //Set IMU started flag.

    //Reset PID controllers for bumpless start (Derivative on Measurement initializes with current gyro input)
    pid_i_mem_roll = 0;
    pid_last_roll_d_input = gyro_roll_input;
    pid_i_mem_pitch = 0;
    pid_last_pitch_d_input = gyro_pitch_input;
    pid_i_mem_yaw = 0;
    pid_last_yaw_d_input = gyro_yaw_input;
  }
  
  //Stopping the motors: throttle low and yaw right.
  if(start == 2 && receiver_input_channel_3 < 1050 && receiver_input_channel_4 > 1950)start = 0;

  //The PID set point in degrees per second is determined by the roll receiver input.
  pid_roll_setpoint = 0;
  if(receiver_input_channel_1 > 1508)pid_roll_setpoint = receiver_input_channel_1 - 1508;
  else if(receiver_input_channel_1 < 1492)pid_roll_setpoint = receiver_input_channel_1 - 1492;

  pid_roll_setpoint -= roll_level_adjust;                                   //Subtract angle correction from receiver input.
  pid_roll_setpoint /= 3.0;                                                 //Divide by 3 to get roll rate setpoint in deg/s.

  //The PID set point in degrees per second is determined by the pitch receiver input.
  pid_pitch_setpoint = 0;
  if(receiver_input_channel_2 > 1508)pid_pitch_setpoint = receiver_input_channel_2 - 1508;
  else if(receiver_input_channel_2 < 1492)pid_pitch_setpoint = receiver_input_channel_2 - 1492;

  pid_pitch_setpoint -= pitch_level_adjust;                                  //Subtract angle correction from receiver input.
  pid_pitch_setpoint /= 3.0;                                                 //Divide by 3 to get pitch rate setpoint in deg/s.

  //The PID set point in degrees per second is determined by the yaw receiver input.
  pid_yaw_setpoint = 0;
  if(receiver_input_channel_3 > 1050){                                      //Do not yaw when turning off the motors.
    if(receiver_input_channel_4 > 1508)pid_yaw_setpoint = (receiver_input_channel_4 - 1508)/3.0;
    else if(receiver_input_channel_4 < 1492)pid_yaw_setpoint = (receiver_input_channel_4 - 1492)/3.0;
  }
  
  throttle = receiver_input_channel_3;                                      //We need the throttle signal as a base signal.

  calculate_pid();                                                          //Calculate PID output with Derivative on Measurement & Anti-Windup.

  //The battery voltage is needed for compensation.
  //0.09853 = 0.08 * 1.2317.
  battery_voltage = battery_voltage * 0.92 + (analogRead(0) + 65) * 0.09853;

  //Turn on the led if battery voltage is too low (and not failsafe active).
  if(battery_voltage < 1000 && battery_voltage > 600 && !failsafe_active)digitalWrite(12, HIGH);

  if (start == 2){                                                          //The motors are started.
    if (throttle > 1800) throttle = 1800;                                   //We need some room to keep full control at full throttle.
    esc_1 = throttle - pid_output_pitch + pid_output_roll - pid_output_yaw; //Calculate pulse for esc 1 (front-right - CCW)
    esc_2 = throttle + pid_output_pitch + pid_output_roll + pid_output_yaw; //Calculate pulse for esc 2 (rear-right - CW)
    esc_3 = throttle + pid_output_pitch - pid_output_roll - pid_output_yaw; //Calculate pulse for esc 3 (rear-left - CCW)
    esc_4 = throttle - pid_output_pitch - pid_output_roll + pid_output_yaw; //Calculate pulse for esc 4 (front-left - CW)

    if (battery_voltage < 1240 && battery_voltage > 800){                   //Is the battery connected?
      esc_1 += esc_1 * ((1240 - battery_voltage)/(float)3500);              //Compensate esc-1 pulse for voltage drop.
      esc_2 += esc_2 * ((1240 - battery_voltage)/(float)3500);              //Compensate esc-2 pulse for voltage drop.
      esc_3 += esc_3 * ((1240 - battery_voltage)/(float)3500);              //Compensate esc-3 pulse for voltage drop.
      esc_4 += esc_4 * ((1240 - battery_voltage)/(float)3500);              //Compensate esc-4 pulse for voltage drop.
    } 

    if (esc_1 < 1100) esc_1 = 1100;                                         //Keep the motors running.
    if (esc_2 < 1100) esc_2 = 1100;                                         //Keep the motors running.
    if (esc_3 < 1100) esc_3 = 1100;                                         //Keep the motors running.
    if (esc_4 < 1100) esc_4 = 1100;                                         //Keep the motors running.

    if(esc_1 > 2000)esc_1 = 2000;                                           //Limit the esc-1 pulse to 2000us.
    if(esc_2 > 2000)esc_2 = 2000;                                           //Limit the esc-2 pulse to 2000us.
    if(esc_3 > 2000)esc_3 = 2000;                                           //Limit the esc-3 pulse to 2000us.
    if(esc_4 > 2000)esc_4 = 2000;                                           //Limit the esc-4 pulse to 2000us.  
  }
  else{
    esc_1 = 1000;                                                           //If start is not 2 keep a 1000us pulse for esc-1.
    esc_2 = 1000;                                                           //If start is not 2 keep a 1000us pulse for esc-2.
    esc_3 = 1000;                                                           //If start is not 2 keep a 1000us pulse for esc-3.
    esc_4 = 1000;                                                           //If start is not 2 keep a 1000us pulse for esc-4.
  }

  ////////////////////////////////////////////////////////////////////////////////////////////////////
  //Creating the pulses for the ESCs
  ////////////////////////////////////////////////////////////////////////////////////////////////////
  if(micros() - loop_timer > 4050)digitalWrite(12, HIGH);                   //Turn on the LED if the loop time exceeds 4050us.
  
  //The refresh rate is 250Hz. Wait until 4000us have passed.
  while(micros() - loop_timer < 4000);
  loop_timer = micros();                                                    //Set the timer for the next loop.

  PORTD |= B11110000;                                                       //Set digital outputs 4,5,6 and 7 high.
  timer_channel_1 = esc_1 + loop_timer;                                     //Calculate the time of the falling edge of esc-1.
  timer_channel_2 = esc_2 + loop_timer;                                     //Calculate the time of the falling edge of esc-2.
  timer_channel_3 = esc_3 + loop_timer;                                     //Calculate the time of the falling edge of esc-3.
  timer_channel_4 = esc_4 + loop_timer;                                     //Calculate the time of the falling edge of esc-4.
  
  //Read gyro and receiver data while ESC outputs are high
  gyro_signalen();

  while(PORTD >= 16){                                                       //Stay in this loop until output 4,5,6 and 7 are low.
    esc_loop_timer = micros();                                              //Read current time.
    if(timer_channel_1 <= esc_loop_timer)PORTD &= B11101111;                //Set digital output 4 to low if time expired.
    if(timer_channel_2 <= esc_loop_timer)PORTD &= B11011111;                //Set digital output 5 to low if time expired.
    if(timer_channel_3 <= esc_loop_timer)PORTD &= B10111111;                //Set digital output 6 to low if time expired.
    if(timer_channel_4 <= esc_loop_timer)PORTD &= B01111111;                //Set digital output 7 to low if time expired.
  }
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Pin change interrupt for reading RC receiver signals (digital pins 8 to 11)
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
ISR(PCINT0_vect){
  current_time = micros();
  //Channel 1 (Pin 8) =========================================
  if(PINB & B00000001){
    if(last_channel_1 == 0){
      last_channel_1 = 1;
      timer_1 = current_time;
    }
  }
  else if(last_channel_1 == 1){
    last_channel_1 = 0;
    int pulse = current_time - timer_1;
    if(pulse >= 900 && pulse <= 2100){
      receiver_input[1] = pulse;
      receiver_last_edge_us = current_time;
    }
  }
  //Channel 2 (Pin 9) =========================================
  if(PINB & B00000010){
    if(last_channel_2 == 0){
      last_channel_2 = 1;
      timer_2 = current_time;
    }
  }
  else if(last_channel_2 == 1){
    last_channel_2 = 0;
    int pulse = current_time - timer_2;
    if(pulse >= 900 && pulse <= 2100){
      receiver_input[2] = pulse;
      receiver_last_edge_us = current_time;
    }
  }
  //Channel 3 (Pin 10) =========================================
  if(PINB & B00000100){
    if(last_channel_3 == 0){
      last_channel_3 = 1;
      timer_3 = current_time;
    }
  }
  else if(last_channel_3 == 1){
    last_channel_3 = 0;
    int pulse = current_time - timer_3;
    if(pulse >= 900 && pulse <= 2100){
      receiver_input[3] = pulse;
      receiver_last_edge_us = current_time;
    }
  }
  //Channel 4 (Pin 11) =========================================
  if(PINB & B00001000){
    if(last_channel_4 == 0){
      last_channel_4 = 1;
      timer_4 = current_time;
    }
  }
  else if(last_channel_4 == 1){
    last_channel_4 = 0;
    int pulse = current_time - timer_4;
    if(pulse >= 900 && pulse <= 2100){
      receiver_input[4] = pulse;
      receiver_last_edge_us = current_time;
    }
  }
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Subroutine for reading the gyro and converting receiver signals
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void gyro_signalen(){
  if(eeprom_data[31] == 1){
    Wire.beginTransmission(gyro_address);                                   //Start communication with the gyro.
    Wire.write(0x3B);                                                       //Register 0x3B (ACCEL_XOUT_H)
    byte error = Wire.endTransmission();                                    //End transmission and get error status.
    
    byte bytes_rec = Wire.requestFrom(gyro_address, 14);                    //Request 14 bytes from gyro.
    
    //Convert receiver channels while waiting / reading
    receiver_input_channel_1 = convert_receiver_channel(1);                 //Roll
    receiver_input_channel_2 = convert_receiver_channel(2);                 //Pitch
    receiver_input_channel_3 = convert_receiver_channel(3);                 //Throttle
    receiver_input_channel_4 = convert_receiver_channel(4);                 //Yaw
    
    if(error == 0 && bytes_rec == 14){
      acc_axis[1] = Wire.read()<<8|Wire.read();
      acc_axis[2] = Wire.read()<<8|Wire.read();
      acc_axis[3] = Wire.read()<<8|Wire.read();
      temperature = Wire.read()<<8|Wire.read();
      gyro_axis[1] = Wire.read()<<8|Wire.read();
      gyro_axis[2] = Wire.read()<<8|Wire.read();
      gyro_axis[3] = Wire.read()<<8|Wire.read();

      if(cal_int == 2000){
        gyro_axis[1] -= gyro_axis_cal[1];                                   //Compensate after calibration.
        gyro_axis[2] -= gyro_axis_cal[2];
        gyro_axis[3] -= gyro_axis_cal[3];
      }
    } else {
      //Drain any residual bytes in buffer
      while(Wire.available()) Wire.read();
      //Sensor fault during flight: disarm safely and flag error
      if(start == 2){
        start = 0;
        digitalWrite(12, HIGH);
      }
    }
  }

  gyro_roll = gyro_axis[eeprom_data[28] & 0b00000011];                      //Set gyro_roll to correct axis from EEPROM.
  if(eeprom_data[28] & 0b10000000)gyro_roll *= -1;                          //Invert if MSB set.
  gyro_pitch = gyro_axis[eeprom_data[29] & 0b00000011];                     //Set gyro_pitch to correct axis from EEPROM.
  if(eeprom_data[29] & 0b10000000)gyro_pitch *= -1;                         //Invert if MSB set.
  gyro_yaw = gyro_axis[eeprom_data[30] & 0b00000011];                       //Set gyro_yaw to correct axis from EEPROM.
  if(eeprom_data[30] & 0b10000000)gyro_yaw *= -1;                           //Invert if MSB set.

  acc_x = acc_axis[eeprom_data[29] & 0b00000011];                           //Set acc_x to correct axis from EEPROM.
  if(eeprom_data[29] & 0b10000000)acc_x *= -1;                              //Invert if MSB set.
  acc_y = acc_axis[eeprom_data[28] & 0b00000011];                           //Set acc_y to correct axis from EEPROM.
  if(eeprom_data[28] & 0b10000000)acc_y *= -1;                              //Invert if MSB set.
  acc_z = acc_axis[eeprom_data[30] & 0b00000011];                           //Set acc_z to correct axis from EEPROM.
  if(eeprom_data[30] & 0b10000000)acc_z *= -1;                              //Invert if MSB set.
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Subroutine for calculating PID outputs
//Derivative on Measurement: D calculated from gyro rate change (prevents derivative kick on setpoint step)
//Anti-Windup Clamping: Freezes integrator when output is saturated in error direction and stops I on ground
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void calculate_pid(){
  //Roll PID calculations ==============================================
  pid_error_temp = gyro_roll_input - pid_roll_setpoint;

  //Anti-windup: only accumulate if throttle is above minimum (airborne) and output is not saturated in error direction
  if(throttle >= PID_I_THROTTLE_MIN){
    boolean saturated_high = (pid_output_roll >= pid_max_roll && pid_error_temp > 0);
    boolean saturated_low  = (pid_output_roll <= -pid_max_roll && pid_error_temp < 0);
    if(!saturated_high && !saturated_low){
      pid_i_mem_roll += pid_i_gain_roll * pid_error_temp;
      if(pid_i_mem_roll > pid_max_roll) pid_i_mem_roll = pid_max_roll;
      else if(pid_i_mem_roll < -pid_max_roll) pid_i_mem_roll = -pid_max_roll;
    }
  }

  //Derivative on measurement (gyro_roll_input - pid_last_roll_d_input)
  pid_output_roll = pid_p_gain_roll * pid_error_temp + pid_i_mem_roll + pid_d_gain_roll * (gyro_roll_input - pid_last_roll_d_input);
  if(pid_output_roll > pid_max_roll) pid_output_roll = pid_max_roll;
  else if(pid_output_roll < -pid_max_roll) pid_output_roll = -pid_max_roll;
  pid_last_roll_d_input = gyro_roll_input;

  //Pitch PID calculations =============================================
  pid_error_temp = gyro_pitch_input - pid_pitch_setpoint;

  if(throttle >= PID_I_THROTTLE_MIN){
    boolean saturated_high = (pid_output_pitch >= pid_max_pitch && pid_error_temp > 0);
    boolean saturated_low  = (pid_output_pitch <= -pid_max_pitch && pid_error_temp < 0);
    if(!saturated_high && !saturated_low){
      pid_i_mem_pitch += pid_i_gain_pitch * pid_error_temp;
      if(pid_i_mem_pitch > pid_max_pitch) pid_i_mem_pitch = pid_max_pitch;
      else if(pid_i_mem_pitch < -pid_max_pitch) pid_i_mem_pitch = -pid_max_pitch;
    }
  }

  //Derivative on measurement (gyro_pitch_input - pid_last_pitch_d_input)
  pid_output_pitch = pid_p_gain_pitch * pid_error_temp + pid_i_mem_pitch + pid_d_gain_pitch * (gyro_pitch_input - pid_last_pitch_d_input);
  if(pid_output_pitch > pid_max_pitch) pid_output_pitch = pid_max_pitch;
  else if(pid_output_pitch < -pid_max_pitch) pid_output_pitch = -pid_max_pitch;
  pid_last_pitch_d_input = gyro_pitch_input;

  //Yaw PID calculations ===============================================
  pid_error_temp = gyro_yaw_input - pid_yaw_setpoint;

  if(throttle >= PID_I_THROTTLE_MIN){
    boolean saturated_high = (pid_output_yaw >= pid_max_yaw && pid_error_temp > 0);
    boolean saturated_low  = (pid_output_yaw <= -pid_max_yaw && pid_error_temp < 0);
    if(!saturated_high && !saturated_low){
      pid_i_mem_yaw += pid_i_gain_yaw * pid_error_temp;
      if(pid_i_mem_yaw > pid_max_yaw) pid_i_mem_yaw = pid_max_yaw;
      else if(pid_i_mem_yaw < -pid_max_yaw) pid_i_mem_yaw = -pid_max_yaw;
    }
  }

  //Derivative on measurement (gyro_yaw_input - pid_last_yaw_d_input)
  pid_output_yaw = pid_p_gain_yaw * pid_error_temp + pid_i_mem_yaw + pid_d_gain_yaw * (gyro_yaw_input - pid_last_yaw_d_input);
  if(pid_output_yaw > pid_max_yaw) pid_output_yaw = pid_max_yaw;
  else if(pid_output_yaw < -pid_max_yaw) pid_output_yaw = -pid_max_yaw;
  pid_last_yaw_d_input = gyro_yaw_input;
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Convert raw receiver signals to standardized 1000 – 1500 – 2000 us values with atomic read
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
int convert_receiver_channel(byte function){
  byte channel, reverse;
  int low, center, high, actual;
  int difference;

  channel = eeprom_data[function + 23] & 0b00000111;
  if(eeprom_data[function + 23] & 0b10000000)reverse = 1;
  else reverse = 0;

  //Atomic read to prevent 16-bit word tearing on 8-bit AVR
  noInterrupts();
  actual = receiver_input[channel];
  interrupts();

  low = (eeprom_data[channel * 2 + 15] << 8) | eeprom_data[channel * 2 + 14];
  center = (eeprom_data[channel * 2 - 1] << 8) | eeprom_data[channel * 2 - 2];
  high = (eeprom_data[channel * 2 + 7] << 8) | eeprom_data[channel * 2 + 6];

  if(actual < center){
    if(actual < low)actual = low;
    difference = ((long)(center - actual) * (long)500) / (center - low);
    if(reverse == 1)return 1500 + difference;
    else return 1500 - difference;
  }
  else if(actual > center){
    if(actual > high)actual = high;
    difference = ((long)(actual - center) * (long)500) / (high - center);
    if(reverse == 1)return 1500 - difference;
    else return 1500 + difference;
  }
  else return 1500;
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Setup MPU-6050 registers with verified readback
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void set_gyro_registers(){
  if(eeprom_data[31] == 1){
    Wire.beginTransmission(gyro_address);
    Wire.write(0x6B);                                                          //PWR_MGMT_1 register
    Wire.write(0x00);                                                          //Activate gyro
    Wire.endTransmission();

    Wire.beginTransmission(gyro_address);
    Wire.write(0x1B);                                                          //GYRO_CONFIG register
    Wire.write(0x08);                                                          //500 dps full scale range
    Wire.endTransmission();

    Wire.beginTransmission(gyro_address);
    Wire.write(0x1C);                                                          //ACCEL_CONFIG register
    Wire.write(0x10);                                                          //+/- 8g full scale range
    Wire.endTransmission();

    //Perform register readback check with timeout protection
    Wire.beginTransmission(gyro_address);
    Wire.write(0x1B);                                                          //Start reading @ register 0x1B
    Wire.endTransmission();
    
    Wire.requestFrom(gyro_address, 1);
    unsigned long wait_reg = micros();
    while(Wire.available() < 1){
      if(micros() - wait_reg > 5000){                                          //Timeout after 5 ms
        digitalWrite(12, HIGH);
        while(1) delay(10);
      }
    }
    if(Wire.read() != 0x08){                                                   //Check if value is 0x08
      digitalWrite(12, HIGH);
      while(1) delay(10);
    }

    Wire.beginTransmission(gyro_address);
    Wire.write(0x1A);                                                          //CONFIG register
    Wire.write(0x03);                                                          //Set Digital Low Pass Filter to ~43Hz
    Wire.endTransmission();
  }  
}
