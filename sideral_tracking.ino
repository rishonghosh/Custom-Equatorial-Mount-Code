#include <math.h>
// ALSO MAKE CORRECTIONS FOR A STAR'S MOVEMENT INCASE I AM MOVING IN THE CW DIRECTION BECAUSE THEN THE STARS ARE MOVING IN THE OPPOSITE DIRECTION OF THE MOUNT AND I WILL HAVE TO -   
// LESS AND NOT MORE
int motor_id=1;
int direction=1;
int dirPin;
int stepPin;
int mode=0;
float Hour_angle_deg_c;
float Hour_angle_deg_f;
float LST;

// Current position (updated after each GoTo)
float current_RA_hrs=2.5;
float current_dec_deg=89;

const int ENABLE_PIN = 8;

void setup() {
  Serial.begin(115200);
  pinMode(6, OUTPUT);
  pinMode(3, OUTPUT);
  pinMode(5, OUTPUT);
  pinMode(2, OUTPUT);
  pinMode(ENABLE_PIN, OUTPUT);
  
  if (motor_id == 1) {
    dirPin = 5;
    stepPin = 2;
  } 
  else if (motor_id == 2) {
    dirPin = 6;
    stepPin = 3;
  }
  
  if (direction==1){
    digitalWrite(dirPin, HIGH);
  } else if (direction==-1){
    digitalWrite(dirPin, LOW);
  } 
  digitalWrite(ENABLE_PIN, LOW);
  
  
}

float latitude_deg=33.8;
float longitude_deg=-100.63;
float latitude=(latitude_deg)*(M_PI / 180.0);
float longitude=(longitude_deg)* (M_PI / 180.0);

void AltAz(int year, int month, int day, int hour, int minute, float current_RA_hrs, float target_RA_hrs) {
  int hour_UTC = hour + 5;
  int day_UTC = day;
  int month_UTC = month;
  int year_UTC = year;
  if (hour_UTC >= 24){
      hour_UTC = hour_UTC - 24;
      day_UTC = day_UTC + 1;
  }
  if (month_UTC <= 2){
      year_UTC = year_UTC - 1;
      month_UTC = month_UTC + 12;
  } 
  float A = floor(year_UTC / 100);
  float B = 2 - A + floor(A / 4);
  long JD = floor(365.25 * (year_UTC + 4716)) + floor(30.6001 * (month_UTC + 1)) +  day_UTC + B - 1524.5;
  
  JD = JD + (hour_UTC + minute/60) / 24;

  long D = JD - 2451545.0;
  long GMST = 18.697374558 + 24.06570982441908 * D;
  GMST = fmod(GMST, 24);
  LST = GMST + (longitude_deg / 15);
  LST = fmod(LST, 24);
  if (LST < 0){
      LST = LST + 24;
  }
  
  Hour_angle_deg_c=(LST-current_RA_hrs)*15;
  Hour_angle_deg_f=(LST-target_RA_hrs)*15;
}

void updateDirection() {
  if (direction == 1) {
    digitalWrite(dirPin, HIGH);
  } else {
    digitalWrite(dirPin, LOW);
  }
}

void updateMotorPins() {
  if (motor_id == 1) {
    dirPin = 5;
    stepPin = 2;
  } 
  else if (motor_id == 2) {
    dirPin = 6;
    stepPin = 3;
  }
}

void GoTo(float target_RA_hrs, float target_dec_deg) {
  float current_RA_deg = current_RA_hrs * 15;  
  float current_dec = (current_dec_deg) * (M_PI / 180.0);
  float target_dec = (target_dec_deg) * (M_PI / 180.0);
  float target_RA_deg = target_RA_hrs * 15;
  float delta_ra = current_RA_deg - target_RA_deg;
  float delta_dec = current_dec_deg - target_dec_deg;

  if (Hour_angle_deg_c > 180){
      Hour_angle_deg_c = Hour_angle_deg_c - 360;
  }  
  float Hour_angle_c = (Hour_angle_deg_c) * (M_PI / 180.0);
  float altitude_current = asin(sin(latitude)*sin(current_dec)+cos(latitude)*cos(current_dec)*cos(Hour_angle_c));
  
  float az_current = acos((sin(current_dec)-sin(altitude_current)*sin(latitude))/(cos(altitude_current)*cos(latitude)));
  if (Hour_angle_deg_c < 0){
      az_current = -az_current;
  }
  
  if (Hour_angle_deg_f > 180){
      Hour_angle_deg_f = Hour_angle_deg_f - 360;
  }  
  float Hour_angle_f = (Hour_angle_deg_f) * (M_PI / 180.0);
  float altitude_target = asin(sin(latitude)*sin(target_dec)+cos(latitude)*cos(target_dec)*cos(Hour_angle_f));
  
  float az_target = acos((sin(target_dec)-sin(altitude_target)*sin(latitude))/(cos(altitude_target)*cos(latitude)));
  if (Hour_angle_deg_f < 0){
      az_target = -az_target;
  }
  
  motor_id = 1;
  updateMotorPins();
  
  if (target_RA_hrs > current_RA_hrs) {
    delta_ra = target_RA_deg - current_RA_deg;
    if (delta_ra < 180) {  
      direction = -1;
      updateDirection();
    } 
    else if (delta_ra > 180) {
      direction = 1;
      updateDirection();
      delta_ra = 360 - delta_ra;  
    }
  } 
  else if (current_RA_hrs > target_RA_hrs) {
      delta_ra = current_RA_deg - target_RA_deg;
      if (delta_ra < 180) {  
        direction = 1;
        updateDirection();
      } 
      else if (delta_ra > 180) {
        direction = -1;
        updateDirection();
        delta_ra = 360 - delta_ra;  
      }
  } 

  float dec_time = abs(delta_dec) / 2.25;  
  float t; 
  if (direction == -1){
    t = (0.00417 * dec_time + abs(delta_ra)) / 2.24583;  
  }
  else if ( direction ==1){
    t = (abs(delta_ra) - (0.00417 * dec_time)) / 2.24583;
  }
  long RA_steps = 1000 * abs(t);  
  long dec_steps = 1000 * dec_time;

  for (long n = 1; n <= RA_steps; n++) {
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(stepPin, LOW);
    delay(1);  
  }

  motor_id = 2;
  updateMotorPins();
  
  if (target_dec_deg > current_dec_deg) {
    delta_dec = target_dec_deg - current_dec_deg;
    if (0 < Hour_angle_deg_c && Hour_angle_deg_c < 180) {  
      direction = 1;
      updateDirection();
    } 
    else if (-180 < Hour_angle_deg_c && Hour_angle_deg_c < 0) { 
      direction = -1;
      updateDirection();
    }
  }
  else if (current_dec_deg > target_dec_deg) {
    delta_dec = current_dec_deg - target_dec_deg;
    if (0 < Hour_angle_deg_c && Hour_angle_deg_c < 180) {  
      direction = -1;
      updateDirection();
    } 
    else if (-180 < Hour_angle_deg_c && Hour_angle_deg_c < 0) { 
      direction = 1;
      updateDirection();
    }    
  }

  for (long n = 1; n <= dec_steps; n++) {
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(stepPin, LOW);
    delay(1);  
  }
  
  // Update current position for next GoTo
  current_RA_hrs = target_RA_hrs;
  current_dec_deg = target_dec_deg;
  
  motor_id = 1;
  updateMotorPins();
}

void loop() {
  if (Serial.available()) {
    char cmd = Serial.read();
    Serial.print("Command received: ");
    Serial.println(cmd);
    if (cmd == 'g') {
      // Format: g 5.5 -5
      // First number = target RA (hours)
      // Second number = target Dec (degrees)
      float target_RA_hrs = Serial.parseFloat();
      float target_dec_deg = Serial.parseFloat();
      
      // Calculate hour angles for new target
      AltAz(2026, 6, 14, 9, 23, current_RA_hrs, target_RA_hrs);
      
      // Move to target
      GoTo(target_RA_hrs, target_dec_deg);
    }
    
    if (cmd == 's') {
      mode = 0;  // Stop tracking
    }      
    
    if (cmd == 't') {
      mode = 1;  // Start tracking
    }
  }
  
  if (mode == 1) {
    direction = -1;
    updateDirection();
    
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(stepPin, LOW);
    delay(10);  
    
  }
}
