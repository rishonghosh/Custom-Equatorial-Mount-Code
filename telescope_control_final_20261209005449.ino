#include <math.h>

// LX200 Protocol Implementation for Stellarium Telescope Control

// Simulation mode - Set to 1 to test the math, 0 for real motors
#define SIMULATION_MODE 0

int motor_id = 1;
int direction = 1;
int dirPin;
int stepPin;
int mode = 0;
float Hour_angle_deg_c;
float Hour_angle_deg_f;
float LST;

// Current position (updated after each GoTo)
float current_RA_hrs = 2.5;
float current_dec_deg = 89;

// Target position (set by Stellarium)
float target_RA_hrs = 2.5;
float target_dec_deg = 89;

const int ENABLE_PIN = 8;

void setup() {
  Serial.begin(9600);  // LX200 uses 9600 baud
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
  
  if (direction == 1) {
    digitalWrite(dirPin, HIGH);
  } else if (direction == -1) {
    digitalWrite(dirPin, LOW);
  } 
  digitalWrite(ENABLE_PIN, LOW);
  
  AltAz(2026, 6, 14, 9, 23, current_RA_hrs, target_RA_hrs);
}

float latitude_deg = 33.8;
float longitude_deg = -100.63;
float latitude = (latitude_deg) * (M_PI / 180.0);
float longitude = (longitude_deg) * (M_PI / 180.0);

void AltAz(int year, int month, int day, int hour, int minute, float current_RA_hrs, float target_RA_hrs) {
  int hour_UTC = hour + 5;
  int day_UTC = day;
  int month_UTC = month;
  int year_UTC = year;
  if (hour_UTC >= 24) {
    hour_UTC = hour_UTC - 24;
    day_UTC = day_UTC + 1;
  }
  if (month_UTC <= 2) {
    year_UTC = year_UTC - 1;
    month_UTC = month_UTC + 12;
  } 
  float A = floor(year_UTC / 100);
  float B = 2 - A + floor(A / 4);
  long JD = floor(365.25 * (year_UTC + 4716)) + floor(30.6001 * (month_UTC + 1)) + day_UTC + B - 1524.5;
  
  JD = JD + (hour_UTC + minute / 60) / 24;

  long D = JD - 2451545.0;
  long GMST = 18.697374558 + 24.06570982441908 * D;
  GMST = fmod(GMST, 24);
  LST = GMST + (longitude_deg / 15);
  LST = fmod(LST, 24);
  if (LST < 0) {
    LST = LST + 24;
  }
  
  Hour_angle_deg_c = -1 * (LST - current_RA_hrs) * 15;
  Hour_angle_deg_f = -1 * (LST - target_RA_hrs) * 15;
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

// Convert RA hours to HH:MM:SS format (LX200 style)
String raToHMS(float ra_hrs) {
  int hours = (int)ra_hrs;
  float minutes_decimal = (ra_hrs - hours) * 60;
  int minutes = (int)minutes_decimal;
  int seconds = (int)round((minutes_decimal - minutes) * 60);
  if (seconds == 60) { seconds = 0; minutes++; }
  if (minutes == 60) { minutes = 0; hours++; }

  char buffer[10];
  sprintf(buffer, "%02d:%02d:%02d", hours, minutes, seconds);
  return String(buffer);
}

// Convert Dec degrees to sDD:MM:SS format 
String decToDMS(float dec_deg) {
  char sign = (dec_deg >= 0) ? '+' : '-';
  float abs_dec = fabs(dec_deg);

  int degrees = (int)abs_dec;
  float minutes_decimal = (abs_dec - degrees) * 60;
  int minutes = (int)minutes_decimal;
  int seconds = (int)round((minutes_decimal - minutes) * 60);
  if (seconds == 60) { seconds = 0; minutes++; }
  if (minutes == 60) { minutes = 0; degrees++; }

  char buffer[10];
  sprintf(buffer, "%c%02d:%02d:%02d", sign, degrees, minutes, seconds);
  return String(buffer);
}

// Parse RA from HH:MM:SS format to hours
float parseRA(String raString) {
  int colonPos1 = raString.indexOf(':');
  int colonPos2 = raString.indexOf(':', colonPos1 + 1);
  
  int hours = raString.substring(0, colonPos1).toInt();
  int minutes = raString.substring(colonPos1 + 1, colonPos2).toInt();
  float seconds = raString.substring(colonPos2 + 1).toFloat();
  
  return hours + (minutes / 60.0) + (seconds / 3600.0);
}

// Parse Dec from sDD:MM:SS format to degrees
float parseDec(String decString) {
  char sign = decString[0];
  int colonPos1 = decString.indexOf(':');
  int colonPos2 = decString.indexOf(':', colonPos1 + 1);
  
  int degrees = decString.substring(1, colonPos1).toInt();
  int minutes = decString.substring(colonPos1 + 1, colonPos2).toInt();
  float seconds = decString.substring(colonPos2 + 1).toFloat();
  
  float result = degrees + (minutes / 60.0) + (seconds / 3600.0);
  return (sign == '+') ? result : -result;
}

// Handle the LX200 commands from Stellarium
void handleLX200Command(String command) {
  if (command == ":GR#") {
    // Get RA
    Serial.print(raToHMS(current_RA_hrs));
    Serial.print("#");
  }
  else if (command == ":GD#") {
    // Get Dec
    Serial.print(decToDMS(current_dec_deg));
    Serial.print("#");
  }
  else if (command.startsWith(":Sr")) {
    // Set RA - format: :Sr<HH:MM:SS>#
    int colonPos = command.indexOf('#', 3);
    String raString = command.substring(3, colonPos);
    target_RA_hrs = parseRA(raString);
    Serial.print("1");  // Acknowledge
  }
  else if (command.startsWith(":Sd")) {
    // Set Dec - format: :Sd<sDD:MM:SS>#
    int colonPos = command.indexOf('#', 3);
    String decString = command.substring(3, colonPos);
    target_dec_deg = parseDec(decString);
    Serial.print("1");  // Acknowledge
  }
  else if (command == ":MS#") {
    // Slew to target (this triggers the GoTo in LX200)
    AltAz(2026, 6, 14, 9, 23, current_RA_hrs, target_RA_hrs);
    GoTo(target_RA_hrs, target_dec_deg);
    Serial.print("0");  // 0 = slew started
  }
  else if (command == ":Mn#") {
    // Move North 
    Serial.print("0");  // Acknowledge command
  }
  else if (command == ":Me#") {
    // Move East
    Serial.print("0");  // Acknowledge command
  }
  else if (command == ":Mw#") {
    // Move West
    Serial.print("0");  // Acknowledge
  }
  else if (command == ":Q#") {
    // Halt all current slewing
    Serial.print("");  // No response
  }
  else if (command == ":K#") {
    // Echo command for connection test
    Serial.print("#");
  }
  else {
    // Unknown command
    Serial.print("?");
  }
}

void GoTo(float target_RA_hrs, float target_dec_deg) {
  float current_RA_deg = current_RA_hrs * 15;  
  float current_dec = (current_dec_deg) * (M_PI / 180.0);
  float target_dec = (target_dec_deg) * (M_PI / 180.0);
  float target_RA_deg = target_RA_hrs * 15;
  float delta_ra = current_RA_deg - target_RA_deg;
  float delta_dec = current_dec_deg - target_dec_deg;

  // Normalize Hour_angle_deg_c to (-180, 180) range
  while (Hour_angle_deg_c > 180) {
    Hour_angle_deg_c = Hour_angle_deg_c - 360;
  }
  while (Hour_angle_deg_c < -180) {
    Hour_angle_deg_c = Hour_angle_deg_c + 360;
  }
  
  float Hour_angle_c = (Hour_angle_deg_c) * (M_PI / 180.0);
  float altitude_current = asin(sin(latitude) * sin(current_dec) + cos(latitude) * cos(current_dec) * cos(Hour_angle_c));
  
  float az_current = acos((sin(current_dec) - sin(altitude_current) * sin(latitude)) / (cos(altitude_current) * cos(latitude)));
  if (Hour_angle_deg_c < 0) {
    az_current = -az_current;
  }

  // Normalize Hour_angle_deg_f to (-180, 180) range
  while (Hour_angle_deg_f > 180) {
    Hour_angle_deg_f = Hour_angle_deg_f - 360;
  }
  while (Hour_angle_deg_f < -180) {
    Hour_angle_deg_f = Hour_angle_deg_f + 360;
  }
  
  float Hour_angle_f = (Hour_angle_deg_f) * (M_PI / 180.0);
  float altitude_target = asin(sin(latitude) * sin(target_dec) + cos(latitude) * cos(target_dec) * cos(Hour_angle_f));
  
  float az_target = acos((sin(target_dec) - sin(altitude_target) * sin(latitude)) / (cos(altitude_target) * cos(latitude)));
  if (Hour_angle_deg_f < 0) {
    az_target = -az_target;
  }
  
  // RA movement
  motor_id = 1;
  updateMotorPins();
  
  int RA_direction = 0;
  
  if (target_RA_hrs > current_RA_hrs) {
    delta_ra = target_RA_deg - current_RA_deg;
    if (delta_ra < 180) {  
      direction = -1;
      RA_direction = -1;
      updateDirection();
    } 
    else if (delta_ra > 180) {
      direction = 1;
      RA_direction = 1;
      updateDirection();
      delta_ra = 360 - delta_ra;  
    }
  } 
  else if (current_RA_hrs > target_RA_hrs) {
    delta_ra = current_RA_deg - target_RA_deg;
    if (delta_ra < 180) {  
      direction = 1;
      RA_direction = 1;
      updateDirection();
    } 
    else if (delta_ra > 180) {
      direction = -1;
      RA_direction = -1;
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

  #if SIMULATION_MODE == 1
    (void)0;
  #else
    for (long n = 1; n <= RA_steps; n++) {
      digitalWrite(stepPin, HIGH);
      delayMicroseconds(10);
      digitalWrite(stepPin, LOW);
      delay(1);  
    }
  #endif

  //  Declination movement
  motor_id = 2;
  updateMotorPins();
  
  int Dec_direction = 0;
  
  if (target_dec_deg > current_dec_deg) {
    delta_dec = target_dec_deg - current_dec_deg;
    if (0 < Hour_angle_deg_c && Hour_angle_deg_c < 180) {  
      direction = 1;
      Dec_direction = 1;
      updateDirection();
    } 
    else if (-180 < Hour_angle_deg_c && Hour_angle_deg_c < 0) { 
      direction = -1;
      Dec_direction = -1;
      updateDirection();
    }
  }
  else if (current_dec_deg > target_dec_deg) {
    delta_dec = current_dec_deg - target_dec_deg;
    if (0 < Hour_angle_deg_c && Hour_angle_deg_c < 180) {  
      direction = -1;
      Dec_direction = -1;
      updateDirection();
    } 
    else if (-180 < Hour_angle_deg_c && Hour_angle_deg_c < 0) { 
      direction = 1;
      Dec_direction = 1;
      updateDirection();
    }    
  }

  #if SIMULATION_MODE == 1
    (void)0;
  #else
    for (long n = 1; n <= dec_steps; n++) {
      digitalWrite(stepPin, HIGH);
      delayMicroseconds(10);
      digitalWrite(stepPin, LOW);
      delay(1);  
    }
  #endif

  // Simulation mode: calculating final position to match the desired position (checks if the code runs correctly)
  #if SIMULATION_MODE == 1
    
    float RA_movement_deg = (RA_steps / 160000.0) * 360.0;
    float RA_movement_hrs = RA_movement_deg / 15.0;
    
    float simulated_RA = current_RA_hrs;
    if (RA_direction == -1) {
      simulated_RA += RA_movement_hrs;
    } else if (RA_direction == 1) {
      simulated_RA -= RA_movement_hrs;
    }
    
    while (simulated_RA < 0) simulated_RA += 24;
    while (simulated_RA >= 24) simulated_RA -= 24;
    
    float Dec_movement_deg = (dec_steps / 160000.0) * 360.0;
    
    float simulated_Dec = current_dec_deg;
    if (Dec_direction == -1) {
      simulated_Dec -= Dec_movement_deg;
    } else if (Dec_direction == 1) {
      simulated_Dec += Dec_movement_deg;
    }
    
    if (simulated_Dec < -90) simulated_Dec = -90;
    if (simulated_Dec > 90) simulated_Dec = 90;
    
    current_RA_hrs = simulated_RA;
    current_dec_deg = simulated_Dec;
    
  #else
    current_RA_hrs = target_RA_hrs;
    current_dec_deg = target_dec_deg;
  #endif
  
  motor_id = 1;
  updateMotorPins();
}

void loop() {
  if (Serial.available()) {
    String command = Serial.readStringUntil('#');
    if (!command.startsWith(":")) return;  // ignore sync bytes / line endings / garbage
    command += "#";
    handleLX200Command(command);
  }
}
