#include <Dynamixel2Arduino.h>
#include <vector>
#include <PID_v2.h>

// Define our pins in an array for cleaner code
const int buttonPins[] = { 9, 10, 11, 12 };
const int numButtons = 4;

// Debounce tracking
int buttonStates[numButtons] = { LOW, LOW, LOW, LOW };
int lastButtonStates[numButtons] = { LOW, LOW, LOW, LOW };
unsigned long lastDebounceTimes[numButtons] = { 0, 0, 0, 0 };
const unsigned long debounceDelay = 15;

bool missionStarted = false;

double XYKp = 0.7, XYKi = 0, XYKd = 0.3;
PID_v2 xPID(XYKp, XYKi, XYKd, PID::Direct);
PID_v2 yPID(XYKp, XYKi, XYKd, PID::Direct);

double TKp = 0.01, TKi = 0.01, TKd = 0.5;
PID_v2 tPID(TKp, TKi, TKd, PID::Direct);

// Pin/Serial port definitions for OpenCR board
#define DXL_SERIAL Serial3
#define DEBUG_SERIAL Serial
const int DXL_DIR_PIN = 84;  // OpenCR Board's DIR PIN.

#define RAD_PER_SEC_TO_RPM (60.0 / (2.0 * M_PI))
#define RPM_TO_RAD_PER_SEC (2.0 * M_PI / 60.0)
#define DEG_TO_RAD (M_PI / 180.0)
#define RAD_TO_DEG (180.0 / M_PI)

#include <IMU.h>
cIMU IMU;

float last_yaw = 0.0;
float yaw = 0.0;

uint32_t tTime[3];

// ID of each dynamixel
const uint8_t DXL_FL_ID = 1;
const uint8_t DXL_FR_ID = 4;
const uint8_t DXL_BL_ID = 2;
const uint8_t DXL_BR_ID = 3;
const float DXL_PROTOCOL_VERSION = 2.0;

// Dynamixel controller
Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem;

// Robot physical dimensions
const float l = 0.033;
const float d = 0.0822;
const float a = 0.03;

// Waypoint state machine
struct Waypoint {
  float x;
  float y;
  float yaw;  // Added missing semicolon
};

// --- DYNAMIC ARRAY IMPLEMENTATION ---
std::vector<Waypoint> waypoints;  // Start completely empty

const float XY_TOLERANCE = 0.01f;  // metres
const float YAW_TOLERANCE = 3.0f;  // degrees

int currentWaypointIdx = 0;
bool missionComplete = false;

void applyWaypoint(int idx) {
  xPID.Setpoint(waypoints[idx].x);
  yPID.Setpoint(waypoints[idx].y);
  tPID.Setpoint(waypoints[idx].yaw);
  DEBUG_SERIAL.print(">>> Waypoint ");
  DEBUG_SERIAL.print(idx);
  DEBUG_SERIAL.print("  x=");
  DEBUG_SERIAL.print(waypoints[idx].x);
  DEBUG_SERIAL.print("  y=");
  DEBUG_SERIAL.print(waypoints[idx].y);
  DEBUG_SERIAL.print("  yaw=");
  DEBUG_SERIAL.println(waypoints[idx].yaw);
}

bool updateWaypointStateMachine(float cx, float cy, float cyaw) {
  if (missionComplete || !missionStarted) {
    inverse_kine(0, 0, 0);
    return false;
  }

  float ex = waypoints[currentWaypointIdx].x - cx;
  float ey = waypoints[currentWaypointIdx].y - cy;
  float eyaw = waypoints[currentWaypointIdx].yaw - cyaw;

  // Normalise yaw error to [-180, 180]
  while (eyaw > 180.0f) eyaw -= 360.0f;
  while (eyaw < -180.0f) eyaw += 360.0f;

  bool atTarget = (fabs(ex) < XY_TOLERANCE)
                  && (fabs(ey) < XY_TOLERANCE)
                  && (fabs(eyaw) < YAW_TOLERANCE);

  if (atTarget) {
    DEBUG_SERIAL.print("Reached waypoint ");
    DEBUG_SERIAL.println(currentWaypointIdx);
    currentWaypointIdx++;

    // Check against the dynamic size of the vector
    if (currentWaypointIdx >= waypoints.size()) {
      DEBUG_SERIAL.println("Mission complete.");
      missionComplete = true;
      inverse_kine(0, 0, 0);
      missionStarted = false;  // Reset mission start flag for potential new missions
      waypoints = {
        { 0.00f, 0.00f, 0.0f },
      };  // Clear waypoints after mission completion
      return false;
    }

    applyWaypoint(currentWaypointIdx);
  }

  return true;
}

struct Position {
  float x;
  float y;
};

struct Position odometry_update(float fl_rad_per_sec, float fr_rad_per_sec, float bl_rad_per_sec, float br_rad_per_sec, float yaw) {
  // initialize position
  static float x = 0.0;
  static float y = 0.0;
  static uint32_t last_time = 0;

  uint32_t now = millis();
  float dt = (now - last_time) / 1000.0;  // convert ms to seconds
  last_time = now;

  // dx, dy in meters (a = wheel radius in meters, * dt gives meters)
  float dx = (fl_rad_per_sec + fr_rad_per_sec + bl_rad_per_sec + br_rad_per_sec) * (a / 4.0) * dt;
  float dy = (-fl_rad_per_sec + fr_rad_per_sec + bl_rad_per_sec - br_rad_per_sec) * (a / 4.0) * dt;

  x += dx * cos(radians(yaw)) - dy * sin(radians(yaw));
  y += dx * sin(radians(yaw)) + dy * cos(radians(yaw));

  Position pos;
  pos.x = x;
  pos.y = y;
  return pos;
}

void inverse_kine(float u, float v, float r) {
  float fl_rad_per_sec = 1 / a * (u + v + r * (-d + l));
  float bl_rad_per_sec = 1 / a * (u - v + r * (-d + l));
  float br_rad_per_sec = 1 / a * (u + v + r * (d - l));
  float fr_rad_per_sec = 1 / a * (u - v + r * (d - l));

  float fl_rpm = fl_rad_per_sec * RAD_PER_SEC_TO_RPM;
  float fr_rpm = fr_rad_per_sec * RAD_PER_SEC_TO_RPM;
  float br_rpm = br_rad_per_sec * RAD_PER_SEC_TO_RPM;
  float bl_rpm = bl_rad_per_sec * RAD_PER_SEC_TO_RPM;

  // DEBUG_SERIAL.print("FL:");
  // DEBUG_SERIAL.print(fl_rpm);
  // DEBUG_SERIAL.print(" rpm, FR:");
  // DEBUG_SERIAL.print(fr_rpm);
  // DEBUG_SERIAL.print(" rpm, BL:");
  // DEBUG_SERIAL.print(bl_rpm);
  // DEBUG_SERIAL.print(" rpm, BR:");
  // DEBUG_SERIAL.print(br_rpm);
  // DEBUG_SERIAL.println(" rpm");

  dxl.setGoalVelocity(DXL_FR_ID, fr_rpm, UNIT_RPM);
  dxl.setGoalVelocity(DXL_FL_ID, fl_rpm, UNIT_RPM);
  dxl.setGoalVelocity(DXL_BR_ID, -br_rpm, UNIT_RPM);
  dxl.setGoalVelocity(DXL_BL_ID, -bl_rpm, UNIT_RPM);
}

// Logic to map button index to the correct function
void executeFunction(int buttonNum) {
  static float x = 0;
  static float y = 0;
  static float incremental = 0.3;  // Increment for each button press

  DEBUG_SERIAL.print("Button ");
  DEBUG_SERIAL.print(buttonNum);
  DEBUG_SERIAL.println(" pressed!");

  switch (buttonNum) {
    case 1:
      x += incremental;
      waypoints.push_back({ x, y, 0.0 });
      DEBUG_SERIAL.println("Adj_x");
      break;
    case 2:
      y += incremental;
      waypoints.push_back({ x, y, 0.0 });
      DEBUG_SERIAL.println("Adj_y");
      break;
    case 3:
      incremental *= -1;  // Reverse direction for next press
      DEBUG_SERIAL.println("Toggle");
      break;
    case 4:
      if (waypoints.size() == 0) {
        DEBUG_SERIAL.println("Error: No waypoints to run!");
        break;
      }

      // 1. Stop motors temporarily to be safe
      inverse_kine(0, 0, 0);

      // 2. Print out the full list of waypoints
      DEBUG_SERIAL.println("\n==================================");
      DEBUG_SERIAL.println("        MISSION WAYPOINTS");
      DEBUG_SERIAL.println("==================================");
      for (size_t i = 0; i < waypoints.size(); i++) {
        DEBUG_SERIAL.print(" Waypoint ");
        DEBUG_SERIAL.print(i);
        DEBUG_SERIAL.print("  -->  X: ");
        DEBUG_SERIAL.print(waypoints[i].x, 3);
        DEBUG_SERIAL.print(" | Y: ");
        DEBUG_SERIAL.print(waypoints[i].y, 3);
        DEBUG_SERIAL.print(" | Yaw: ");
        DEBUG_SERIAL.println(waypoints[i].yaw, 1);
      }
      DEBUG_SERIAL.println("==================================");
      DEBUG_SERIAL.println("Pausing for 2 seconds to read...");

      // 3. Halt the entire program for 2 seconds (stops telemetry prints)
      delay(2000);

      // 4. Start the mission normally
      missionStarted = true;
      missionComplete = false;
      currentWaypointIdx = 0;
      applyWaypoint(0);
      DEBUG_SERIAL.println("\n>>> STARTING MISSION! <<<");
      break;
  }
}

void setup() {
  DEBUG_SERIAL.begin(115200);
  DEBUG_SERIAL.println("Starting up...");

  for (int i = 0; i < numButtons; i++) {
    pinMode(buttonPins[i], INPUT_PULLDOWN);
  }

  dxl.begin(1000000);
  dxl.setPortProtocolVersion(DXL_PROTOCOL_VERSION);

  dxl.ping(DXL_FL_ID);
  dxl.torqueOn(DXL_FL_ID);
  dxl.setOperatingMode(DXL_FL_ID, OP_VELOCITY);

  dxl.ping(DXL_FR_ID);
  dxl.torqueOn(DXL_FR_ID);
  dxl.setOperatingMode(DXL_FR_ID, OP_VELOCITY);

  dxl.ping(DXL_BL_ID);
  dxl.torqueOn(DXL_BL_ID);
  dxl.setOperatingMode(DXL_BL_ID, OP_VELOCITY);

  dxl.ping(DXL_BR_ID);
  dxl.torqueOn(DXL_BR_ID);
  dxl.setOperatingMode(DXL_BR_ID, OP_VELOCITY);

  tTime[0] = millis();

  IMU.begin();

  // FIX: Turn on the PIDs and set their limits immediately!
  // We point them at 0,0,0 for now so the robot stays still.
  xPID.Start(0, 0, 0.0);
  xPID.SetOutputLimits(-0.05, 0.05);

  yPID.Start(0, 0, 0.0);
  yPID.SetOutputLimits(-0.05, 0.05);

  tPID.Start(0, 0, 0.0);
  tPID.SetOutputLimits(-3.14 / 9, 3.14 / 9);

  DEBUG_SERIAL.println("Setup Complete. Waiting for waypoints...");
}

void loop() {
  // IMU update at 20 Hz
  if ((millis() - tTime[1]) >= 50) {
    tTime[1] = millis();

    IMU.update();

    float delta_yaw = IMU.rpy[2] - last_yaw;
    if (delta_yaw > 180.0f) delta_yaw -= 360.0f;
    if (delta_yaw < -180.0f) delta_yaw += 360.0f;

    yaw += delta_yaw;
    last_yaw = IMU.rpy[2];
  }

  // Read wheel velocities (BL/BR negated for motor mounting direction)
  float fl_rad_per_sec = dxl.getPresentVelocity(DXL_FL_ID, UNIT_RPM) * RPM_TO_RAD_PER_SEC;
  float fr_rad_per_sec = dxl.getPresentVelocity(DXL_FR_ID, UNIT_RPM) * RPM_TO_RAD_PER_SEC;
  float bl_rad_per_sec = -dxl.getPresentVelocity(DXL_BL_ID, UNIT_RPM) * RPM_TO_RAD_PER_SEC;
  float br_rad_per_sec = -dxl.getPresentVelocity(DXL_BR_ID, UNIT_RPM) * RPM_TO_RAD_PER_SEC;

  // Use accumulated yaw (not raw IMU.rpy[2]) to avoid wrap-around corruption
  Position currentPos = odometry_update(fl_rad_per_sec, fr_rad_per_sec,
                                        bl_rad_per_sec, br_rad_per_sec, yaw);

  // --- TELEMETRY PRINT (10Hz) ---
  static uint32_t last_telemetry_time = 0;
  if (millis() - last_telemetry_time > 100) {
    last_telemetry_time = millis();

    // 1. Print Current Position
    DEBUG_SERIAL.print("Pos [X: ");
    DEBUG_SERIAL.print(currentPos.x, 3);
    DEBUG_SERIAL.print("  Y: ");
    DEBUG_SERIAL.print(currentPos.y, 3);
    DEBUG_SERIAL.print("  Yaw: ");
    DEBUG_SERIAL.print(yaw, 1);
    DEBUG_SERIAL.print("]  --->  ");

    // 2. Print Current Target Waypoint (If active)
    if (missionStarted && !missionComplete && currentWaypointIdx < waypoints.size()) {
      DEBUG_SERIAL.print("Target ");
      DEBUG_SERIAL.print(currentWaypointIdx+1);
      DEBUG_SERIAL.print(" [X: ");
      DEBUG_SERIAL.print(waypoints[currentWaypointIdx].x, 3);
      DEBUG_SERIAL.print("  Y: ");
      DEBUG_SERIAL.print(waypoints[currentWaypointIdx].y, 3);
      DEBUG_SERIAL.print("  Yaw: ");
      DEBUG_SERIAL.print(waypoints[currentWaypointIdx].yaw, 1);
      DEBUG_SERIAL.println("]");
    } else {
      DEBUG_SERIAL.println("Target [IDLE / COMPLETE]");
    }
  }

  if (updateWaypointStateMachine(currentPos.x, currentPos.y, yaw)) {
    // PID outputs are in world frame — rotate into robot body frame
    // before passing to inverse kinematics
    const double ux = xPID.Run(currentPos.x);
    const double uy = yPID.Run(currentPos.y);
    const double w = tPID.Run(yaw);

    float yaw_rad = radians(yaw);
    float u = ux * cos(yaw_rad) + uy * sin(yaw_rad);   // body forward
    float v = -ux * sin(yaw_rad) + uy * cos(yaw_rad);  // body strafe

    inverse_kine(u, -v, w);
  }
  for (int i = 0; i < numButtons; i++) {
    int reading = digitalRead(buttonPins[i]);

    if (reading != lastButtonStates[i]) {
      lastDebounceTimes[i] = millis();
    }

    if ((millis() - lastDebounceTimes[i]) > debounceDelay) {
      // If the button state has stabilized and changed to HIGH (Pressed)
      if (reading == HIGH && buttonStates[i] == LOW) {
        executeFunction(i + 1);  // Call function based on button number
        buttonStates[i] = HIGH;
      }
      // Reset state when button is released
      else if (reading == LOW && buttonStates[i] == HIGH) {
        buttonStates[i] = LOW;
      }
    }
    lastButtonStates[i] = reading;
  }
}