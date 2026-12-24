// DRONE UNIT: ESP32 on the drone, wired to Pixhawk TELEM2 (ArduCopter only)
// Library needed: MAVLink (by Oleg Kalachev)
//
// ESP32 26 (RX) <- TELEM2 TX
// ESP32 27 (TX) -> TELEM2 RX
// GND <-> GND, power ESP32 from a 5V BEC
//
// Pixhawk params: SERIAL2_PROTOCOL = 2, SERIAL2_BAUD = 57
//
// Join Wi-Fi "RescueDrone" on a phone and open http://192.168.4.1

#include <WiFi.h>
#include <WebServer.h>
#include <MAVLink.h>

const char* SSID = "RescueDrone";
const char* PASS = "change-me-123";   // change this

const float FLY_ALT = 20.0;           // metres above home
const float MAX_DIST = 500.0;         // refuse targets farther than this
const unsigned long HOVER_MS = 30000; // hover time over victim
const uint32_t MODE_GUIDED = 4, MODE_RTL = 6;

WebServer server(80);

// Victim data
bool hasVictim = false;
double vLat = 0, vLng = 0;
String vType;

// Drone data
double dLat = 0, dLng = 0;
float dAlt = 0;
uint32_t dMode = 0;
bool armed = false;
unsigned long lastPos = 0, lastBeat = 0;

enum Mission { IDLE, SET_GUIDED, ARMING, TAKEOFF, FLY, HOVER, RETURNING };
Mission mission = IDLE;
const char* NAMES[] = {"IDLE", "SET GUIDED", "ARMING", "TAKEOFF",
                       "FLYING TO VICTIM", "HOVERING", "RETURNING (RTL)"};
unsigned long stepStart = 0, lastCmd = 0, lastHb = 0;
String note = "Ready";

// ---------- MAVLink ----------
void sendMsg(mavlink_message_t &msg) {
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial1.write(buf, len);
}

void command(uint16_t cmd, float p1 = 0, float p2 = 0, float p7 = 0) {
  mavlink_message_t msg;
  mavlink_msg_command_long_pack(255, 190, &msg, 1, 1, cmd, 0,
                                p1, p2, 0, 0, 0, 0, p7);
  sendMsg(msg);
}

void setMode(uint32_t mode) {
  command(MAV_CMD_DO_SET_MODE, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode);
}

void gotoVictim() {
  mavlink_message_t msg;
  mavlink_msg_set_position_target_global_int_pack(
      255, 190, &msg, millis(), 1, 1, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
      0x0DF8, // use position only
      (int32_t)(vLat * 1e7), (int32_t)(vLng * 1e7), FLY_ALT,
      0, 0, 0, 0, 0, 0, 0, 0);
  sendMsg(msg);
}

void readMavlink() {
  mavlink_message_t msg;
  mavlink_status_t status;
  while (Serial1.available()) {
    if (!mavlink_parse_char(MAVLINK_COMM_0, Serial1.read(), &msg, &status)) continue;
    if (msg.sysid != 1 || msg.compid != 1) continue;

    if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
      dMode = mavlink_msg_heartbeat_get_custom_mode(&msg);
      armed = mavlink_msg_heartbeat_get_base_mode(&msg) & MAV_MODE_FLAG_SAFETY_ARMED;
      lastBeat = millis();
    } else if (msg.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT) {
      dLat = mavlink_msg_global_position_int_get_lat(&msg) / 1e7;
      dLng = mavlink_msg_global_position_int_get_lon(&msg) / 1e7;
      dAlt = mavlink_msg_global_position_int_get_relative_alt(&msg) / 1000.0;
      lastPos = millis();
    }
  }
}

// ---------- Mission ----------
float distanceM(double lat1, double lng1, double lat2, double lng2) {
  double x = radians(lng2 - lng1) * cos(radians((lat1 + lat2) / 2));
  double y = radians(lat2 - lat1);
  return sqrt(x * x + y * y) * 6371000.0;
}

void go(Mission m) {
  mission = m;
  stepStart = millis();
  lastCmd = 0;
  Serial.println(NAMES[m]);
}

void startRTL(const String &why) {
  note = why;
  setMode(MODE_RTL);
  go(RETURNING);
}

void runMission() {
  if (mission == IDLE) return;

  // If the pilot changes mode from the RC transmitter, stop commanding
  if ((mission == TAKEOFF || mission == FLY || mission == HOVER) && dMode != MODE_GUIDED) {
    note = "Mode changed by pilot or failsafe. Mission stopped.";
    go(IDLE);
    return;
  }

  bool resend = millis() - lastCmd > 2000;
  if (resend) lastCmd = millis();
  unsigned long t = millis() - stepStart;

  switch (mission) {
    case SET_GUIDED:
      if (dMode == MODE_GUIDED) go(ARMING);
      else if (t > 10000) { note = "GUIDED mode refused"; go(IDLE); }
      else if (resend) setMode(MODE_GUIDED);
      break;

    case ARMING:
      if (armed) go(TAKEOFF);
      else if (t > 15000) { note = "Arming refused. Check pre-arm messages."; go(IDLE); }
      else if (resend) command(MAV_CMD_COMPONENT_ARM_DISARM, 1);
      break;

    case TAKEOFF:
      if (dAlt > FLY_ALT * 0.95) go(FLY);
      else if (t > 40000) startRTL("Takeoff timed out");
      else if (resend && dAlt < 1.0) command(MAV_CMD_NAV_TAKEOFF, 0, 0, FLY_ALT);
      break;

    case FLY:
      if (distanceM(dLat, dLng, vLat, vLng) < 3.0) { note = "Over victim"; go(HOVER); }
      else if (t > 180000) startRTL("Flight timed out");
      else if (resend) gotoVictim();
      break;

    case HOVER:
      if (t > HOVER_MS) startRTL("Hover complete");
      break;

    case RETURNING:
      if (!armed) { note = "Landed at home"; hasVictim = false; go(IDLE); }
      else if (dMode != MODE_RTL && t < 10000 && resend) setMode(MODE_RTL);
      break;

    default: break;
  }
}

// ---------- Web ----------
void handleRoot() {
  String h = "<!DOCTYPE html><html><head><meta charset='utf-8'>"
             "<meta name='viewport' content='width=device-width,initial-scale=1'>"
             "<meta http-equiv='refresh' content='3;url=/'>"
             "<title>Accident Rescue</title></head><body style='font-family:sans-serif'>"
             "<h2>Accident Rescue Drone</h2>";
  if (hasVictim) {
    String loc = String(vLat, 6) + "," + String(vLng, 6);
    h += "<h3 style='color:red'>ACCIDENT: " + vType + "</h3><p>Victim: " + loc +
         "</p><p><a href='https://maps.google.com/?q=" + loc + "'>Open in Google Maps</a></p>";
  } else {
    h += "<p>No accident reported</p>";
  }
  h += "<p>Drone: " + String(dLat, 6) + "," + String(dLng, 6) +
       " | alt " + String(dAlt, 1) + " m | " + (armed ? "ARMED" : "disarmed") + "</p>";
  h += "<p>Status: " + String(NAMES[mission]) + " - " + note + "</p>";
  h += "<form method='post' action='/dispatch'><button style='font-size:22px'>DISPATCH DRONE</button></form><br>"
       "<form method='post' action='/rtl'><button style='font-size:22px'>RETURN HOME</button></form>"
       "</body></html>";
  server.send(200, "text/html", h);
}

void back() {
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleAlert() {
  if (mission != IDLE) { server.send(409, "text/plain", "busy"); return; }
  double lat = server.arg("lat").toDouble();
  double lng = server.arg("lng").toDouble();
  if ((lat == 0 && lng == 0) || fabs(lat) > 90 || fabs(lng) > 180) {
    server.send(400, "text/plain", "bad location");
    return;
  }
  vLat = lat; vLng = lng;
  vType = server.arg("type") == "ROLLOVER" ? "ROLLOVER" : "IMPACT";
  hasVictim = true;
  note = "Alert received. Check the area, then dispatch.";
  server.send(200, "text/plain", "OK");
}

void handleDispatch() {
  if (mission != IDLE) note = "Mission already running";
  else if (!hasVictim) note = "No victim location";
  else if (millis() - lastBeat > 3000 || millis() - lastPos > 3000) note = "No data from Pixhawk";
  else if (dLat == 0 && dLng == 0) note = "Drone has no GPS position";
  else if (armed) note = "Drone already armed";
  else if (distanceM(dLat, dLng, vLat, vLng) > MAX_DIST) note = "Victim is beyond max distance";
  else { note = "Dispatching"; go(SET_GUIDED); }
  back();
}

void handleRtl() {
  if (mission != IDLE) startRTL("Return ordered from web");
  back();
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(57600, SERIAL_8N1, 26, 27);
  WiFi.softAP(SSID, PASS);
  server.on("/", handleRoot);
  server.on("/alert", HTTP_POST, handleAlert);
  server.on("/dispatch", HTTP_POST, handleDispatch);
  server.on("/rtl", HTTP_POST, handleRtl);
  server.begin();
}

void loop() {
  server.handleClient();
  readMavlink();

  if (millis() - lastHb > 1000) {
    lastHb = millis();
    mavlink_message_t msg;
    mavlink_msg_heartbeat_pack(255, 190, &msg, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, 0);
    sendMsg(msg);
    // ask for position at 2 Hz if it is not arriving
    if (millis() - lastPos > 3000)
      command(MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 500000);
  }

  runMission();
}
