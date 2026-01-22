//Libraries
#include <NewPing.h>
#include <TinyGPSPlus.h>
#include <SoftwareSerial.h>

//Ultrasonic sensor setup
#define TRIGPIN 3
#define ECHOPIN 4
#define MAX_DIST 400
NewPing sonar(TRIGPIN, ECHOPIN, MAX_DIST);

//GPS setup
static const uint32_t GPSBaud = 9600;
SoftwareSerial gpsSerial(6,7); // txd, rxd 
TinyGPSPlus gps;

//Rain sensor
#define RAIN_SENSOR A0

//GPS enable message
const unsigned char enableGPRMC[] PROGMEM = {
  0xB5, 0x62, 0x06, 0x17, 0x14, 0x00,
  0x00, 0x40, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x01, 0x00, 0x01, 0x00,
  0x7A, 0x12
};

// --- Averaging buffers ---
float distances[10];  // Up to 10 samples in 5 minutes
int sampleCount = 0;

void setup() {
  Serial.begin(9600);
  gpsSerial.begin(GPSBaud);
  gpsSerial.write(enableGPRMC, sizeof(enableGPRMC)); //disables all but RMC
  pinMode(RAIN_SENSOR, INPUT);
  delay(200);

  // CSV header
  Serial.println("timestamp_utc,avg_distance_cm,rain_value");
}

void loop() {
  // Always feed GPS
  while (gpsSerial.available()) {
    gps.encode(gpsSerial.read());
  }

  // ----------- DEBUG SCAN EVERY 10 SECOND -----------
  static unsigned long lastDebug = 0;
  if (millis() - lastDebug > 10000) {
    lastDebug = millis();

    // Distance
    float dbgDistance = (sonar.ping_median(3) / 2.0) / 29.1;
    if (dbgDistance == 0) {
      Serial.println("DEBUG Distance: Out of range");
    } else {
      Serial.print("DEBUG Distance: ");
      Serial.print(dbgDistance, 2);
      Serial.println(" cm");
    }

    // Rain sensor
    int dbgRain = analogRead(RAIN_SENSOR);
    Serial.print("DEBUG Rain: ");
    Serial.println(dbgRain);

    // GPS time
    if (gps.time.isValid()) {
      Serial.print("DEBUG GPS Time: ");
      if (gps.time.hour() < 10) Serial.print('0');
      Serial.print(gps.time.hour());
      Serial.print(':');
      if (gps.time.minute() < 10) Serial.print('0');
      Serial.print(gps.time.minute());
      Serial.print(':');
      if (gps.time.second() < 10) Serial.print('0');
      Serial.println(gps.time.second());
    } else {
      Serial.println("DEBUG GPS: Waiting for time...");
    }
  }

  // ----------- SAMPLE FOR AVERAGE EVERY 30 SECONDS -----------
  static unsigned long lastSample = 0;
  if (millis() - lastSample > 30000) {
    lastSample = millis();

    if (sampleCount < 10) {
      float d = (sonar.ping_median(3) / 2.0) / 29.1;
      if (d > 0) {
        distances[sampleCount] = d;
        sampleCount++;
      }
    }
  }

  // ----------- LOG CSV EVERY 5 MINUTES -----------
  static unsigned long lastLog = 0;
  if (millis() - lastLog > 60000) {  // 5 min = 300000 1min = 60000
    lastLog = millis();

    if (gps.date.isValid() && gps.time.isValid()) {

      // Average distance
      float sum = 0;
      for (int i = 0; i < sampleCount; i++) sum += distances[i];
      float avgDist = (sampleCount > 0) ? sum / sampleCount : 0;

      // Rain reading
      int rainValue = analogRead(RAIN_SENSOR);

      // Timestamp
      char timestamp[25];
      sprintf(timestamp, "%04d-%02d-%02d %02d:%02d:%02d",
              gps.date.year(),
              gps.date.month(),
              gps.date.day(),
              gps.time.hour(),
              gps.time.minute(),
              gps.time.second());

      // ----------- CSV OUTPUT -----------
      Serial.print(timestamp);
      Serial.print(",");
      Serial.print(avgDist, 2);
      Serial.print(",");
      Serial.println(rainValue);

      // Reset sample buffer
      sampleCount = 0;
    }
    else {
      Serial.println("NO_GPS_TIME,0,0");
    }
  }
}
