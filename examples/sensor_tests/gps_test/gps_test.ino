#include <Arduino.h>
#include <TinyGPS++.h>

constexpr int GPS_RX_PIN = 16;
constexpr uint32_t REPORT_INTERVAL_MS = 2000;
constexpr uint32_t DATA_TIMEOUT_MS = 5000;

TinyGPSPlus gps;
uint32_t lastSentenceAt = 0;
uint32_t lastReportAt = 0;
bool receivedSentence = false;

bool isFresh(bool isValid, unsigned long age)
{
    return isValid && age < DATA_TIMEOUT_MS;
}

void displayGPSInfo()
{
    if (isFresh(gps.location.isValid(), gps.location.age()))
        Serial.printf("Position: %.6f, %.6f\n", gps.location.lat(), gps.location.lng());
    else
        Serial.println("Waiting for a current GPS fix.");

    if (isFresh(gps.altitude.isValid(), gps.altitude.age()))
        Serial.printf("Altitude: %.2f m\n", gps.altitude.meters());
    if (isFresh(gps.speed.isValid(), gps.speed.age()))
        Serial.printf("Speed: %.2f km/h\n", gps.speed.kmph());
    if (isFresh(gps.course.isValid(), gps.course.age()))
        Serial.printf("Course: %.2f degrees\n", gps.course.deg());
    if (isFresh(gps.satellites.isValid(), gps.satellites.age()))
        Serial.printf("Satellites: %lu\n", static_cast<unsigned long>(gps.satellites.value()));
    if (isFresh(gps.hdop.isValid(), gps.hdop.age()))
        Serial.printf("HDOP: %.2f\n", gps.hdop.hdop());
    if (isFresh(gps.date.isValid(), gps.date.age()) && isFresh(gps.time.isValid(), gps.time.age()))
    {
        Serial.printf("UTC: %04d-%02d-%02d %02d:%02d:%02d\n",
                      gps.date.year(), gps.date.month(), gps.date.day(),
                      gps.time.hour(), gps.time.minute(), gps.time.second());
    }
    Serial.printf("Sentences with fix: %lu | Checksum failures: %lu\n",
                  static_cast<unsigned long>(gps.sentencesWithFix()),
                  static_cast<unsigned long>(gps.failedChecksum()));
}

void setup()
{
    Serial.begin(115200);
    Serial2.begin(9600, SERIAL_8N1, GPS_RX_PIN, -1);
    Serial.println("GPS test. Connect GPS TX to GPIO 16 and share ground.");
}

void loop()
{
    while (Serial2.available() > 0)
    {
        const int byteRead = Serial2.read();
        if (byteRead >= 0 && gps.encode(static_cast<char>(byteRead)))
        {
            lastSentenceAt = millis();
            receivedSentence = true;
        }
    }

    const uint32_t now = millis();
    if (now - lastReportAt >= REPORT_INTERVAL_MS)
    {
        lastReportAt = now;
        if (receivedSentence && now - lastSentenceAt < DATA_TIMEOUT_MS)
            displayGPSInfo();
        else
            Serial.printf("No recent valid NMEA sentence. Bytes received: %lu\n",
                          static_cast<unsigned long>(gps.charsProcessed()));
    }
    delay(1);
}
