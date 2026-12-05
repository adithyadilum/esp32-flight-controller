#include <Arduino.h>
#include <ESP32Servo.h>
#include <WebServer.h>
#include <WiFi.h>

#if __has_include("wifi_esc_secrets.h")
#include "wifi_esc_secrets.h"
#else
constexpr char WIFI_ESC_AP_NAME[] = "";
constexpr char WIFI_ESC_AP_PASSWORD[] = "";
#endif

constexpr int ESC_MIN_US = 1000;
constexpr int ESC_MAX_US = 2000;
constexpr int ESC_PINS[] = {12, 13, 14, 27};
constexpr int MOTOR_COUNT = sizeof(ESC_PINS) / sizeof(ESC_PINS[0]);

Servo escs[MOTOR_COUNT];
int escValues[MOTOR_COUNT] = {ESC_MIN_US, ESC_MIN_US, ESC_MIN_US, ESC_MIN_US};
WebServer server(80);
bool accessPointStarted = false;

bool attachESCs()
{
    for (int motor = 0; motor < MOTOR_COUNT; ++motor)
    {
        escs[motor].attach(ESC_PINS[motor], ESC_MIN_US, ESC_MAX_US);
        if (!escs[motor].attached())
        {
            Serial.printf("Could not attach the ESC on GPIO %d.\n", ESC_PINS[motor]);
            return false;
        }
        escs[motor].writeMicroseconds(ESC_MIN_US);
    }
    return true;
}

void handleRoot()
{
    String html;
    html.reserve(1250);
    html += "<!doctype html><html lang='en'><meta charset='utf-8'>"
            "<meta name='viewport' content='width=device-width, initial-scale=1'>"
            "<title>ESP32 ESC Test</title><h1>ESP32 ESC Test</h1>"
            "<p id='status' role='status'></p>";
    for (int motor = 0; motor < MOTOR_COUNT; ++motor)
    {
        html += "<p><label>Motor " + String(motor + 1) + " <input type='range' min='" +
                String(ESC_MIN_US) + "' max='" + String(ESC_MAX_US) + "' value='" +
                String(escValues[motor]) + "' onchange='setMotor(" + String(motor) +
                ", this.value)'></label> <span id='pulse-" + String(motor) + "'>" +
                String(escValues[motor]) + "</span> &micro;s</p>";
    }
    html += "<script>async function setMotor(motor, val) {"
            "const status = document.getElementById('status');"
            "try {"
            "const response = await fetch('/set', {method:'POST', body:new URLSearchParams({motor,val})});"
            "if (!response.ok) throw new Error();"
            "document.getElementById('pulse-' + motor).textContent = val;"
            "status.textContent = 'Motor ' + (motor+1) + ': ' + val + ' microseconds';"
            "} catch {status.textContent = 'Motor command rejected or connection lost.';}"
            "}</script></html>";
    server.send(200, "text/html; charset=utf-8", html);
}

bool parseDecimal(const String &text, int &parsed)
{
    if (text.isEmpty() || text.length() > 4)
        return false;

    parsed = 0;
    for (unsigned int index = 0; index < text.length(); ++index)
    {
        const char digit = text[index];
        if (digit < '0' || digit > '9')
            return false;
        parsed = parsed * 10 + digit - '0';
    }
    return true;
}

void handleSet()
{
    int motor;
    int pulse;
    if (!parseDecimal(server.arg("motor"), motor) || motor >= MOTOR_COUNT ||
        !parseDecimal(server.arg("val"), pulse) || pulse < ESC_MIN_US || pulse > ESC_MAX_US)
    {
        server.send(400, "text/plain", "Expected a valid motor index and pulse width.");
        return;
    }

    escValues[motor] = pulse;
    escs[motor].writeMicroseconds(pulse);
    server.send(200, "text/plain", "OK");
}

void setup()
{
    Serial.begin(115200);
    if (WIFI_ESC_AP_NAME[0] == '\0' || sizeof(WIFI_ESC_AP_PASSWORD) < 9 ||
        sizeof(WIFI_ESC_AP_PASSWORD) > 64)
    {
        Serial.println("Configure an access point name and an 8–63 character password.");
        return;
    }
    if (!attachESCs())
        return;
    if (!WiFi.softAP(WIFI_ESC_AP_NAME, WIFI_ESC_AP_PASSWORD))
    {
        Serial.println("Could not start the access point.");
        return;
    }

    server.on("/", HTTP_GET, handleRoot);
    server.on("/set", HTTP_POST, handleSet);
    server.begin();
    accessPointStarted = true;
    Serial.print("Connect to the access point and open http://");
    Serial.println(WiFi.softAPIP());
}

void loop()
{
    if (accessPointStarted)
    {
        server.handleClient();
        static unsigned long lastStationCheck = 0;
        const unsigned long now = millis();
        if (now - lastStationCheck >= 100)
        {
            lastStationCheck = now;
            if (WiFi.softAPgetStationNum() == 0)
            {
                for (int motor = 0; motor < MOTOR_COUNT; ++motor)
                {
                    if (escValues[motor] != ESC_MIN_US)
                    {
                        escValues[motor] = ESC_MIN_US;
                        escs[motor].writeMicroseconds(ESC_MIN_US);
                    }
                }
            }
        }
    }
    delay(1);
}
