/*

See: https://github.com/H4jen/webasto/blob/master/webasto_wbus.txt

Controller will wait for a trigger signal (taken from power source in my use case).
Will then send a start park heater request for 10mins.
Followed by a bunch of keep alive packets.

After this, it'll just go to sleep.
I might make it more advanced in the future, but I doubt it.

*/

#include <HardwareSerial.h>

// Board Constants
#define TRIGGER_PIN 33
#define RX_PIN 26
#define TX_PIN 25

#define HEATER_ID 0xF4

// State
enum ControllerState
{
  IDLE,
  HEATING,
  HEAT_CYCLE_FINISHED,
  ERROR_STARTING,
  ERROR_KEEPING_ALIVE
};

ControllerState CurrentState = IDLE;

HardwareSerial WBus(1);

uint8_t calculateCrc(uint8_t *data, int len)
{
  uint8_t cs = 0;
  for (int i = 0; i < len; i++)
    cs ^= data[i];
  return cs;
}

void sendPacket(uint8_t *payload, int payloadLen)
{
  // Build packet
  uint8_t packet[32];
  packet[0] = HEATER_ID;
  packet[1] = payloadLen + 1;
  for (int i = 0; i < payloadLen; i++)
    packet[i + 2] = payload[i];
  packet[payloadLen + 2] = calculateCrc(packet, payloadLen + 2);
  int totalLen = payloadLen + 3;

  // Send packet
  while (WBus.available())
    WBus.read();
  WBus.write(packet, totalLen);
  WBus.flush();

  // Read and discard the echo'ed packet
  int echos = 0;
  unsigned long start = millis();
  while (echos < totalLen && (millis() - start < 100))
  {
    if (WBus.available())
    {
      WBus.read();
      echos++;
    }
  }
}

uint8_t *getResponse()
{
  if (WBus.available())
  {
    uint8_t resp[32];
    int len = 0;
    while (WBus.available() && len < 32)
      resp[len++] = WBus.read();

    return resp;
  }
}

// TX f4 03 21 MINS ed
// RX 4f 03 a1 MINS d6
void startHeater(uint8_t mins)
{
  sendPacket((uint8_t[]){0x21, mins}, 2);
  delay(100);

  uint8_t *response = getResponse();
  uint8_t expectedCrc = calculateCrc((uint8_t[]){0x4f, 0x03, 0xa1, mins}, 4);
  if (response[0] != 0x4f || response[1] != 0x03 || response[2] != 0xa1 || response[4] != mins || response[5] != expectedCrc)
  {
    Serial.print("Response error when starting heater: ");
    for (int i = 0; i < 5; i++)
    {
      Serial.print(response[i]);
      Serial.print(" ");
    }

    Serial.println();
    Serial.print("Expected: 4f 03 a1 ");
    Serial.print(mins);
    Serial.print(" ");
    Serial.print(calculateCrc((uint8_t[]){0xf4, 0x03, 0x21, mins}, 4));
    Serial.println();

    CurrentState = ERROR_STARTING;
  }
  else
  {
    CurrentState = HEATING;
  }
}

// TX f4 04 44 21 00 95
// RX 4f 03 c4 00 88 42
void sendKeepAlive()
{
}

void initWBus()
{
  WBus.end();
  pinMode(TX_PIN, OUTPUT);
  digitalWrite(TX_PIN, LOW);
  delay(50);
  digitalWrite(TX_PIN, HIGH);
  delay(50);
  WBus.begin(2400, SERIAL_8E1, RX_PIN, TX_PIN);

  Serial.println("--- Discovery 3 Heater Init ---");
  sendPacket((uint8_t[]){0x51, 0x0A}, 2);
  delay(100);
  sendPacket((uint8_t[]){0x51, 0x0B}, 2);
  delay(100);
  sendPacket((uint8_t[]){0x51, 0x0C}, 2);
  delay(100);
  sendPacket((uint8_t[]){0x38}, 1);
  delay(100);
}

void setup()
{
  Serial.begin(9600);
  initWBus();
}

void loop()
{

  int trigger = digitalRead(TRIGGER_PIN);

  // If trigger is on, turn the heater on for 10mins
  if (trigger == HIGH && CurrentState == IDLE)
    sendPacket((uint8_t[]){0x21, 0x0A}, 2);

  // Keep alive signal
  if (trigger == HIGH && CurrentState == HEATING)
    sendPacket((uint8_t[]){0x44, 0x21, 0x00}, 3);

  delay(100);

  uint8_t sensors[] = {0x50, 0x05};
  sendPacket(sensors, 2);

  delay(150); // Wait for response

  if (WBus.available())
  {
    uint8_t resp[32];
    int len = 0;
    while (WBus.available() && len < 32)
    {
      resp[len++] = WBus.read();
    }

    // Check if it's a valid Sensor 05 response (Header 4F, ACK D0, Index 05)
    if (len >= 11 && resp[0] == 0x4F && resp[2] == 0xD0 && resp[3] == 0x05)
    {

      // Parse data per documentation
      int tempRaw = resp[4];
      int tempC = tempRaw - 50;

      uint16_t voltageMV = (resp[5] << 8) | resp[6];
      float voltageV = voltageMV / 1000.0;

      bool flame = (resp[7] == 0x01);

      uint16_t powerW = (resp[8] << 8) | resp[9];

      // The flame detector/glow plug resistance is usually 16-bit
      uint16_t glowRes = (resp[10] << 8) | resp[11];

      Serial.println("--- Webasto Status ---");
      Serial.printf("Coolant Temp: %d °C\n", tempC);
      Serial.printf("Supply Volts: %.2f V\n", voltageV);
      Serial.printf("Flame Status: %s\n", flame ? "ON" : "OFF");
      Serial.printf("Heat Power:   %d W\n", powerW);
      Serial.printf("Glow Plug:    %d mOhm\n", glowRes);
      Serial.println("----------------------");
    }
  }
  else
  {
    Serial.println("Heater Polling... [No Response]");
  }

  delay(3000); // Poll every 3 seconds
}