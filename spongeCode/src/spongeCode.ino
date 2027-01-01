#include "SparkFunLSM6DS3.h"
#include <SPI.h>
#include <Wire.h>
#include <WiFi101.h>
#include <WiFiUdp.h>
#include <OSCMessage.h>
#include <OSCBundle.h>
#include <OSCData.h>
void SLIPSerialWrite(int value);
void sendSpongeOSC();
void initAccelGyro();

//SLIP for wired serial backup.
const byte END=192;
const byte ESC=219;
const byte ESC_END=220;
const byte ESC_ESC=221;

// WiFi credentials are not in the code. The WiFi module (ATWINC1500) stores
// the last network it joined in its own flash; this survives firmware uploads.
// To set or change the network, hold button 9 while powering on the sponge:
// it becomes an open access point named "sponge-XXXX" with a setup page at
// http://192.168.1.1 where you enter the network name and password.
// Setup mode also starts if the stored network can't be joined.
const int setupButton = 9;  // Button number as seen in SuperCollider.
const unsigned long connectTimeout = 15000;  // ms to try the stored network.
const char* setupDomain = "192.168.1.1";  // Address of the setup page.
void startSetupMode();

// Discovery (protocol version 1). No destination IP is hard-coded:
// - While no computer is subscribed, the sponge broadcasts
//   /sponge/hello <mac address (string)> <protocol version (int)>
//   to port 50501 every second.
// - A computer sends /sponge/subscribe <port (int)> to the sponge's port
//   50502, and repeats it every second. The sponge then sends /sponge data
//   (unicast) to that computer's IP and the given port.
// - Without a subscribe for subscribeTimeout ms, or after
//   /sponge/unsubscribe, the sponge stops sending data and says hello again.
//   The last computer to subscribe gets the data.
WiFiUDP udp; // A UDP instance to let us send and receive packets over UDP
const unsigned int helloPort = 50501; // where hello messages are broadcast
const unsigned int localPort = 50502; // local port to listen for OSC packets
const int protocolVersion = 1;
const unsigned long helloInterval = 1000;     // ms
const unsigned long subscribeTimeout = 3000;  // ms
char macString[18];      // "AA:BB:CC:DD:EE:FF"
IPAddress broadcastIp;
IPAddress subscriberIp;
unsigned int subscriberPort = 0;   // 0 = no subscriber
unsigned long lastSubscribe = 0;
unsigned long lastHello = 0;
void onSubscribe(OSCMessage &msg);
void onUnsubscribe(OSCMessage &msg);
void sendHello();


// const int butPins[10] = { 0,1,20,21,5,6,9,10,11,12 };
// GPIO 9 can be used as A7 to monitor battery voltage.
// Use GPIO 16 (A2) instead.
 const int butPins[10] = { 0,1,20,21,5,6,16,10,11,12 };
// const int butPins[10] = { 0,1,20,13,5,6,16,10,11,12 }; // For sponge Ana, use pin 13 instead of 21!!!!!!!!!
const int ledPin = 17; // Controler pin for LED strip.

OSCErrorCode error;

LSM6DS3 SensorOne( SPI_MODE, 18 );  // pin A4 on feather
LSM6DS3 SensorTwo( SPI_MODE, 19 );  // pin A5 on feather

void setup(){
  //Configure pins for Adafruit ATWINC1500 Feather
  WiFi.setPins(8,7,4,2);
  Serial.begin(115200);
  analogReadResolution(12);
  // Make butPins INPUT pins with pull up resistor.
  for (int i=0; i < 10; i++){
    pinMode(butPins[i], INPUT_PULLUP);
  }

  // pinMode(12, INPUT);
  /* Wire.begin(); */

  delay(100);

  // Buttons are wired to ground (pressed = LOW). Button n in SuperCollider
  // is bit n of the buttons value, which comes from butPins[9 - n].
  if (digitalRead(butPins[9 - setupButton]) == LOW) {
    Serial.println("Setup button held.");
    startSetupMode();
  } else {
    Serial.println("Connecting to the stored network...");
    WiFi.setTimeout(connectTimeout);
    if (WiFi.begin() != WL_CONNECTED) {  // No arguments: use stored credentials.
      Serial.println("Could not join the stored network.");
      startSetupMode();
    }
  }

  // In setup mode, this waits until the network is entered on the setup page;
  // the WiFi library then saves it and connects.
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.write(END);
  }
 
   Serial.println("");
   Serial.println("WiFi connected");  
   Serial.print("IP address: ");
   Serial.println(WiFi.localIP());

   Serial.print("SSID: ");
   Serial.println(WiFi.SSID());

  // WiFi101 returns the MAC address in reverse order.
  uint8_t mac[6];
  WiFi.macAddress(mac);
  sprintf(macString, "%.2X:%.2X:%.2X:%.2X:%.2X:%.2X",
          mac[5], mac[4], mac[3], mac[2], mac[1], mac[0]);
  Serial.print("MAC address: ");
  Serial.println(macString);

  // Subnet broadcast address, e.g. 192.168.1.255.
  IPAddress ip = WiFi.localIP();
  IPAddress mask = WiFi.subnetMask();
  for (int i = 0; i < 4; i++) {
    broadcastIp[i] = ip[i] | ~mask[i];
  }

  udp.begin(localPort);


  delay(1000);
  initAccelGyro();

  // SensorOne.begin();
  // SensorTwo.begin();
  if( SensorOne.begin() != 0 ) {
    Serial.write(END);
    Serial.println("Problem starting the sensor with CS @ Pin 18 (A4).");
    Serial.write(END);
  } else {
    Serial.write(END);
    Serial.println("Sensor with CS @ Pin 18 (A4) started.");
    Serial.write(END);
  }
  if( SensorTwo.begin() != 0 ) {
    Serial.write(END);
    Serial.println("Problem starting the sensor with CS @ Pin 19 (A5).");
    Serial.write(END);
  } else {
    Serial.write(END);
    Serial.println("Sensor with CS @ Pin 19 (A5) started.");
    Serial.write(END);
  }
}

// Start the WiFi module's provisioning mode: an open access point named
// "sponge-XXXX" (last 4 hex digits of the MAC address) serving a setup page at
// http://192.168.1.1. WiFi.beginProvision() would first try the stored network
// again, so the driver is called directly, with the same settings the WiFi101
// library uses. The library's callback still saves the credentials and
// connects once the form is submitted.
void startSetupMode() {
  uint8_t mac[6];
  char apName[16];
  tstrM2MAPConfig apConfig;

  WiFi.status();  // Initializes the WiFi module if needed.
  WiFi.macAddress(mac);
  sprintf(apName, "sponge-%.2X%.2X", mac[1], mac[0]);

  memset(&apConfig, 0, sizeof(apConfig));
  strcpy((char *)apConfig.au8SSID, apName);
  apConfig.u8ListenChannel = 1;
  apConfig.u8SecType = M2M_WIFI_SEC_OPEN;
  apConfig.u8SsidHide = SSID_MODE_VISIBLE;
  apConfig.au8DHCPServerIP[0] = 192;
  apConfig.au8DHCPServerIP[1] = 168;
  apConfig.au8DHCPServerIP[2] = 1;
  apConfig.au8DHCPServerIP[3] = 1;

  WiFi.disconnect();
  // The module serves the page only when the browser's Host header matches
  // this "domain name", and redirects every other request to it. Using the
  // IP address itself means http://192.168.1.1 works directly, with no DNS
  // lookup: a name like "setup.sponge" fails on devices with a manually set
  // DNS server, secure DNS or a VPN.
  if (m2m_wifi_start_provision_mode(&apConfig, (char *)setupDomain, 1) < 0) {
    Serial.println("Could not start setup mode.");
    return;
  }
  Serial.print("Setup mode: join the WiFi network ");
  Serial.print(apName);
  Serial.print(" and open http://");
  Serial.println(setupDomain);
}

void loop(){
  OSCMessage message;
  int size = udp.parsePacket();

  if (size) {
    while (size--) {
      message.fill(udp.read());
    }
    if (!message.hasError()) {
      message.dispatch("/sponge/subscribe", onSubscribe);
      message.dispatch("/sponge/unsubscribe", onUnsubscribe);
    } else {
      error = message.getError();
      Serial.print("error: ");
      Serial.println(error);
    }
  }

  // Serial.println( (SensorOne.readRawAccelX() >> 6) + 512);
  // Serial.print(SensorOne.readRawAccelY());
  // Serial.print(SensorOne.readRawAccelZ());
  // Serial.print(SensorOne.readRawGyroX());
  // Serial.print(SensorOne.readRawGyroY());
  // Serial.print(SensorOne.readRawGyroZ());

  if (subscriberPort != 0 && millis() - lastSubscribe > subscribeTimeout) {
    Serial.println("Subscription expired.");
    subscriberPort = 0;
  }
  if (subscriberPort != 0) {
    sendSpongeOSC();
  } else if (millis() - lastHello >= helloInterval) {
    sendHello();
    lastHello = millis();
  }

  // int anal0 = analogRead(1);
  // OSCBundle bndl;

  // wait a bit.
  // delay(5);
  // Serial.println(WiFi.SSID());
  delay(20); // 15 seems to be too short.
  
  // delay(1);
  // delayMicroseconds(10);

  // if (WiFi.status() != WL_CONNECTED) {
  //   // WiFi.end();
  //   while (WiFi.begin(ssid) != WL_CONNECTED) {
  //     delay(500);
  //     Serial.print(".");
  //   }
  //   Serial.print("Reconnected to ");
  //   Serial.print(ssid);
  // }
}

void initAccelGyro(){
  //Over-ride default settings if desired
  SensorOne.settings.gyroEnabled = 1;  //Can be 0 or 1
  SensorOne.settings.gyroRange = 2000;   //Max deg/s.  Can be: 125, 245, 500, 1000, 2000
  SensorOne.settings.gyroSampleRate = 1666;   //Hz.  Can be: 13, 26, 52, 104, 208, 416, 833, 1666
  SensorOne.settings.gyroBandWidth = 400;  //Hz.  Can be: 50, 100, 200, 400;
  SensorOne.settings.accelEnabled = 1;
  SensorOne.settings.accelRange = 2;      //Max G force readable.  Can be: 2, 4, 8, 16
  SensorOne.settings.accelSampleRate = 13330;  //Hz.  Can be: 13, 26, 52, 104, 208, 416, 833, 1666, 3332, 6664, 13330
  SensorOne.settings.accelBandWidth = 400;  //Hz.  Can be: 50, 100, 200, 400;
  SensorOne.settings.fifoModeWord = 0;  //FIFO mode.

    //Over-ride default settings if desired
  SensorTwo.settings.gyroEnabled = 1;  //Can be 0 or 1
  SensorTwo.settings.gyroRange = 2000;   //Max deg/s.  Can be: 125, 245, 500, 1000, 2000
  SensorTwo.settings.gyroSampleRate = 1666;   //Hz.  Can be: 13, 26, 52, 104, 208, 416, 833, 1666
  SensorTwo.settings.gyroBandWidth = 400;  //Hz.  Can be: 50, 100, 200, 400;
  SensorTwo.settings.accelEnabled = 1;
  SensorTwo.settings.accelRange = 2;      //Max G force readable.  Can be: 2, 4, 8, 16
  SensorTwo.settings.accelSampleRate = 13330;  //Hz.  Can be: 13, 26, 52, 104, 208, 416, 833, 1666, 3332, 6664, 13330
  SensorTwo.settings.accelBandWidth = 400;  //Hz.  Can be: 50, 100, 200, 400;
  SensorTwo.settings.fifoModeWord = 0;  //FIFO mode.

  //FIFO mode.  Can be:
  //  0 (Bypass mode, FIFO off)
  //  1 (Stop when full)
  //  3 (Continuous during trigger)
  //  4 (Bypass until trigger)
  //  6 (Continous mode)
}


// /sponge/subscribe <port>: send data to the sender's IP on <port>.
// Without a port argument, the sender's own port is used.
void onSubscribe(OSCMessage &msg) {
  IPAddress ip = udp.remoteIP();
  unsigned int port = msg.isInt(0) ? msg.getInt(0) : udp.remotePort();
  if (subscriberPort == 0 || ip != subscriberIp || port != subscriberPort) {
    Serial.print("Subscribed: ");
    Serial.print(ip);
    Serial.print(":");
    Serial.println(port);
  }
  subscriberIp = ip;
  subscriberPort = port;
  lastSubscribe = millis();
}

// /sponge/unsubscribe: stop sending data, if the sender is the subscriber.
void onUnsubscribe(OSCMessage &msg) {
  if (subscriberPort != 0 && udp.remoteIP() == subscriberIp) {
    Serial.println("Unsubscribed.");
    subscriberPort = 0;
  }
}

// /sponge/hello <mac address> <protocol version>, broadcast on the subnet.
void sendHello() {
  OSCMessage msg("/sponge/hello");
  msg.add(macString);
  msg.add(protocolVersion);
  udp.beginPacket(broadcastIp, helloPort);
  msg.send(udp);
  udp.endPacket();
  msg.empty();
}

void sendSpongeOSC() {
  int compButVal=0; // composed into a single 32 bit integer (only 10 are used).

  OSCMessage msg("/sponge"); // 8 bytes
  // OSCMessage time("/time");
  // uint64_t timetag;
  // msg.add(anal0);
  // types are ,iiiiiiiiiiiii // 4 bytes
  msg.add(int(SensorOne.readRawAccelX())); // int 0
  msg.add(int(SensorOne.readRawAccelY())); // int 1
  msg.add(int(SensorOne.readRawAccelZ())); // int 2
  // msg.add(int(SensorOne.readRawGyroX()));
  // msg.add(int(SensorOne.readRawGyroY()));
  // msg.add(int(SensorOne.readRawGyroZ()));
  msg.add(int(SensorTwo.readRawAccelX())); // int 3
  msg.add(int(SensorTwo.readRawAccelY())); // int 4
  msg.add(int(SensorTwo.readRawAccelZ())); // int 5
  // msg.add(int(SensorTwo.readRawGyroX()));
  // msg.add(int(SensorTwo.readRawGyroY()));
  // msg.add(int(SensorTwo.readRawGyroZ()));
  for (int i=0; i < 2; i ++){ // ints 6 and 7
    msg.add(int(analogRead(i)));
  };


  for (int i=0; i < 10; i ++){
    compButVal |= ( digitalRead(butPins[i]) << (9-i));
    /* La ligne prÃ©cÃ©dente place les valeurs binaires de chacun des boutons
       dans un seul entier Ã  16 bit.  Si on reprÃ©sente l'entier en binaire:
       (b01001011001 = d601),  on a une reprÃ©sentation des boutons activÃ©s.
       Dans ce cas, les boutons 0,3,4,6 et 9 sont enfoncÃ©s.
    */
  };

  msg.add(compButVal ^ 1023); // 4 bytes  (^ is a bitwise XOR)

  // bndl.add("/sponge").add("one");
  // msg.add(1).add(2).add(3).add(4).add(5).add(6).add(7).add(8).add(9).add(10).add(11).add(12); // 48 bytes of arbitrary ints.
  // Total size is 64 bytes. (excluding the UDP packet stuff)
  // time.add((uint32_t)micros() & 0xFFFF);
  udp.beginPacket(subscriberIp, subscriberPort);
  // bndl.setTimetag(oscTime());
  msg.send(udp);
  udp.endPacket();
  msg.empty();
}


void SLIPSerialWrite(int value){
  if(value == END) {
    Serial.write(ESC);
    Serial.write(ESC_END);
    return;
  } else if (value == ESC) {
    Serial.write(ESC);
    Serial.write(ESC_ESC);
    return;
  } else {
    Serial.write(value);
    return;
  }
}
