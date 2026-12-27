
#define RF24_CE_PIN 8
#define RF24_CS_PIN 7
#define RF24_CHANNEL	80
#define RF24_DATARATE RF24_250KBPS


/*
RF24 radio(RF24_CE_PIN, RF24_CS_PIN);
RF24Network network(radio);
RF24Mesh mesh(radio, network);
 radio.begin();
 radio.setPALevel(RF24_PA_MAX, true);
 ---
  if (!mesh.begin(RF24_CHANNEL, RF24_DATARATE)) {
    Serial.println(F("RF24Mesh begin failed"));
    while (1) {
      delay(1000);
    }
  }
*/