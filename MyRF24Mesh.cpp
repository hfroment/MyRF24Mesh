/**
 * @file MyRF24Mesh.cpp
 * @brief Implémentation du transport MySensors sur RF24Mesh.
 */

#include "MyRF24MeshConfig.h"
#include "MyRF24Mesh.h"

// message buffers
MyMessage _msg;	   // Buffer for incoming messages
MyMessage _msgTmp; // Buffer for temporary messages (acks and nonces among others)
/** Pilote le module radio nRF24L01+. */
RF24 radio(RF24_CE_PIN, RF24_CS_PIN);
/** Transporte les paquets RF24 à travers le réseau. */
RF24Network network(radio);
/** Maintient l'adresse et la connexion du nœud dans le réseau maillé. */
RF24Mesh mesh(radio, network);

// uint8_t getNodeId(void)
// {
// 	uint8_t result;
// #if defined(MY_GATEWAY_FEATURE)
// 	result = GATEWAY_ADDRESS;
// #elif defined(MY_SENSOR_NETWORK)
// 	result = transportGetNodeId();
// #else
// 	result = VALUE_NOT_DEFINED;
// #endif
// 	return result;
// }

bool sendSketchInfo(const char *name, const char *version, const bool requestEcho)
{
	bool result = true;
	if (name)
	{
		result &= _sendRoute(build(_msgTmp, GATEWAY_ADDRESS, NODE_SENSOR_ID, C_INTERNAL, I_SKETCH_NAME,
								   requestEcho)
								 .set(name));
	}
	if (version)
	{
		result &= _sendRoute(build(_msgTmp, GATEWAY_ADDRESS, NODE_SENSOR_ID, C_INTERNAL, I_SKETCH_VERSION,
								   requestEcho)
								 .set(version));
	}
	return result;
}

#if !defined(__linux__)
bool sendSketchInfo(const __FlashStringHelper *name,
					const __FlashStringHelper *version,
					const bool requestEcho)
{
	bool result = true;
	if (name)
	{
		result &= _sendRoute(build(_msgTmp, GATEWAY_ADDRESS, NODE_SENSOR_ID, C_INTERNAL, I_SKETCH_NAME,
								   requestEcho)
								 .set(name));
	}
	if (version)
	{
		result &= _sendRoute(build(_msgTmp, GATEWAY_ADDRESS, NODE_SENSOR_ID, C_INTERNAL, I_SKETCH_VERSION,
								   requestEcho)
								 .set(version));
	}
	return result;
}
#endif

bool present(const uint8_t childSensorId, const mysensors_sensor_t sensorType,
			 const char *description,
			 const bool requestEcho)
{
	return _sendRoute(build(_msgTmp, GATEWAY_ADDRESS, childSensorId, C_PRESENTATION,
							static_cast<uint8_t>(sensorType),
							requestEcho)
						  .set(childSensorId == NODE_SENSOR_ID ? MYSENSORS_LIBRARY_VERSION : description));
}

#if !defined(__linux__)
bool present(const uint8_t childSensorId, const mysensors_sensor_t sensorType,
			 const __FlashStringHelper *description,
			 const bool requestEcho)
{
	return _sendRoute(build(_msgTmp, GATEWAY_ADDRESS, childSensorId, C_PRESENTATION,
							static_cast<uint8_t>(sensorType),
							requestEcho)
						  .set(childSensorId == NODE_SENSOR_ID ? F(MYSENSORS_LIBRARY_VERSION) : description));
}
#endif

bool send(MyMessage &message, const bool requestEcho)
{
	message.setSender(mesh.getNodeID());
	message.setCommand(C_SET);
	message.setRequestEcho(requestEcho);

	return _sendRoute(message);
}

bool _sendRoute(MyMessage &message)
{
	bool ok = false;
	if (mesh.getNodeID() == GATEWAY_ADDRESS)
	{
		if (message.getDestination() == mesh.getNodeID())
		{
			// This is a message sent from a sensor attached on the gateway node.
			// Pass it directly to the gateway transport layer.
			processReceivedMessage(message);
			ok = true;
		}
		else
		{
			const uint8_t *tx_data = &message.last;
			const uint8_t finalLength = HEADER_SIZE + message.getLength();
			ok = mesh.write(tx_data, 'T', finalLength, message.getDestination());
		}
	}
	else
	{
		const uint8_t *tx_data = &message.last;
		const uint8_t finalLength = HEADER_SIZE + message.getLength();

		ok = mesh.write(tx_data, 'T', finalLength, message.getDestination());

		if (!ok)
		{
			// If a write fails, check connectivity to the mesh network
			if (!mesh.ensureConnection())
			{
				Serial.println("Connection fail");
				if (mesh.renewAddress() == MESH_DEFAULT_ADDRESS)
				{
					// Renouvellement impossible : on redémarre le maillage
					Serial.println("nouvelle adresse impossible : redémarrage du maillage");
					mesh.begin(RF24_CHANNEL, RF24_DATARATE);
				}
				else
				{
					Serial.println("nouvelle adresse OK");
				}
			}
			else
			{
				Serial.println("Send fail, Test OK");
			}
			Serial.println("Nouvelle tentative d'envoi du message...");
			ok = mesh.write(tx_data, 'T', finalLength, message.getDestination());
			if (!ok)
			{
				Serial.println("Nouvelle tentative d'envoi du message... FAILED");
			}
			else
			{
				Serial.print("Send MyMessage 2 OK, taille = ");
				Serial.println(finalLength);
			}
		}
		else
		{
			Serial.print("Send MyMessage OK, taille = ");
			Serial.println(finalLength);
		}
	}
	return ok;
}

/**
 * @brief Copie la charge utile reçue dans le stockage interne d'un message.
 * @param messageReceived Message qui reçoit les octets.
 * @param buffer Données reçues.
 * @param msgLength Nombre d'octets à copier.
 * @return `true` après la copie.
 */
bool transportHALReceive(MyMessage *messageReceived, uint8_t *buffer, uint8_t msgLength)
{
	if (messageReceived == NULL || buffer == NULL ||
		msgLength < HEADER_SIZE || msgLength > MAX_MESSAGE_SIZE)
	{
		return false;
	}
	messageReceived->clear();
	memcpy((char *)&(messageReceived->last), (const char *)buffer, msgLength);
	return true;
}

void processReceivedMessage(MyMessage &message)
{
	if (message.getCommand() == C_INTERNAL)
	{
		switch (message.getType())
		{
		case I_ID_REQUEST:
			mesh.DHCP();
			break;
		default:
			break;
		}
	}
	else
	{
		Serial.print(protocolMyMessage2Serial(message));
	}
}

/** @brief Tampon réutilisé pour les lignes MySensors envoyées sur le port série. */
char _fmtBuffer[MY_GATEWAY_MAX_SEND_LENGTH];
/** @brief Tampon de conversion du contenu binaire d'un message en texte. */
char _convBuffer[MY_MAX_PAYLOAD_SIZE * 2 + 1];

char *protocolMyMessage2Serial(MyMessage &message)
{
	(void)snprintf_P(_fmtBuffer, (uint8_t)MY_GATEWAY_MAX_SEND_LENGTH,
					 PSTR("%" PRIu8 ";%" PRIu8 ";%" PRIu8 ";%" PRIu8 ";%" PRIu8 ";%s\n"), message.getSender(),
					 message.getSensor(), message.getCommand(), message.isEcho(), message.getType(),
					 message.getString(_convBuffer));
	return _fmtBuffer;
}

void setupMyRF24Mesh(uint8_t nodeID)
{
	// On attend 2 secondes pour que les alimentations se stabilisent avant d'initialiser le module radio.
	// Cela permet d'éviter des problèmes de communication avec le module radio.
	delay(2000);
	if (nodeID == GATEWAY_ADDRESS)
	{
		Serial.println(F("MyRF24Mesh: Gateway mode"));
	}
	else
	{
		Serial.print(F("MyRF24Mesh: Sensor mode, nodeID = "));
		Serial.println(nodeID);
	}
	// Set the nodeID manually
	mesh.setNodeID(nodeID);

	// Set the PA Level to MIN and disable LNA for testing & power supply related issues
	radio.begin();
	radio.setPALevel(RF24_PA_MAX, true);
	// radio.setPALevel(RF24_PA_MIN, 0);

	// Connect to the mesh
	Serial.println(F("Connecting to the mesh..."));
	if (!mesh.begin(RF24_CHANNEL, RF24_DATARATE))
	{
		if (nodeID != GATEWAY_ADDRESS)
		{
			if (radio.isChipConnected())
			{
				do
				{
					// mesh.renewAddress() will return MESH_DEFAULT_ADDRESS on failure to connect
					Serial.println(F("Could not connect to network.\nConnecting to the mesh..."));
				} while (mesh.renewAddress() == MESH_DEFAULT_ADDRESS);
			}
			else
			{
				Serial.println(F("Radio hardware not responding."));
				while (1)
				{
					// hold in an infinite loop
				}
			}
		}
		else
		{
			Serial.println(F("Could not connect to network."));
			while (1)
			{
				// hold in an infinite loop
			}
		}
	}
	Serial.println(F("Connected to the mesh!"));
}

/** @brief Horodatage du dernier contrôle périodique de connexion du nœud. */
uint32_t mesh_timer = 0;

void loopMyRF24Mesh(void)
{
	bool messageReceived = false;

	// Call mesh.update to keep the network updated
	mesh.update();
	// Check for incoming data from the sensors
	if (network.available())
	{
		RF24NetworkHeader header;
		size_t dataSize = network.peek(header);

		if (dataSize > 0)
		{
			if (dataSize >= HEADER_SIZE && dataSize <= MAX_MESSAGE_SIZE)
			{
				_msg.clear();
				network.read(header, &_msg.last, dataSize);
				messageReceived = true;
			}
			else
			{
				uint8_t discard[MAX_MESSAGE_SIZE];
				network.read(header, discard, sizeof(discard));
			}
		}
	}
	if (mesh.getNodeID() == GATEWAY_ADDRESS)
	{
		// In addition, keep the 'DHCP service' running on the master node so addresses will
		// be assigned to the sensor nodes
		mesh.DHCP();
		if (messageReceived)
		{
			processReceivedMessage(_msg);
		}
		if (gatewayTransportAvailable())
		{
			_sendRoute(_msgTmp);
		}
	}
	else
	{
		if (messageReceived)
		{
			receive(_msg);
		}
		if (millis() - mesh_timer > 30000)
		{
			mesh_timer = millis();
			mesh.ensureConnection();
		}
	}
}

/**
 * @brief Analyse une ligne série et remplit un message MySensors.
 * @param message Message à remplir.
 * @param inputString Ligne modifiable contenant les champs séparés par des points-virgules.
 * @return `true` si les cinq champs d'en-tête ont été lus, sinon `false`.
 */
bool protocolSerial2MyMessage(MyMessage &message, char *inputString)
{
	char *str, *p;
	uint8_t index = 0;
	mysensors_command_t command = C_INVALID_7;
	message.clear();
	message.setSender(GATEWAY_ADDRESS);
	message.setLast(GATEWAY_ADDRESS);
	message.setEcho(false);

	// Extract command data coming on serial line
	for (str = strtok_r(inputString, ";", &p);	// split using semicolon
		 str && index < 5;						// loop while str is not null an max 4 times
		 str = strtok_r(NULL, ";", &p), index++ // get subsequent tokens
	)
	{
		switch (index)
		{
		case 0: // Radio id (destination)
		{
			char *end = NULL;
			const long value = strtol(str, &end, 10);
			if (end == str || *end != '\0' || value < 0 || value > UINT8_MAX)
			{
				return false;
			}
			message.setDestination((uint8_t)value);
		}
		break;
		case 1: // Child id
		{
			char *end = NULL;
			const long value = strtol(str, &end, 10);
			if (end == str || *end != '\0' || value < 0 || value > UINT8_MAX)
			{
				return false;
			}
			message.setSensor((uint8_t)value);
		}
		break;
		case 2: // Message type
		{
			char *end = NULL;
			const long value = strtol(str, &end, 10);
			if (end == str || *end != '\0' || value < C_PRESENTATION ||
				value > C_STREAM)
			{
				return false;
			}
			command = static_cast<mysensors_command_t>(value);
			message.setCommand(command);
		}
		break;
		case 3: // Should we request echo from destination?
		{
			char *end = NULL;
			const long value = strtol(str, &end, 10);
			if (end == str || *end != '\0' || (value != 0 && value != 1))
			{
				return false;
			}
			message.setRequestEcho(value == 1);
		}
		break;
		case 4: // Data type
		{
			char *end = NULL;
			const long value = strtol(str, &end, 10);
			if (end == str || *end != '\0' || value < 0 || value > UINT8_MAX)
			{
				return false;
			}
			message.setType((uint8_t)value);
		}
		break;
		}
	}
	if (index != 5)
	{
		return false;
	}
	// payload
	if (str == NULL)
	{
		// no payload, set default value
		message.set((uint8_t)0);
	}
	else if (command == C_STREAM)
	{
		// stream payload
		uint8_t *bvalue = static_cast<uint8_t *>(message.getCustom());
		uint8_t blen = 0;
		char *value = str;
		const size_t rawLength = strlen(value);
		if (rawLength > 0 &&
			(value[rawLength - 1] == '\r' || value[rawLength - 1] == '\n'))
		{
			value[rawLength - 1] = '\0';
		}
		const size_t payloadLength = strlen(value);
		if ((payloadLength & 1u) != 0u)
		{
			return false;
		}
		while (blen < MY_MAX_PAYLOAD_SIZE && value[blen * 2] != '\0')
		{
			uint8_t val;
			const char high = value[blen * 2];
			const char low = value[(blen * 2) + 1];
			const bool highValid = (high >= '0' && high <= '9') ||
								   (high >= 'a' && high <= 'f') ||
								   (high >= 'A' && high <= 'F');
			const bool lowValid = (low >= '0' && low <= '9') ||
								  (low >= 'a' && low <= 'f') ||
								  (low >= 'A' && low <= 'F');
			if (!highValid || !lowValid)
			{
				return false;
			}
			val = convertH2I(high) << 4;
			val += convertH2I(low);
			bvalue[blen] = val;
			blen++;
		}
		if (payloadLength / 2u > MY_MAX_PAYLOAD_SIZE)
		{
			return false;
		}
		message.set(bvalue, blen);
	}
	else
	{
		// regular payload
		char *value = str;
		// Remove trailing carriage return and newline character (if it exists)
		const size_t valueLength = strlen(value);
		if (valueLength > 0 &&
			(value[valueLength - 1] == '\r' || value[valueLength - 1] == '\n'))
		{
			value[valueLength - 1] = '\0';
		}
		message.set(value);
	}
	return true;
}

/** @brief Tampon de réception des commandes sur le port série. */
char _serialInputString[MY_GATEWAY_MAX_RECEIVE_LENGTH];
/** @brief Nombre d'octets actuellement stockés dans le tampon série. */
uint8_t _serialInputPos;

bool gatewayTransportAvailable(void)
{
	while (Serial.available())
	{
		// get the new byte:
		const char inChar = (char)Serial.read();
		// if the incoming character is a newline, set a flag
		// so the main loop can do something about it:
		if (_serialInputPos < MY_GATEWAY_MAX_RECEIVE_LENGTH - 1)
		{
			if (inChar == '\n')
			{
				_serialInputString[_serialInputPos] = 0;
				const bool ok = protocolSerial2MyMessage(_msgTmp, _serialInputString);
				_serialInputPos = 0;
				return ok;
			}
			else
			{
				// add it to the inputString:
				_serialInputString[_serialInputPos] = inChar;
				_serialInputPos++;
			}
		}
		else
		{
			// Incoming message too long. Throw away
			_serialInputPos = 0;
		}
	}
	return false;
}

void receive(const MyMessage &message)
{
	Serial.print(F("Received message from node "));
	Serial.print(message.getSender());
	Serial.print(F(", sensor "));
	Serial.print(message.getSensor());
}