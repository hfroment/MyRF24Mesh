/**
 * @file MyRF24Mesh.h
 * @brief API d'intégration de MySensors avec le réseau RF24Mesh.
 */

#ifndef MyRF24Mesh_h
#define MyRF24Mesh_h

#include "RF24.h"
#include "RF24Network.h"
#include "RF24Mesh.h"

#include "MyMessage.h"

/** @brief Message courant traité par la couche MySensors. */
extern MyMessage _msg;
/** @brief Message temporaire utilisé pour les échanges intermédiaires. */
extern MyMessage _msgTmp;

/** Pilote le module radio nRF24L01+. */
extern RF24 radio;
/** Transporte les paquets RF24 à travers le réseau. */
extern RF24Network network;
/** Maintient l'adresse et la connexion du nœud dans le réseau maillé. */
extern RF24Mesh mesh;

/** @def STR_HELPER
 * @brief Convertit un argument de macro en chaîne de caractères.
 */
#define STR_HELPER(x) #x
/** @def STR
 * @brief Développe un argument avant de le convertir en chaîne de caractères.
 */
#define STR(x) STR_HELPER(x)

#define MYSENSORS_LIBRARY_VERSION_MAJOR							2							//!< Major release version
#define MYSENSORS_LIBRARY_VERSION_MINOR							3							//!< Minor release version
#define MYSENSORS_LIBRARY_VERSION_PATCH							2							//!< Patch version
#define MYSENSORS_LIBRARY_VERSION_PRERELEASE					""							//!< Pre-release suffix, i.e. alpha, beta, rc.1, etc
#define MYSENSORS_LIBRARY_VERSION_PRERELEASE_NUMBER				0xFF						//!< incremental counter, starting at 0x00. 0xFF for final release


#if (MYSENSORS_LIBRARY_VERSION_PRERELEASE_NUMBER != 0xFF)
#define MYSENSORS_LIBRARY_VERSION STR(MYSENSORS_LIBRARY_VERSION_MAJOR) "." STR(MYSENSORS_LIBRARY_VERSION_MINOR) "." STR(MYSENSORS_LIBRARY_VERSION_PATCH) "-" MYSENSORS_LIBRARY_VERSION_PRERELEASE	//!< pre-release versioning
#else
#define MYSENSORS_LIBRARY_VERSION STR(MYSENSORS_LIBRARY_VERSION_MAJOR) "." STR(MYSENSORS_LIBRARY_VERSION_MINOR) "." STR(MYSENSORS_LIBRARY_VERSION_PATCH) //!< final release versioning
#endif

#define MYSENSORS_LIBRARY_VERSION_INT ( ((uint32_t)MYSENSORS_LIBRARY_VERSION_MAJOR) << 24 | ((uint32_t)MYSENSORS_LIBRARY_VERSION_MINOR) << 16 | ((uint32_t)MYSENSORS_LIBRARY_VERSION_PATCH) << 8 | ((uint32_t)MYSENSORS_LIBRARY_VERSION_PRERELEASE_NUMBER) ) //!< numerical versioning

/**
 * @def MY_GATEWAY_MAX_RECEIVE_LENGTH
 * @brief Max buffersize needed for messages coming from controller.
 */
#ifndef MY_GATEWAY_MAX_RECEIVE_LENGTH
#define MY_GATEWAY_MAX_RECEIVE_LENGTH (64u)
#endif

/**
 * @def MY_GATEWAY_MAX_SEND_LENGTH
 * @brief Taille maximale du tampon des messages envoyés sur le port série.
 */
#ifndef MY_GATEWAY_MAX_SEND_LENGTH
#define MY_GATEWAY_MAX_SEND_LENGTH (64u)
#endif

/**
 * Return this nodes id.
 */
//uint8_t getNodeId(void);
/**
 * @brief Envoie un message en utilisant le routage du réseau maillé.
 * @param message Message à transmettre.
 * @return `true` si l'envoi a atteint le premier nœud de la route.
 */
bool _sendRoute(MyMessage &message);

//bool transportHALReceive(MyMessage *messageReceived, uint8_t* buffer, uint8_t msgLength);

/**
 * @brief Met à jour le maillage et traite les messages entrants.
 * @details À appeler régulièrement dans la boucle principale. Cette fonction maintient
 * également le DHCP sur la passerelle et vérifie périodiquement la connexion des nœuds.
 */
void loopMyRF24Mesh(void);

/**
 * @brief Formate un message MySensors pour le protocole série.
 * @param message Message à convertir.
 * @return Pointeur vers un tampon statique contenant la ligne terminée par `\n`.
 * Le contenu est remplacé à l'appel suivant.
 */
char *protocolMyMessage2Serial(MyMessage &message);

/**
 * @brief Traite un message reçu par la passerelle.
 * @details Les requêtes internes sont traitées localement; les autres messages sont
 * écrits au format MySensors sur le port série.
 * @param message Message reçu.
 */
void processReceivedMessage(MyMessage &message);

/**
 * @brief Recherche et analyse une commande complète reçue sur le port série.
 * @return `true` lorsqu'une ligne complète contenant les cinq champs d'en-tête a été analysée.
 */
bool gatewayTransportAvailable(void);

/**
 * @brief Callback faible appelé lorsqu'un nœud reçoit un message MySensors.
 * @param message Message reçu. Une définition applicative peut remplacer ce callback.
 */
void receive(const MyMessage&) __attribute__((weak));

/**
 * @brief Prépare un message MySensors avec ses champs d'adressage.
 * @param msg Message à initialiser.
 * @param destination Identifiant du nœud destinataire.
 * @param sensor Identifiant du capteur.
 * @param command Commande MySensors.
 * @param type Type de donnée MySensors.
 * @param requestEcho Indique si le destinataire doit renvoyer un écho.
 * @return Référence vers le message initialisé.
 */
static inline MyMessage& build(MyMessage &msg, const uint8_t destination, const uint8_t sensor,
                               const mysensors_command_t command, const uint8_t type, const bool requestEcho = false)
{
	msg.setSender(mesh.getNodeID());
	msg.setDestination(destination);
	msg.setSensor(sensor);
	msg.setType(type);
	msg.setCommand(command);
	msg.setRequestEcho(requestEcho);
	msg.setEcho(false);
	return msg;
}

/**
 * Each node must present all attached sensors before any values can be handled correctly by the controller.
 * It is usually good to present all attached sensors after power-up in setup().
 *
 * @param sensorId Select a unique sensor id for this sensor. Choose a number between 0-254.
 * @param sensorType The sensor type. See sensor typedef in MyMessage.h.
 * @param description A textual description of the sensor.
 * @param requestEcho Set this to true if you want destination node to echo the message back to this node.
 * Default is not to request echo. If set to true, the final destination will echo back the
 * contents of the message, triggering the receive() function on the original node with a copy of
 * the message, with message.isEcho() set to true and sender/destination switched.
 * @return true Returns true if message reached the first stop on its way to destination.
 */
bool present(const uint8_t sensorId, const mysensors_sensor_t sensorType,
             const char *description = "",
             const bool requestEcho = false);
#if !defined(__linux__)
bool present(const uint8_t sensorId, const mysensors_sensor_t sensorType,
             const __FlashStringHelper *description,
             const bool requestEcho = false);
#endif

/**
 * Sends sketch meta information to the gateway. Not mandatory but a nice thing to do.
 * @param name String containing a short Sketch name or NULL if not applicable
 * @param version String containing a short Sketch version or NULL if not applicable
 * @param requestEcho Set this to true if you want destination node to echo the message back to this node.
 * Default is not to request echo. If set to true, the final destination will echo back the
 * contents of the message, triggering the receive() function on the original node with a copy of
 * the message, with message.isEcho() set to true and sender/destination switched.
 * @return true Returns true if message reached the first stop on its way to destination.
 */
bool sendSketchInfo(const char *name, const char *version, const bool requestEcho = false);
#if !defined(__linux__)
bool sendSketchInfo(const __FlashStringHelper *name,
                    const __FlashStringHelper *version,
                    const bool requestEcho = false);
#endif

/**
 * Sends a message to gateway or one of the other nodes in the radio network
 * @param msg Message to send
 * @param requestEcho Set this to true if you want destination node to echo the message back to this node.
 * Default is not to request echo. If set to true, the final destination will echo back the
 * contents of the message, triggering the receive() function on the original node with a copy of
 * the message, with message.isEcho() set to true and sender/destination switched.
 * @return true Returns true if message reached the first stop on its way to destination.
 */
bool send(MyMessage &msg, const bool requestEcho = false);

/**
 * @brief Initialise la radio et connecte le nœud au réseau RF24Mesh.
 * @param nodeID Identifiant logique du nœud; `GATEWAY_ADDRESS` sélectionne la passerelle.
 * @note Pour un nœud capteur, cette fonction réessaie la connexion jusqu'à obtenir une adresse.
 */
void setupMyRF24Mesh(uint8_t nodeID);

#endif