/*
 * reyax_driver.c
 *
 *  Created on: Nov 14, 2024
 *      Author: lynnrwatson
 */

#ifndef INC_REYAX_DRIVER_C_
#define INC_REYAX_DRIVER_C_





// Incoming messages are going to be one of the following types:
// See the documentation at:  Documents/LoRa-AT-Command-RYLR40x_RYLR89x_EN-8.pdf
typedef enum {
    MESSAGE_TYPE_OK,         // +OK
    MESSAGE_TYPE_RCV,        // +RCV
    MESSAGE_TYPE_ERROR,      // +ERROR
    MESSAGE_TYPE_RESET,      // +RESET
    MESSAGE_TYPE_READY,      // +READY
    MESSAGE_TYPE_ADDRESS,    // +ADDRESS
    MESSAGE_TYPE_NETWORK,    // +NETWORK
    MESSAGE_TYPE_SEND,       // +SEND
    MESSAGE_TYPE_FACTORY,    // +FACTORY
    MESSAGE_TYPE_UNKNOWN     // Unknown or unsupported type
} messageType;

// Now a Queue in which each element is a structure that has the messageType and the messageData

#define MAX_MESSAGE_LENGTH 100 // Maximum length of the message string

// Define the structure for queue elements
typedef struct {
    messageType type;                // The message type
    char *messagebuf;              //  pointer to the message buffer
} MessageQueueElement;


//  Prototype declaration
messageType parseMessageType(const char *response);
void initialize_LoRa();
void LoRa_Init(UART_HandleTypeDef uartHandle);
void LoRa_SendCommand(UART_HandleTypeDef uartHandle, const char *cmd);
void LoRa_ReceiveResponse(UART_HandleTypeDef uartHandle,  char *responseBuffer, uint16_t maxLength);
void LoRa_SetAddress(UART_HandleTypeDef uartHandle,uint8_t address);
void LoRa_SetNetworkID(UART_HandleTypeDef uartHandle,uint8_t networkID);
void LoRa_SendMessage(UART_HandleTypeDef uartHandle,uint8_t targetAddress, const char *message);
void LoRa_SendBuffer(UART_HandleTypeDef uartHandle,uint8_t targetAddress, const uint8_t *dataBuffer, size_t bufferSize);
void setBuffer(uint8_t *buffer, size_t bufferSize, const char *input);


#endif /* INC_REYAX_DRIVER_C_ */
