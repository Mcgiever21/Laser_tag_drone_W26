
/* This is a primitive driver for the REYAX parts 


*/



#include "main.h" // Or the specific STM32 HAL header for your MCU
#include <string.h>
#include <stdio.h>
#include <stdbool.h>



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
} MessageType;


////  Parse the message type
MessageType parseMessageType(const char *response) {
    if (strstr(response, "+OK") == response) {
        return MESSAGE_TYPE_OK;
    } else if (strstr(response, "+RCV") == response) {
        return MESSAGE_TYPE_RCV;
    } else if (strstr(response, "+ERROR") == response) {
        return MESSAGE_TYPE_ERROR;
    } else if (strstr(response, "+RESET") == response) {
        return MESSAGE_TYPE_RESET;
    } else {
        return MESSAGE_TYPE_UNKNOWN;
    }
}



void initialize_LoRa()
	{
	// LoRa_SendCommand(const char *cmd);
	}

	////////////////////////////////////////////
	// Function to initialize UART (call during setup)
void LoRa_Init(UART_HandleTypeDef uartHandle)
	{
	////////////////////////////////////////////
    // huart1 = *uartHandle;
	}

	////////////////////////////////////////////
	// Function to send AT command and data
void LoRa_SendCommand(UART_HandleTypeDef uartHandle, const char *cmd)
{
	////////////////////////////////////////////
    char buffer[50];
    snprintf(buffer, sizeof(buffer), "%s\r\n", cmd);
    HAL_UART_Transmit(&uartHandle, (uint8_t *)buffer, strlen(buffer), HAL_MAX_DELAY);
	}

	////////////////////////////////////////////
	// Function to receive data
void LoRa_ReceiveResponse(UART_HandleTypeDef uartHandle,  char *responseBuffer, uint16_t maxLength)
{
	////////////////////////////////////////////
    HAL_UART_Receive(&uartHandle, (uint8_t *)responseBuffer, maxLength, HAL_MAX_DELAY);
	}


	////////////////////////////////////////////
void LoRa_SetAddress(UART_HandleTypeDef uartHandle,uint8_t address)
{
	////////////////////////////////////////////
    char command[20];
    snprintf(command, sizeof(command), "AT+ADDRESS=%d", address);
    LoRa_SendCommand(uartHandle,command);
	}

	////////////////////////////////////////////
void LoRa_SetNetworkID(UART_HandleTypeDef uartHandle,uint8_t networkID)
{
	////////////////////////////////////////////
    char command[20];
    snprintf(command, sizeof(command), "AT+NETWORKID=%d", networkID);
    LoRa_SendCommand(uartHandle,command);
	}

	////////////////////////////////////////////
void LoRa_SendMessage(UART_HandleTypeDef uartHandle,uint8_t targetAddress, const char *message)
	{
	////////////////////////////////////////////
    char command[50];
    snprintf(command, sizeof(command), "AT+SEND=%d,%d,%s", targetAddress, strlen(message), message);
    LoRa_SendCommand(uartHandle,command);
	}



void LoRa_SendBuffer(UART_HandleTypeDef uartHandle,uint8_t targetAddress, const uint8_t *dataBuffer, size_t bufferSize)
	{
	// Pass in a buffer pointer and send it.
    char command[50 + bufferSize * 2]; // Allowing space for hex data encoding

    // Convert binary data to a hex string
    char hexData[bufferSize * 2 + 1]; // Each byte becomes two hex chars, plus null terminator
    for (size_t i = 0; i < bufferSize; i++) {
        snprintf(&hexData[i * 2], 3, "%02X", dataBuffer[i]);
    }

    // Construct the command
    snprintf(command, sizeof(command), "AT+SEND=%d,%zu,%s", targetAddress, bufferSize, hexData);

    // Send the command
    LoRa_SendCommand(uartHandle,command);
}


bool LoRa_ReceiveMessage(UART_HandleTypeDef uartHandle,char *messageBuffer, uint16_t bufferLength)
	{
    char response[100];
    LoRa_ReceiveResponse(uartHandle,response, sizeof(response));

    // Check if response is a received message, e.g., "+RCV"
    if (strstr(response, "+RCV")) {
        strncpy(messageBuffer, response, bufferLength);
        return true;
    }
    return false;
}


void setBuffer(uint8_t *buffer, size_t bufferSize, const char *input) {
    size_t inputLength = strlen(input);

    // Ensure input fits in the buffer
    if (inputLength >= bufferSize) {
        inputLength = bufferSize - 1; // Truncate to fit
    }

    // Copy the string into the buffer
    memcpy(buffer, input, inputLength);

    // Add the null terminator
    buffer[inputLength] = '\0';
}
