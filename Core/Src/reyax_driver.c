
/* This is a primitive driver for the REYAX parts 


*/



#include "main.h" // Or the specific STM32 HAL header for your MCU
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include "reyax_driver.h"
#include "cmsis_os.h"
extern osSemaphoreId_t got_messageHandle;
extern uint8_t alphabyteReceived;
extern uint8_t betabyteReceived;
extern UART_HandleTypeDef *alphaUART,*betaUART;

////  Parse the message type
messageType parseMessageType(const char *response) {
    if (strstr(response, "+OK") == response) {
        return OK_MSG;
    } else if (strstr(response, "+RCV") == response) {
        return RCV_MSG;
    } else if (strstr(response, "+ERROR") == response) {
        return ERROR_MSG;
    } else if (strstr(response, "+RESET") == response) {
        return RESET_MSG;
    } else {
        return UNKNOWN_MSG;
    }
}



void sliceString(const char *data, char *result, int start, int length) {
    // Copy the specified substring to result
    strncpy(result, data + start, length);
    result[length] = '\0';  // Null-terminate the result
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
void LoRa_SendCommand(UART_HandleTypeDef *uartHandle, const char *cmd)
{
	////////////////////////////////////////////
    char buffer[50];
   // uint8_t *byte_in_add;
    snprintf(buffer, sizeof(buffer), "%s\r\n", cmd);
    // Turn on the receive interrupt everyt time a message gets sent
    // so the OK can get back
    // Take the semaphore.  When there's a full message, it will be released
    // osSemaphoreAcquire(got_messageHandle, osWaitForever);
    HAL_UART_Receive_IT(uartHandle, &alphabyteReceived, 1);
    HAL_UART_Transmit(uartHandle, (uint8_t *)buffer, strlen(buffer), HAL_MAX_DELAY);
    // osSemaphoreAcquire(got_messageHandle, osWaitForever);
	//if (receivedElement.theType == OK_MSG) {
		// osSemaphoreRelease(got_messageHandle);
    HAL_Delay(200);
	printf("Waited 200ms \r\n");

    // Wait for the OK

//    	return;
//    else
//    	printf("No OK back from command\n");

	}

	////////////////////////////////////////////
	// Function to receive data
void LoRa_ReceiveResponse(UART_HandleTypeDef *uartHandle,  char *responseBuffer, uint16_t maxLength)
{
	////////////////////////////////////////////
    // HAL_UART_Receive_IT(&huart1, &alphabyteReceived, 1);
	}


	////////////////////////////////////////////
void LoRa_SetAddress(UART_HandleTypeDef *uartHandle,uint8_t address)
{
	////////////////////////////////////////////
    char command[20];
    snprintf(command, sizeof(command), "AT+ADDRESS=%d", address);
    LoRa_SendCommand(uartHandle,command);
	}

	////////////////////////////////////////////
void LoRa_SetNetworkID(UART_HandleTypeDef *uartHandle,uint8_t networkID)
{
	////////////////////////////////////////////
    char command[20];
    snprintf(command, sizeof(command), "AT+NETWORKID=%d", networkID);
    LoRa_SendCommand(uartHandle,command);
	}

	////////////////////////////////////////////
void LoRa_SendMessage(UART_HandleTypeDef *uartHandle,uint8_t targetAddress, const char *message)
	{
	////////////////////////////////////////////
    char command[50];
    snprintf(command, sizeof(command), "AT+SEND=%d,%d,%s", targetAddress, strlen(message), message);
    LoRa_SendCommand(uartHandle,command);
	}



void LoRa_SendBuffer(UART_HandleTypeDef *uartHandle,uint8_t targetAddress, const uint8_t *dataBuffer, size_t bufferSize)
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


bool LoRa_ReceiveMessage(UART_HandleTypeDef *uartHandle,char *messageBuffer, uint16_t bufferLength)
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


void setBuffer(char *buffer, size_t bufferSize, const char *input) {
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

MessageQueueElement processReceivedData(const char *data) {

		/* Look at the buffer, known to have been terminated by the \n\r, and get
		 * message type and actual message and return a queue element
		 */

        int senderAddress = 0;
        int messageLength = 0;
        char message[100] = {0};  // Adjust size as needed
        int rssi = 0;
        int snr = 0;
        messageType theMessageType;
		MessageQueueElement    theQueueElement;

    // Check for AT commands first
    if (strncmp(data, "+OK", 3) == 0) {
        printf("AT Command Response: OK\n");
        theMessageType = OK_MSG;
        strncpy(theQueueElement.theBuffer,data+4,MAX_MESSAGE_LENGTH);
    // strncpy(theQueueElement.theBuffer, message, MAX_MESSAGE_LENGTH - 1);

    } else if (strncmp(data, "+ERROR", 6) == 0) {
        printf("AT Command Response: ERROR\n");
        theMessageType = ERROR_MSG;
        strncpy(theQueueElement.theBuffer,data+7,MAX_MESSAGE_LENGTH);

    } else if (strncmp(data, "+RESET", 6) == 0) {
        printf("AT Command Response: RESET\n");
        theMessageType = RESET_MSG;
        strncpy(theQueueElement.theBuffer,data+7,MAX_MESSAGE_LENGTH);

    } else if (strncmp(data, "+RCV=", 5) == 0) {
        theMessageType = RCV_MSG;
        strncpy(theQueueElement.theBuffer,data+6,MAX_MESSAGE_LENGTH);

        // Parse the LoRa message
        if (sscanf(data, "+RCV=%d,%d,%[^,],%d,%d", &senderAddress, &messageLength, message, &rssi, &snr) == 5) {
            printf("LoRa Message Received:\n");
            printf("  Sender Address: %d\n", senderAddress);
            printf("  Message Length: %d\n", messageLength);
            printf("  Message: %s\n", message);
            printf("  RSSI: %d\n", rssi);
            printf("  SNR: %d\n", snr);

            // Process the message as needed
        } else {
            printf("Invalid LoRa message format: %s\n", data);
        }
    } else {
        // Handle unknown responses or commands
        printf("Unknown data received: %s\n", data);
    }
    theQueueElement.theType    = theMessageType;
    return theQueueElement;
}


