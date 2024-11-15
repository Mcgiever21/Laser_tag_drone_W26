/*
 * reyax_driver.c
 *
 *  Created on: Nov 14, 2024
 *      Author: lynnrwatson
 */

#ifndef INC_REYAX_DRIVER_C_
#define INC_REYAX_DRIVER_C_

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
