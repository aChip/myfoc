//
// Created by SoleXY on 2023/8/11.
//
#include "usb_api.h"



#include "usbd_cdc_if.h"
#include "main.h"
#include "stdarg.h"
#include "stdint.h"
#include "stdbool.h"


extern uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];
extern uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];


extern USBD_HandleTypeDef hUsbDeviceFS;

void usb_printf(const char *format, ...)
{
  va_list args;
  uint32_t length;
  va_start(args, format);
  length = vsnprintf((char *)UserTxBufferFS, APP_TX_DATA_SIZE, (char *)format, args);
  va_end(args);
  CDC_Transmit_FS(UserTxBufferFS, length);
}
void ShellDecode(uint8_t* Buf, uint32_t Len) {
  //
  if (Len < 5) return;

  // 
  if (Buf[Len - 2] == '\r' && Buf[Len - 1] == '\n') {
    //
    Buf[Len-2] = '\0';

    // 
    if (Buf[0] == 'S' && Buf[1] == ' ') {
      // 
      char *num_str = (char*)(Buf + 2);

      // 
      char *end_ptr;
      long parsed_value = strtol(num_str, &end_ptr, 10);

      // 
      if (*end_ptr == '\0') {  // 
        //
        if (parsed_value >= INT32_MIN && parsed_value <= INT32_MAX) {
          int32_t speed = (int32_t)parsed_value;
          //
          SetTarSpeed(speed);
          // 
          usb_printf("Received speed: %d\r\n", speed);
        }
      }
    }
    // 
    else if (Buf[0] == 'L' && Buf[1] == ' ') {
      // 
      char *num_str = (char*)(Buf + 2);

      // 
      char *end_ptr;
      long parsed_value = strtol(num_str, &end_ptr, 10);

      // 
      if (*end_ptr == '\0') {  // 
        // 
        if (parsed_value >= INT32_MIN && parsed_value <= INT32_MAX) {
          int32_t location = (int32_t)parsed_value;
          // 
          SetTarLocation(location);
          //
          usb_printf("Received location: %d\r\n", location);
        }
      }
    }
  }
}



//void ShellDecode(uint8_t* Buf, uint32_t Len){
//  if ((Buf[Len - 2] == '\r') && (Buf[Len - 1] == '\n')){
//    Buf[Len-2] =  0;
////    CMD_CTR.run(Buf);
////    usb_printf("%s\r\n",Buf);
//  }
//}




