//
// Created by SoleXY on 2023/8/11.
//

#ifndef DFJK_FX_BASEDRIVE_USB_API_H_
#define DFJK_FX_BASEDRIVE_USB_API_H_


#include "stdint.h"


void usb_printf(const char *format, ...);
void ShellDecode(uint8_t* Buf, uint32_t Len);


#endif //DFJK_FX_BASEDRIVE_USB_API_H_
