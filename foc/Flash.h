#ifndef _FLASH_H_
#define _FLASH_H_
#include "main.h"
#include "stm32g4xx_hal_flash_ex.h"

#define STM32_FLASH_SIZE 	128 	 	//所选STM32的FLASH容量大小(单位为K)
#if     STM32_FLASH_SIZE < 256      //设置扇区大小
#define STM_SECTOR_SIZE     1024    //1K字节
#else
#define STM_SECTOR_SIZE	    2048    //2K字节
#endif

#define STM32_FLASH_BASE            0x08000000 		//STM32 FLASH的起始地址
#define FLASH_USER_START_ADDR   ( STM32_FLASH_BASE + STM_SECTOR_SIZE * 96 ) //写Flash的地址，这里从第62页开始
#define FLASH_USER_END_ADDR     ( STM32_FLASH_BASE + STM_SECTOR_SIZE * 128 ) //写Flash的地址，这里以第64页结束

#define FLASH_USER_PARAM_ADDR   ( STM32_FLASH_BASE + STM_SECTOR_SIZE * 94 ) //写Flash的地址，这里从第62页开始


void Flash_Erase(void);
void FlashEraseData(void);
void FlashWriteDataBegin(void);
void FlashWriteData16(uint16_t sdata);
void FlashWriteDataEnd(void);
void Flash_Erase_2K(void);

#endif

