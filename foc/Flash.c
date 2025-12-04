#include "Flash.h"
#include <stdio.h>

static FLASH_EraseInitTypeDef EraseInitStruct;
uint32_t PAGEError = 0;
static uint32_t GetPage(uint32_t Addr)
{
  uint32_t page = 0;
  if (Addr < (FLASH_BASE + FLASH_BANK_SIZE))
  {
    /* Bank 1 */
    page = (Addr - FLASH_BASE) / FLASH_PAGE_SIZE;
  }
  else
  {
    /* Bank 2 */
    page = (Addr - (FLASH_BASE + FLASH_BANK_SIZE)) / FLASH_PAGE_SIZE;
  }
  return page;
}
void Flash_Erase(void)
{
  EraseInitStruct.TypeErase   = FLASH_TYPEERASE_PAGES;
  EraseInitStruct.Page = GetPage(FLASH_USER_START_ADDR);
  EraseInitStruct.NbPages     =16;//1 page 2 k
  EraseInitStruct.Banks = FLASH_BANK_1;
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_OPTVERR);
  if (HAL_FLASHEx_Erase(&EraseInitStruct, &PAGEError) != HAL_OK)
  {
    HAL_FLASH_Lock();
    usb_printf(" Error...1\r\n");
    Error_Handler( );
  }

}
void FlashEraseData(){
  HAL_FLASH_Unlock();	    //解锁
  Flash_Erase( );         //先擦除
  HAL_FLASH_Lock();
  HAL_Delay(100);
}

void FlashWriteDataBegin(){
  HAL_FLASH_Unlock();
}
uint16_t  pBuffer[4];
void FlashWriteData16(uint16_t sdata){
  static uint32_t Address = FLASH_USER_START_ADDR;
  static uint8_t i = 0;
  i++;
  pBuffer[i-1] = sdata;

  if (i<4) return;
  uint64_t data = ((uint64_t)pBuffer[3]<<48) | ((uint64_t)pBuffer[2]<<32) | ((uint64_t)pBuffer[1]<<16)  | ((uint64_t)pBuffer[0]);
  if(HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, Address, data) == HAL_OK)
  {
    Address = Address + 8;  //地址后移4个字节
    i = 0;
  }
}
void  FlashWriteDataEnd(){
  HAL_FLASH_Lock();
}

void Flash_Erase_2K(void)
{
  EraseInitStruct.TypeErase   = FLASH_TYPEERASE_PAGES;
  EraseInitStruct.Page = GetPage(FLASH_USER_PARAM_ADDR);
  EraseInitStruct.NbPages     = 1;
  EraseInitStruct.Banks = FLASH_BANK_1;
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_OPTVERR);
  if (HAL_FLASHEx_Erase(&EraseInitStruct, &PAGEError) != HAL_OK)
  {
    HAL_FLASH_Lock();
    usb_printf(" flash Error...1\r\n");
    Error_Handler( );
  }
}
