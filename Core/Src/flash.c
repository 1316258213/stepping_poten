#include "flash.h"
#include <stdio.h>
#include <string.h>

// Helper check for NULL
#ifndef NULL
#define NULL ((void *)0)
#endif

// flash_addr: flash_addr to read, must be divided by 2
// pDataOut : addr to store the data read from flash_addr
// len      : data length to read
int ReadShortDataFromFlash(uint32_t flash_addr, int16_t *pDataOut, int len)
{
    int idx = 0;
    int addr_offset = 0;
    if( pDataOut == NULL ) {
        return 0;
    }
    for(idx = 0; idx < len; idx++, addr_offset += 2) {
        pDataOut[idx] = *(__IO int16_t*)(flash_addr + addr_offset);
    }
    return idx;
}

// addr  : addr to write
// pData : address of the data
// len   : length of data to write , in short
void WriteShortDataToFlash(uint32_t flash_addr, int16_t *pData, int len)
{
    int idx = 0;
    int offset = 0;
    FLASH_EraseInitTypeDef EraseInitStruct;
    uint32_t PageError = 0;

    HAL_FLASH_Unlock();

    // Clear flags. Flags might be different for different series, checking for F1
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPERR);

    // Fill EraseInit structure
    EraseInitStruct.TypeErase   = FLASH_TYPEERASE_PAGES;
    EraseInitStruct.PageAddress = flash_addr;
    EraseInitStruct.NbPages     = 1;

    if (HAL_FLASHEx_Erase(&EraseInitStruct, &PageError) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return;
    }

    for( idx = 0; idx < len; idx++, offset += 2) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, flash_addr + offset, (uint16_t)*(pData + idx)) != HAL_OK)
        {
             break;
        }
    }
    HAL_FLASH_Lock();
}

void WriteWordDataToFlash(uint32_t Address, uint32_t Data)
{
    FLASH_EraseInitTypeDef EraseInitStruct;
    uint32_t PageError = 0;

    HAL_FLASH_Unlock();

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPERR);

    EraseInitStruct.TypeErase   = FLASH_TYPEERASE_PAGES;
    EraseInitStruct.PageAddress = Address;
    EraseInitStruct.NbPages     = 1;

    if (HAL_FLASHEx_Erase(&EraseInitStruct, &PageError) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return;
    }

    HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, Address, Data);

    HAL_FLASH_Lock();
}
