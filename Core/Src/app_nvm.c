#include "app_nvm.h"

#include <stddef.h>

#include "stm32f4xx_hal.h"

// Flash sector definitions for STM32F401 (RM0368)
// Sector 5: 128 KiB @ 0x08020000

#define APP_NVM_SECTOR FLASH_SECTOR_5
#define APP_NVM_BASE   0x08020000u

static const app_config_t *const nvm_cfg = (const app_config_t *)APP_NVM_BASE;

// Standard CRC-32 (Ethernet, polynomial 0x04C11DB7, reflected 0xEDB88320)
uint32_t app_nvm_crc32(const void *data, uint32_t len) {
  const uint8_t *p = (const uint8_t *)data;
  uint32_t crc = 0xFFFFFFFFu;
  for (uint32_t i = 0; i < len; i++) {
    crc ^= (uint32_t)p[i];
    for (uint8_t b = 0; b < 8; b++) {
      uint32_t mask = -(crc & 1u);
      crc = (crc >> 1) ^ (0xEDB88320u & mask);
    }
  }
  return ~crc;
}

static bool cfg_is_valid(const app_config_t *cfg) {
  if (!cfg) return false;
  if (cfg->magic != APP_CONFIG_MAGIC) return false;
  if (cfg->version != APP_CONFIG_VERSION) return false;
  const uint32_t calc = app_nvm_crc32(cfg, (uint32_t)offsetof(app_config_t, crc32));
  return (calc == cfg->crc32);
}

bool app_nvm_load(app_config_t *out) {
  if (!out) return false;
  if (cfg_is_valid(nvm_cfg)) {
    *out = *nvm_cfg;
    return true;
  }
  app_config_set_defaults(out);
  return false;
}

bool app_nvm_save(const app_config_t *cfg_in) {
  if (!cfg_in) return false;

  app_config_t cfg = *cfg_in;
  cfg.magic = APP_CONFIG_MAGIC;
  cfg.version = APP_CONFIG_VERSION;
  cfg.crc32 = app_nvm_crc32(&cfg, (uint32_t)offsetof(app_config_t, crc32));

  HAL_FLASH_Unlock();

  // Clear lingering error flags from previous operations
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR |
                         FLASH_FLAG_PGSERR);

  FLASH_EraseInitTypeDef erase = {0};
  uint32_t sector_error = 0;
  erase.TypeErase = FLASH_TYPEERASE_SECTORS;
  erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  erase.Sector = APP_NVM_SECTOR;
  erase.NbSectors = 1;
  if (HAL_FLASHEx_Erase(&erase, &sector_error) != HAL_OK) {
    HAL_FLASH_Lock();
    return false;
  }

  // Program word by word
  const uint32_t *src = (const uint32_t *)&cfg;
  uint32_t addr = APP_NVM_BASE;
  const uint32_t words = (uint32_t)((sizeof(app_config_t) + 3u) / 4u);
  for (uint32_t i = 0; i < words; i++) {
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, src[i]) != HAL_OK) {
      HAL_FLASH_Lock();
      return false;
    }
    addr += 4u;
  }

  HAL_FLASH_Lock();

  // Read-back validation (guards against partial programming)
  return cfg_is_valid(nvm_cfg);
}
