ForestNode W25Q64 one-time formatting patch

Prerequisite:
- The project must already include ForestNode_FlashLog_Diagnostics_Patch.zip.
- This patch overlays Core/Src/main.c only.

What it does:
- Runs FlashLog_Init() normally first.
- Erases the external W25Q64 only if initialization failed specifically
  because no valid metadata was found and data sector 0 was not erased.
- Erases all 2048 x 4096-byte sectors (the full 8 MiB chip).
- Re-runs FlashLog_Init() after a successful erase.
- Exposes progress in Live Expressions:
    flash_format_status
    flash_format_sector
    flash_format_erase_complete
    flash_format_log_reinit_ok

CRITICAL:
- This permanently destroys all existing contents of the W25Q64.
- Before building, ensure all data on the external flash may be erased.
- FORESTNODE_FORMAT_FLASH_ONCE is set to 1U in main.c for this run.
- After a successful format, change it to 0U, rebuild and reflash. Do not
  leave destructive-format code enabled in the operational firmware.

No chip-format operation is performed by an ordinary STM32 reset.
