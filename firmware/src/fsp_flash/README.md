Renesas FSP data flash driver (`r_flash_hp`), copied unchanged from the FSP 6.7.0 pack (the e2 studio install's
`ble_glove` project) because the project's FSP configuration (RASC) has no flash module, and this build runs RASC as a
no-op. Used only by `src/session_log_flash.c` for the session history in the 4 KB data flash. Every BSP feature the
driver uses exists in this project's FSP 6.6.0 BSP for the RA6E2 (checked). `r_flash_hp_cfg.h`: data flash on,
code flash programming off (so no code runs from RAM). If the flash module is ever added in RASC, delete this folder.
