/*********************************************************************
*                   (c) SEGGER Microcontroller GmbH                  *
*                        The Embedded Experts                        *
*                           www.segger.com                           *
**********************************************************************
*                                                                    *
*        SEGGER RTT * Real Time Transfer for embedded targets        *
*                  https://github.com/SEGGERMicro/RTT                *
*                                                                    *
**********************************************************************

---------------------------END-OF-HEADER------------------------------
Purpose : User configuration file for RTT.
          For available configuration,
          refer to SEGGER_RTT_ConfDefaults.h.

----------------------------------------------------------------------
*/

#ifndef SEGGER_RTT_CONF_H
#define SEGGER_RTT_CONF_H

//
// vlsid project change: use the C implementation of SEGGER_RTT_WriteSkipNoLock
// instead of SEGGER_RTT_ASM_ARMv7M.S, so no assembly file is needed in the build.
//
#ifndef RTT_USE_ASM
  #define RTT_USE_ASM (0)
#endif


/*********************************************************************
*
*       Defines, configurable
*
**********************************************************************
*/

//
// vlsid project change: 8 KB up-buffer. Recording sends ~6-8 KB/s of 100 Hz data lines,
// so this gives about a second of slack if the PC side is slow (default is 1 KB).
//
#ifndef BUFFER_SIZE_UP
  #define BUFFER_SIZE_UP (8192)
#endif

#endif
/*************************** End of file ****************************/
