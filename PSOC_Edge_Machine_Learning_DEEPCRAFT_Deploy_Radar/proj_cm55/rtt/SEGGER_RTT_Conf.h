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


/*********************************************************************
*
*       Defines, configurable
*
**********************************************************************
*/

/* PSE84 CM55 uses 3 NVIC priority bits (shifted left by 5).
 * Set BASEPRI lock threshold to priority 3 (0x60) so RTT writes from
 * thread mode never mask Radar GPIO IRQ (priority 1) or SPI IRQ (priority 2).
 * Note: Do not call SEGGER_RTT_Write() from ISRs with priority < 3. */
#define SEGGER_RTT_MAX_INTERRUPT_PRIORITY         (0x60)

#endif
/*************************** End of file ****************************/
