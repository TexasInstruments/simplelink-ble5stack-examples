/******************************************************************************

@file  app_extctrl_time_sync.c

@brief This file implements the extctrl time sync module. It registers
       the TIME_SYNC_CMD_INIT command with the extctrl dispatcher and
       sends APP_EXTCTRL_TIME_SYNC_INIT_DONE to the external host once
       PADV sync is established.

Group: WCS, BTS
Target Device: cc23xx

******************************************************************************

 Copyright (c) 2024-2026, Texas Instruments Incorporated
 All rights reserved.

 Redistribution and use in source and binary forms, with or without
 modification, are permitted provided that the following conditions
 are met:

 *  Redistributions of source code must retain the above copyright
    notice, this list of conditions and the following disclaimer.

 *  Redistributions in binary form must reproduce the above copyright
    notice, this list of conditions and the following disclaimer in the
    documentation and/or other materials provided with the distribution.

 *  Neither the name of Texas Instruments Incorporated nor the names of
    its contributors may be used to endorse or promote products derived
    from this software without specific prior written permission.

 THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

******************************************************************************


*****************************************************************************/

#ifdef TIME_SYNC
/*********************************************************************
 * INCLUDES
 */
#include "ti/ble/app_util/framework/bleapputil_extctrl_dispatcher.h"
#include "app_extctrl_time_sync.h"
#include "ti/ble/app_util/framework/bleapputil_time_sync.h"
#include <string.h>

/*********************************************************************
 * PROTOTYPES
 */
static void TimeSyncExtCtrl_commandParser(uint8_t *pData);
void TimeSyncExtCtrl_initDoneHandler(void);
static void TimeSyncExtCtrl_sendErrEvt(uint8_t errCode, uint8_t cmdOp);
static void TimeSyncExtCtrl_extHostEvtHandler(uint8_t *pData, uint16_t dataLen);

/*********************************************************************
 * GLOBALS
 */
static ExtCtrlHost_eventHandler_t gExtHostEvtHandler = NULL;

/*********************************************************************
 * FUNCTIONS
 */

/*********************************************************************
 * @fn      TimeSyncExtCtrl_commandParser
 *
 * @brief   Parse incoming extctrl commands for the time sync module.
 *
 * @param   pData - pointer to appMsg_t from the dispatcher.
 *
 * @return  None
 */
static void TimeSyncExtCtrl_commandParser(uint8_t *pData)
{
  if (pData != NULL)
  {
    appMsg_t *appMsg = (appMsg_t *)pData;
    bStatus_t status = SUCCESS;

    switch (appMsg->cmdOp)
    {
      case TIME_SYNC_CMD_INIT:
      {
        status = BLEAppUtil_timeSyncStart();
        break;
      }

      default:
      {
        status = FAILURE;
        break;
      }
    }

    if (status != SUCCESS)
    {
      TimeSyncExtCtrl_sendErrEvt(status, appMsg->cmdOp);
    }
  }
}

/*********************************************************************
 * @fn      TimeSyncExtCtrl_initDoneHandler
 *
 * @brief   Sends APP_EXTCTRL_TIME_SYNC_INIT_DONE to the external host.
 *
 *
 * @param   None
 *
 * @return  None
 */
void TimeSyncExtCtrl_initDoneHandler(void)
{
  AppExtCtrlTimeSyncInitDoneEvt_t evt;
  evt.event = APP_EXTCTRL_TIME_SYNC_INIT_DONE;

  // Send the event to the external host.
  TimeSyncExtCtrl_extHostEvtHandler((uint8_t *)&evt, sizeof(AppExtCtrlTimeSyncInitDoneEvt_t));
}

/*********************************************************************
 * @fn      TimeSyncExtCtrl_sendErrEvt
 *
 * @brief   Send a failure event to the external host.
 *
 * @param   errCode - error code.
 * @param   cmdOp   - command opcode that failed.
 *
 * @return  None
 */
static void TimeSyncExtCtrl_sendErrEvt(uint8_t errCode, uint8_t cmdOp)
{
  AppExtCtrlErrorEvent_t errEvt;
  errEvt.event        = APP_EXTCTRL_FAILURE;
  errEvt.cmdOp        = cmdOp;
  errEvt.appSpecifier = APP_SPECIFIER_TIME_SYNC;
  errEvt.errCode      = errCode;

  TimeSyncExtCtrl_extHostEvtHandler((uint8_t *)&errEvt, sizeof(AppExtCtrlErrorEvent_t));
}

/*********************************************************************
 * @fn      TimeSyncExtCtrl_extHostEvtHandler
 *
 * @brief   Forward an event to the external control host.
 *
 * @param   pData   - pointer to event data.
 * @param   dataLen - data length.
 *
 * @return  None
 */
static void TimeSyncExtCtrl_extHostEvtHandler(uint8_t *pData, uint16_t dataLen)
{
  if (gExtHostEvtHandler != NULL && pData != NULL)
  {
    gExtHostEvtHandler(pData, dataLen);
  }
}

/*********************************************************************
 * @fn      AppExtctrlTimeSync_start
 *
 * @brief   Register the time sync extctrl module with the dispatcher
 *          and subscribe to PADV sync established events.
 *
 * @return  SUCCESS/FAILURE
 */
bStatus_t AppExtctrlTimeSync_start(void)
{
  bStatus_t status = SUCCESS;

  gExtHostEvtHandler = Dispatcher_registerMsgHandler(APP_SPECIFIER_TIME_SYNC,
                                                     &TimeSyncExtCtrl_commandParser,
                                                     APP_CAP_TIME_SYNC);

  BLEAppUtil_timeSyncRegisterInitDoneCb(TimeSyncExtCtrl_initDoneHandler);

  return status;
}

#endif // TIME_SYNC