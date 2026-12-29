/**
 * \addtogroup CiA402appl CiA402 Sample Application
 * @{
 */

/**
\file cia402appl.h
\author EthercatSSC@beckhoff.com
\brief CiA402 specific defines; objects; Axes structure

\version 5.11

<br>Changes to version V5.01:<br>
V5.11 CiA402 1: "append padding byte to ""csv/csp"" process data (basic process data has odd word length), add pack directive"<br>
V5.11 COE1: update invalid end entry in the object dictionaries (error with some compilers)<br>
<br>Changes to version - :<br>
V5.01 : Start file change log
 */
#ifndef _CIA402_H_
#define _CIA402_H_

/*-----------------------------------------------------------------------------------------
------
------    Includes
------
-----------------------------------------------------------------------------------------*/
#include "objdef.h"
extern TOBJECT OBJMEM ApplicationObjDic[];
extern void APPL_Application(void);
#if EXPLICIT_DEVICE_ID
extern UINT16 APPL_GetDeviceID(void);
#endif

extern void   APPL_AckErrorInd(UINT16 stateTrans);
extern UINT16 APPL_StartMailboxHandler(void);
extern UINT16 APPL_StopMailboxHandler(void);
extern UINT16 APPL_StartInputHandler(UINT16 *pIntMask);
extern UINT16 APPL_StopInputHandler(void);
extern UINT16 APPL_StartOutputHandler(void);
extern UINT16 APPL_StopOutputHandler(void);

extern UINT16 APPL_GenerateMapping(UINT16 *pInputSize,UINT16 *pOutputSize);
extern void APPL_InputMapping(UINT16* pData);
extern void APPL_OutputMapping(UINT16* pData);

#endif
