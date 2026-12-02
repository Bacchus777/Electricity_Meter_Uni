
#include "AF.h"
#include "OSAL.h"
#include "OSAL_Clock.h"
#include "OSAL_PwrMgr.h"
#include "ZComDef.h"
#include "ZDApp.h"
#include "ZDObject.h"
#include "math.h"
#include <stdint.h>
#include <stdlib.h>

#include "nwk_util.h"
#include "zcl.h"
#include "zcl_app.h"
#include "zcl_diagnostic.h"
#include "zcl_general.h"
#include "zcl_ms.h"
//#include "zcl_se.h"
#include "zcl_electrical_measurement.h"

#include "bdb.h"
#include "bdb_interface.h"

#include "gp_interface.h"

#include "Debug.h"

#include "OnBoard.h"

#include "commissioning.h"
#include "factory_reset.h"

#include "ds18b20.h"

/* HAL */
#include "hal_drivers.h"
#include "hal_key.h"
#include "hal_led.h"
#include "mercury200.h"
#include "mercury230.h"
#include "kaskad_1_mt.h"
#include "mercury_spodes.h"
#include "neva_mt.h"
#include "utils.h"
#include "version.h"

#if defined (OTA_CLIENT) && (OTA_CLIENT == TRUE)
  #include "zcl_ota.h"
  #include "hal_ota.h"
#endif

/*********************************************************************
 * MACROS
 */

/*********************************************************************
 * CONSTANTS
 */

/*********************************************************************
 * TYPEDEFS
 */
 
/*********************************************************************
 * GLOBAL VARIABLES
 */
byte    zclApp_TaskID;
uint16  OldDeviceModel = DEV_MERCURY_1PH;

uint8 SeqNum = 0;
//afAddrType_t inderect_DstAddr = {.addrMode = (afAddrMode_t)Addr16Bit, .endPoint = 1, .addr.shortAddr = 0};
  
/*********************************************************************
 * GLOBAL FUNCTIONS
 */
void user_delay_ms(uint32_t period);
void user_delay_ms(uint32_t period) { MicroWait(period * 1000); }
/*********************************************************************
 * LOCAL VARIABLES
 */

#if defined (OTA_CLIENT) && (OTA_CLIENT == TRUE)
  #define DEVICE_POLL_RATE                 8000   // Poll rate for end device
#endif

/* SPODES: interval between protocol steps inside one poll session */
#define SPODES_STEP_MS                   250
/* delay before retrying a completely failed SPODES session */
#define SPODES_RETRY_MS                  5000

/* Mercury 200/206 answers in 60-95 ms (measured from log_mer_206), so the
 * shared 500 ms tick wastes most of the poll time: six phases took 3 s while
 * the meter needs about 80 ms per exchange. */
#define MERCURY_1PH_STEP_MS              200
/* tick used by the drives whose meter needs the long pause (Kaskad, Mercury
 * 230 three-phase) */
#define METER_DEFAULT_STEP_MS            500

/*********************************************************************
 * LOCAL FUNCTIONS
 */
static void zclApp_BasicResetCB(void);
static ZStatus_t zclApp_ReadWriteAuthCB(afAddrType_t *srcAddr, zclAttrRec_t *pAttr, uint8 oper);
#if defined (OTA_CLIENT) && (OTA_CLIENT == TRUE)
  static void zclApp_ProcessOTAMsgs( zclOTA_CallbackMsg_t* pMsg );
#endif

static void zclApp_RestoreAttributesFromNV(void);
static void zclApp_SaveAttributesToNV(void);

static void zclApp_Report(void);
static void zclApp_ReadMeter(void);
static void zclApp_ReadMercury_1ph(void);
static void zclApp_ReadMercury_3ph(void);
static void zclApp_ReadKaskad1MT(void);
static void zclApp_ReadMercurySpodes(void);

static void zclApp_ReadNeva(void);

static void zclApp_PublishValues(const current_values_t *values, const char *tag);

/* Sends ZCL Report Attributes of one cluster to the coordinator directly */
static void zclApp_SendCluster(uint16 cluster);

static void zclApp_HandleKeys(byte portAndAction, byte keyCode);

static void zclApp_InitMeterUart(uint16 baudrate);

static void zclApp_SetDeviceModel(uint8 DeviceModel);

/*********************************************************************
 * ZCL General Profile Callback table
 */
static zclGeneral_AppCallbacks_t zclApp_CmdCallbacks = {
    zclApp_BasicResetCB, // Basic Cluster Reset command
    NULL,                // Identify Trigger Effect command
    NULL,                // On/Off cluster commands
    NULL,                // On/Off cluster enhanced command Off with Effect
    NULL,                // On/Off cluster enhanced command On with Recall Global Scene
    NULL,                // On/Off cluster enhanced command On with Timed Off
    NULL,                // RSSI Location command
    NULL                 // RSSI Location Response command
};

void zclApp_Init(byte task_id) {
    HalLedSet(HAL_LED_ALL, HAL_LED_MODE_BLINK);

    zclApp_RestoreAttributesFromNV();
    zclApp_InitMeterUart(HAL_UART_BR_9600);
    zclApp_TaskID = task_id;

    bdb_RegisterSimpleDescriptor(&zclApp_FirstEP);
    zclGeneral_RegisterCmdCallbacks(zclApp_FirstEP.EndPoint, &zclApp_CmdCallbacks);
    zcl_registerAttrList(zclApp_FirstEP.EndPoint, zclApp_AttrsCount_FirstEP, zclApp_Attrs_FirstEP);
    zcl_registerReadWriteCB(zclApp_FirstEP.EndPoint, NULL, zclApp_ReadWriteAuthCB);
    
    bdb_RegisterSimpleDescriptor(&zclApp_SecondEP);
    zclGeneral_RegisterCmdCallbacks(zclApp_SecondEP.EndPoint, &zclApp_CmdCallbacks);
    zcl_registerAttrList(zclApp_SecondEP.EndPoint, zclApp_AttrsCount_SecondEP, zclApp_Attrs_SecondEP);
    zcl_registerReadWriteCB(zclApp_SecondEP.EndPoint, NULL, zclApp_ReadWriteAuthCB);

    /* Reporting is sent directly from zclApp_SendCluster(): BDB_REPORTING is
     * disabled in preinclude.h, so no default records are added here. */

    zcl_registerForMsg(zclApp_TaskID);


    RegisterForKeys(zclApp_TaskID);

    LREP("Build %s \r\n", zclApp_DateCodeNT);

    zclApp_SetDeviceModel(zclApp_Config.DeviceModel);

    osal_start_reload_timer(zclApp_TaskID, APP_REPORT_EVT, zclApp_Config.MeasurementPeriod * 1000);

  #if defined (OTA_CLIENT) && (OTA_CLIENT == TRUE)
      // Register for callback events from the ZCL OTA
      zclOTA_Register(zclApp_TaskID);
  #endif
}

static void zclApp_HandleKeys(byte portAndAction, byte keyCode) {
    LREP("zclApp_HandleKeys portAndAction=0x%X keyCode=0x%X\r\n", portAndAction, keyCode);
    zclFactoryResetter_HandleKeys(portAndAction, keyCode);
    zclCommissioning_HandleKeys(portAndAction, keyCode);
    if (portAndAction & HAL_KEY_PRESS) {
        LREPMaster("Key press\r\n");
        zclApp_Report();
    }
}

static void zclApp_InitMeterUart(uint16 baudrate) {
    LREPMaster("Initializing Mercury UART \r\n");
    halUARTCfg_t halUARTConfig;
    halUARTConfig.configured = TRUE;
    halUARTConfig.baudRate = baudrate;
    halUARTConfig.flowControl = FALSE;
    halUARTConfig.flowControlThreshold = 48; // this parameter indicates number of bytes left before Rx Buffer
                                             // reaches maxRxBufSize
    halUARTConfig.idleTimeout = 10;          // this parameter indicates rx timeout period in millisecond
    halUARTConfig.rx.maxBufSize = 15;
    halUARTConfig.tx.maxBufSize = 15;
    halUARTConfig.intEnable = TRUE;
    halUARTConfig.callBackFunc = NULL;
    HalUARTInit();
    if (HalUARTOpen(METER_PORT, &halUARTConfig) == HAL_UART_SUCCESS) {
        LREPMaster("Initialized Mercury UART \r\n");
    }
}

uint16 zclApp_event_loop(uint8 task_id, uint16 events) {
    LREP("events 0x%x \r\n", events);
    if (events & SYS_EVENT_MSG) {
        afIncomingMSGPacket_t *MSGpkt;
        while ((MSGpkt = (afIncomingMSGPacket_t *)osal_msg_receive(zclApp_TaskID))) {
            LREP("MSGpkt->hdr.event 0x%X clusterId=0x%X\r\n", MSGpkt->hdr.event, MSGpkt->clusterId);
            switch (MSGpkt->hdr.event) {
            case KEY_CHANGE:
                zclApp_HandleKeys(((keyChange_t *)MSGpkt)->state, ((keyChange_t *)MSGpkt)->keys);
                break;

            case ZCL_INCOMING_MSG:
                if (((zclIncomingMsg_t *)MSGpkt)->attrCmd) {
                    osal_mem_free(((zclIncomingMsg_t *)MSGpkt)->attrCmd);
                }
                break;
#if defined (OTA_CLIENT) && (OTA_CLIENT == TRUE)
            case ZCL_OTA_CALLBACK_IND:
                zclApp_ProcessOTAMsgs( (zclOTA_CallbackMsg_t*)MSGpkt  );
                break;
#endif

            default:
                break;
            }

            // Release the memory
            osal_msg_deallocate((uint8 *)MSGpkt);
        }
        // return unprocessed events
        return (events ^ SYS_EVENT_MSG);
    }
    if (events & APP_REPORT_EVT) {
        LREPMaster("APP_REPORT_EVT\r\n");
        zclApp_Report();
        return (events ^ APP_REPORT_EVT);
    }

    if (events & APP_SAVE_ATTRS_EVT) {
        LREPMaster("APP_SAVE_ATTRS_EVT\r\n");
        zclApp_SaveAttributesToNV();
        return (events ^ APP_SAVE_ATTRS_EVT);
    }
    if (events & APP_READ_SENSORS_EVT) {
        LREPMaster("APP_READ_SENSORS_EVT\r\n");
        zclApp_ReadMeter();
        return (events ^ APP_READ_SENSORS_EVT);
    }
    return 0;
}

static void zclApp_ReadMeter(void) 
{
  switch (zclApp_Config.DeviceModel){
  case DEV_MERCURY_1PH:
    zclApp_ReadMercury_1ph();
    break;
  case DEV_MERCURY_3PH:
    zclApp_ReadMercury_3ph();
    break;
  case DEV_KASCAD_1:
    zclApp_ReadKaskad1MT();
    break;
  case DEV_MERCURY_1PH_SPODES:
  case DEV_MERCURY_3PH_SPODES:
    zclApp_ReadMercurySpodes();
    break;
  case DEV_NEVA_1PH:
  case DEV_NEVA_3PH:
    zclApp_ReadNeva();
    break;
  default:
    break;
  }
}

static void zclApp_ReadMercury_1ph(void) 
{
  zclMercury_1ph_t const *mercury_1ph = &mercury_1ph_dev;
  static uint8 currentSensorsReadingPhase = 0;
  static uint8 retry = 0;
  current_values_t CurrentValues;
  int16 temp;

  LREP("currentSensorsReadingPhase %d\r\n", currentSensorsReadingPhase);
    // FYI: split reading sensors into phases, so single call wouldn't block processor
    // for extensive ammount of time
    // The phase is assigned explicitly instead of post-incrementing it in the
    // switch: a failed phase must be repeatable, otherwise the value is lost
    // for the whole poll.
  switch (currentSensorsReadingPhase) {
  case 0: // 
    HalLedSet(HAL_LED_1, HAL_LED_MODE_FLASH);
    (*mercury_1ph->RequestMeasure)(zclApp_Config.DeviceAddress, 0x63);
    currentSensorsReadingPhase = 1;
    break;
  case 1:
    
    CurrentValues = (*mercury_1ph->ReadCurrentValues)(0);
    if (CurrentValues.Voltage[0] == METER_INVALID_RESPONSE) {
      /* Mercury drops the first request after an idle period and answers the
       * repeated one 60-95 ms later (see log_mer_206: two 0x2f and two 0x27
       * requests were lost before the answer came). Repeat the request once
       * instead of losing voltage/current/power for this poll. */
      if (retry == 0) {
        retry = 1;
        LREPMaster("Invalid response from meter, retry\r\n");
        currentSensorsReadingPhase = 0;
        break;
      }
      retry = 0;
      LREPMaster("Invalid response from meter\r\n");
      currentSensorsReadingPhase = 2;
      break;
    }
    retry = 0;
    zclApp_CurrentValues = CurrentValues;
    zclApp_SendCluster(ELECTRICAL);
    currentSensorsReadingPhase = 2;
    break;
  case 2:
    (*mercury_1ph->RequestMeasure)(zclApp_Config.DeviceAddress, 0x27);
    currentSensorsReadingPhase = 3;
    break;
  case 3:
    CurrentValues = (*mercury_1ph->ReadEnergy)(0);
    if (CurrentValues.Energy[1] == METER_INVALID_RESPONSE) {
      if (retry == 0) {
        retry = 1;
        LREPMaster("Invalid response from meter, retry\r\n");
        currentSensorsReadingPhase = 2;
        break;
      }
      retry = 0;
      LREPMaster("Invalid response from meter\r\n");
      currentSensorsReadingPhase = 4;
      break;
    }
    retry = 0;
    zclApp_CurrentValues.Energy[1] = CurrentValues.Energy[1];
    zclApp_CurrentValues.Energy[2] = CurrentValues.Energy[2];
    zclApp_CurrentValues.Energy[3] = CurrentValues.Energy[3];
    zclApp_CurrentValues.Energy[4] = CurrentValues.Energy[4];
    zclApp_CurrentValues.Energy[0] = CurrentValues.Energy[1] + CurrentValues.Energy[2] + CurrentValues.Energy[3] + CurrentValues.Energy[4];
    zclApp_SendCluster(SE_METERING);
    currentSensorsReadingPhase = 4;
    break;
  case 4:
    temp = readTemperature();
    if (temp == 1) {
      LREPMaster("ReadDS18B20 error\r\n");
    } else {
      zclApp_Temperature = temp;
      LREP("ReadDS18B20 t=%d\r\n", zclApp_Temperature);
      zclApp_SendCluster(TEMP);
    }
    currentSensorsReadingPhase = 5;
    break;
  default:
    HalLedSet(HAL_LED_1, HAL_LED_MODE_OFF);
    osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
    osal_clear_event(zclApp_TaskID, APP_READ_SENSORS_EVT);
    currentSensorsReadingPhase = 0;
    retry = 0;
    break;

  }
};

static void zclApp_ReadMercury_3ph(void) 
{
  zclMercury_3ph_t const *mercury_3ph = &mercury_3ph_dev;
  static uint8 currentSensorsReadingPhase = 0;
  current_values_t CurrentValues;
  uint32 Energy;
  int16 temp;

  LREP("currentSensorsReadingPhase %d\r\n", currentSensorsReadingPhase);
    // FYI: split reading sensors into phases, so single call wouldn't block processor
    // for extensive ammount of time
  switch (currentSensorsReadingPhase++) {
  case 0: // 
    HalLedSet(HAL_LED_1, HAL_LED_MODE_FLASH);
    (*mercury_3ph->StartStopData)(zclApp_Config.DeviceAddress, 0x01);
    break;
  case 1:
    if ((*mercury_3ph->CheckReady)()) 
      LREPMaster("Open OK\r\n");
    else 
      LREPMaster("Open FAIL\r\n");
    break;
  case 2:
    (*mercury_3ph->RequestMeasure)(zclApp_Config.DeviceAddress, REQ_VOLTAGE);
    break;
  case 3:
    CurrentValues = (*mercury_3ph->ReadCurrentValues)(REQ_VOLTAGE);
    if (CurrentValues.Voltage[0] == METER_INVALID_RESPONSE) {
      LREPMaster("Invalid response from counter\r\n");
      break;
    }
    for (int i = 0; i <= 2; i++) 
      zclApp_CurrentValues.Voltage[i] = CurrentValues.Voltage[i];
    LREP("Voltage 1 = %d\r\n", zclApp_CurrentValues.Voltage[0]);
    LREP("Voltage 2 = %d\r\n", zclApp_CurrentValues.Voltage[1]);
    LREP("Voltage 3 = %d\r\n", zclApp_CurrentValues.Voltage[2]);
    break;
  case 4:
    (*mercury_3ph->RequestMeasure)(zclApp_Config.DeviceAddress, REQ_CURRENT);
    break;
  case 5:
    CurrentValues = (*mercury_3ph->ReadCurrentValues)(REQ_CURRENT);
    if (CurrentValues.Current[0] == METER_INVALID_RESPONSE) {
      LREPMaster("Invalid response from counter\r\n");
      break;
    }
    for (int i = 0; i <= 2; i++) 
      zclApp_CurrentValues.Current[i] = CurrentValues.Current[i];
    LREP("Current 1 = %d\r\n", zclApp_CurrentValues.Current[0]);
    LREP("Current 2 = %d\r\n", zclApp_CurrentValues.Current[1]);
    LREP("Current 3 = %d\r\n", zclApp_CurrentValues.Current[2]);
    break;
  case 6:
    (*mercury_3ph->RequestMeasure)(zclApp_Config.DeviceAddress, REQ_POWER);
    break;
  case 7:
    CurrentValues = (*mercury_3ph->ReadCurrentValues)(REQ_POWER);
    if (CurrentValues.Power[0] == METER_INVALID_RESPONSE) {
      LREPMaster("Invalid response from counter\r\n");
      break;
    }
    for (int i = 0; i <= 2; i++) 
      zclApp_CurrentValues.Power[i] = CurrentValues.Power[i];
    LREP("Power 1 = %d\r\n", zclApp_CurrentValues.Power[0]);
    LREP("Power 2 = %d\r\n", zclApp_CurrentValues.Power[1]);
    LREP("Power 3 = %d\r\n", zclApp_CurrentValues.Power[2]);

    zclApp_SendCluster(ELECTRICAL);
    break;
  case 8:
    (*mercury_3ph->RequestMeasure)(zclApp_Config.DeviceAddress, REQ_ENERGY_T1);
    break;
  case 9:
    Energy = (*mercury_3ph->ReadEnergy)(REQ_ENERGY_T1).Energy[1];
    if (Energy == METER_INVALID_RESPONSE) {
      LREPMaster("Invalid response from counter\r\n");
    }
    else {
      zclApp_CurrentValues.Energy[1] = Energy;
      LREP("Energy 1 = %x\r\n", CurrentValues.Energy[1]);
    }
    break;
  case 10:
    (*mercury_3ph->RequestMeasure)(zclApp_Config.DeviceAddress, REQ_ENERGY_T2);
    break;
  case 11:
    Energy = (*mercury_3ph->ReadEnergy)(REQ_ENERGY_T2).Energy[2];
    if (Energy == METER_INVALID_RESPONSE) {
      LREPMaster("Invalid response from counter\r\n");
    }
    else {
      zclApp_CurrentValues.Energy[2] = Energy;
      LREP("Energy 2 = %x\r\n", CurrentValues.Energy[2]);
    }
    break;
  case 12:
    (*mercury_3ph->RequestMeasure)(zclApp_Config.DeviceAddress, REQ_ENERGY_T3);
    break;
  case 13:
    Energy = (*mercury_3ph->ReadEnergy)(REQ_ENERGY_T3).Energy[3];
    if (Energy == METER_INVALID_RESPONSE) {
      LREPMaster("Invalid response from counter\r\n");
    }
    else{
      zclApp_CurrentValues.Energy[3] = Energy;
      LREP("Energy 3 = %d\r\n", CurrentValues.Energy[3]);
    }
    break;
  case 14:
    (*mercury_3ph->RequestMeasure)(zclApp_Config.DeviceAddress, REQ_ENERGY_T4);
    break;
  case 15:
    Energy = (*mercury_3ph->ReadEnergy)(REQ_ENERGY_T4).Energy[4];
    if (Energy == METER_INVALID_RESPONSE) {
      LREPMaster("Invalid response from counter\r\n");
      break;
    }
    else {
      zclApp_CurrentValues.Energy[4] = Energy;
      LREP("Energy 4 = %x\r\n", CurrentValues.Energy[4]);
    }
    zclApp_CurrentValues.Energy[0] = zclApp_CurrentValues.Energy[1] + zclApp_CurrentValues.Energy[2] + zclApp_CurrentValues.Energy[3] + zclApp_CurrentValues.Energy[4];
    LREP("Energy SUM = %x\r\n", zclApp_CurrentValues.Energy[0]);
    zclApp_SendCluster(SE_METERING);
    break;
  case 16:
    (*mercury_3ph->StartStopData)(zclApp_Config.DeviceAddress, 0x02);
    break;
  case 17:
    if ((*mercury_3ph->CheckReady)()) 
      LREPMaster("Close OK\r\n");
    else 
      LREPMaster("Close FAIL\r\n");
    break;
  case 18:
    temp = readTemperature();
    if (temp == 1) {
      LREPMaster("ReadDS18B20 error\r\n");
      break;
    } else {
      zclApp_Temperature = temp;
      LREP("ReadDS18B20 t=%d\r\n", zclApp_Temperature);
    }
//    zclApp_SendCluster(TEMP);
    break;
  default:
    HalLedSet(HAL_LED_1, HAL_LED_MODE_OFF);
    osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
    osal_clear_event(zclApp_TaskID, APP_READ_SENSORS_EVT);
    currentSensorsReadingPhase = 0;
    break;

  }

}

static void zclApp_ReadKaskad1MT(void) 
{
  zclKaskad1MT_t const *kaskad = &kaskad_1mt_dev;
  static uint8 currentSensorsReadingPhase = 0;
  current_values_t CurrentValues;
  uint8 protocolVersion; 
  uint16 energyCmd;
  uint8 i;
  int16 temp;

  protocolVersion = (*kaskad->GetProtocolVersion)();
  energyCmd = (protocolVersion == KASKAD_PROTO_VERSION_3) ? KASKAD_CMD_TARIFFS_V3 : KASKAD_CMD_TARIFFS_V1;

  LREP("currentSensorsReadingPhase %d\r\n", currentSensorsReadingPhase);
    // FYI: split reading sensors into phases, so single call wouldn't block processor
    // for extensive ammount of time
  switch (currentSensorsReadingPhase++) {
  case 0:
    HalLedSet(HAL_LED_1, HAL_LED_MODE_FLASH);
    (*kaskad->Request)(zclApp_Config.DeviceAddress, KASKAD_CMD_OPEN_CHANNEL);
    break;
  case 1:
    if ((*kaskad->CheckResponse)(KASKAD_CMD_OPEN_CHANNEL))
      LREPMaster("Kaskad open OK\r\n");
    else
      LREPMaster("Kaskad open FAIL\r\n");
    break;
  case 2:
    (*kaskad->Request)(zclApp_Config.DeviceAddress, KASKAD_CMD_READ_CONFIG);
    break;
  case 3:
    if ((*kaskad->CheckResponse)(KASKAD_CMD_READ_CONFIG))
      LREP("Kaskad protocol version %d\r\n", (*kaskad->GetProtocolVersion)());
    break;
  case 4:
    (*kaskad->Request)(zclApp_Config.DeviceAddress, energyCmd);
    break;
  case 5:
    CurrentValues = (*kaskad->ReadEnergy)(energyCmd);
    if (CurrentValues.Energy[1] == KASKAD_INVALID_ENERGY) {
      LREPMaster("Invalid response from Kaskad\r\n");
      break;
    }
    for (i = 1; i <= 4; i++) {
      zclApp_CurrentValues.Energy[i] = CurrentValues.Energy[i];
      LREP("Kaskad energy T%d = %ld\r\n", i, zclApp_CurrentValues.Energy[i]);
    }
    zclApp_CurrentValues.Energy[0] = CurrentValues.Energy[0];
    zclApp_Config.EnergyDivisor = (*kaskad->GetEnergyDivisor)();
    LREP("Kaskad energy sum = %ld\r\n", zclApp_CurrentValues.Energy[0]);
    zclApp_SendCluster(SE_METERING);
    break;
  case 6:
    (*kaskad->Request)(zclApp_Config.DeviceAddress, (protocolVersion == KASKAD_PROTO_VERSION_3) ? KASKAD_CMD_INSTANT_VALUES : KASKAD_CMD_VOLTAGE);
    break;
  case 7:
    CurrentValues = (*kaskad->ReadCurrentValues)((protocolVersion == KASKAD_PROTO_VERSION_3) ? KASKAD_CMD_INSTANT_VALUES : KASKAD_CMD_VOLTAGE);
    if (CurrentValues.Voltage[0] == METER_INVALID_RESPONSE) {
      LREPMaster("Invalid response from Kaskad\r\n");
      break;
    }
    zclApp_CurrentValues.Voltage[0] = CurrentValues.Voltage[0];
    LREP("Kaskad voltage = %d\r\n", zclApp_CurrentValues.Voltage[0]);
    if (protocolVersion == KASKAD_PROTO_VERSION_3) {
      zclApp_CurrentValues.Current[0] = CurrentValues.Current[0];
      zclApp_CurrentValues.Power[0] = CurrentValues.Power[0];
      LREP("Kaskad current = %d\r\n", zclApp_CurrentValues.Current[0]);
      LREP("Kaskad power = %d\r\n", zclApp_CurrentValues.Power[0]);
    }
    /* one send covers all three attributes of the cluster */
    zclApp_SendCluster(ELECTRICAL);
    break;
  case 8:
    if (protocolVersion == KASKAD_PROTO_VERSION_3) {
      currentSensorsReadingPhase = 12;
    } else {
      (*kaskad->Request)(zclApp_Config.DeviceAddress, KASKAD_CMD_POWER);
    }
    break;
  case 9:
    CurrentValues = (*kaskad->ReadCurrentValues)(KASKAD_CMD_POWER);
    if (CurrentValues.Power[0] == METER_INVALID_RESPONSE) {
      LREPMaster("Invalid response from Kaskad\r\n");
      break;
    }
    zclApp_CurrentValues.Power[0] = CurrentValues.Power[0];
    LREP("Kaskad power = %d\r\n", zclApp_CurrentValues.Power[0]);
    zclApp_SendCluster(ELECTRICAL);
    break;
  case 10:
    if (protocolVersion == KASKAD_PROTO_VERSION_3) {
      currentSensorsReadingPhase = 12;
    } else {
      (*kaskad->Request)(zclApp_Config.DeviceAddress, KASKAD_CMD_CURRENT);
    }
    break;
  case 11:
    CurrentValues = (*kaskad->ReadCurrentValues)(KASKAD_CMD_CURRENT);
    if (CurrentValues.Current[0] == METER_INVALID_RESPONSE) {
      LREPMaster("Invalid response from Kaskad\r\n");
      break;
    } 
    zclApp_CurrentValues.Current[0] = CurrentValues.Current[0];
    LREP("Kaskad current = %d\r\n", zclApp_CurrentValues.Current[0]);
    zclApp_SendCluster(ELECTRICAL);
    break;
  case 12:
    temp = readTemperature();
    if (temp == 1) {
      LREPMaster("ReadDS18B20 error\r\n");
      break;
    } else {
      zclApp_Temperature = temp;
      LREP("ReadDS18B20 t=%d\r\n", zclApp_Temperature);
    }
    zclApp_SendCluster(TEMP);
    break;
  default:
    HalLedSet(HAL_LED_1, HAL_LED_MODE_OFF);
    osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
    osal_clear_event(zclApp_TaskID, APP_READ_SENSORS_EVT);
    currentSensorsReadingPhase = 0;
    break;
  }
}


/* Working buffer of the staged readers (SPODES, Neva). Both need it to live
 * between timer calls, and both use it at different times, so one buffer is
 * shared: XDATA is exhausted and 44 bytes per driver do not fit. */
static current_values_t zclApp_ReadValues;


/* Writes a 48-bit value little-endian: the meter value is a uint32, the two
 * high bytes are zero. The staging buffer is required because
 * zclSerializeData() copies six bytes from the attribute pointer, and
 * Energy[] is a uint32 array - reporting it directly would read two bytes of
 * the next element. */
static uint8 *zclApp_PutU48(uint8 *p, uint32 value)
{
  *p++ = (uint8)(value & 0xFF);
  *p++ = (uint8)((value >> 8) & 0xFF);
  *p++ = (uint8)((value >> 16) & 0xFF);
  *p++ = (uint8)((value >> 24) & 0xFF);
  *p++ = 0;
  *p++ = 0;

  return p;
}


/* A three-phase meter reports voltage, current and power for B and C too.
 * This is decided by the configured model, not by the values, so a
 * single-phase meter never publishes phantom phases with zeros. */
static bool zclApp_IsThreePhase(void)
{
  uint8 model = zclApp_Config.DeviceModel;

  return (model == DEV_MERCURY_3PH) ||
         (model == DEV_MERCURY_3PH_SPODES) ||
         (model == DEV_NEVA_3PH);
}


/* Sends one Report Attributes command with the current attribute values of a
 * cluster to the coordinator.
 *
 * This replaces the bdb reporting path entirely:
 *  - bdb transmits with AddrNotPresent (binding table), needs the HASBINDING
 *    flag and keeps its intervals in NV; a cluster with a stored max interval
 *    of REPORTOFF never reports, and a rejected Configure Reporting leaves the
 *    device silent;
 *  - bdb keeps ~40 bytes of heap per attribute marked RR (config record +
 *    live value + list item). With 16 such attributes that is about a third of
 *    the 2060-byte OSAL heap, and AF then fails with ZMemError (0x10) while
 *    sending.
 * A report addressed to 0x0000 needs none of that. The payload is a plain
 * list of records (attrID, dataType, value) - no attribute-count byte, which
 * is what zigbee-herdsman parses (foundation/report: do {...} while(isMore())).
 *
 * The command buffer is local: it lives only for the call, and XDATA is full. */
static void zclApp_SendCluster(uint16 cluster)
{
  /* 10 records for a three-phase ELECTRICAL cluster (U, I, P for A, B, C and
   * the neutral current), 5 for SE_METERING, 1 for TEMP. A local buffer: it
   * lives only for this call and XDATA is full. */
  uint8 cmdbuf[sizeof(zclReportCmd_t) + 10 * sizeof(zclReport_t)];
  uint8 e48[5][6];
  zclReportCmd_t *cmd = (zclReportCmd_t *)cmdbuf;
  afAddrType_t dst;
  uint8 n = 0;

  dst.addrMode = afAddr16Bit;           /* the coordinator */
  dst.addr.shortAddr = 0x0000;
  dst.endPoint = 1;                     /* zigbee2mqtt ZCL endpoint */
  dst.panId = _NIB.nwkPanId;

  if (cluster == ELECTRICAL) {
    cmd->attrList[n].attrID = ATTRID_ELECTRICAL_MEASUREMENT_RMS_VOLTAGE;
    cmd->attrList[n].dataType = ZCL_UINT16;
    cmd->attrList[n].attrData = (uint8 *)&zclApp_CurrentValues.Voltage[0];
    n++;
    cmd->attrList[n].attrID = ATTRID_ELECTRICAL_MEASUREMENT_RMS_CURRENT;
    cmd->attrList[n].dataType = ZCL_UINT16;
    cmd->attrList[n].attrData = (uint8 *)&zclApp_CurrentValues.Current[0];
    n++;
    cmd->attrList[n].attrID = ATTRID_ELECTRICAL_MEASUREMENT_ACTIVE_POWER;
    cmd->attrList[n].dataType = ZCL_INT16;
    cmd->attrList[n].attrData = (uint8 *)&zclApp_CurrentValues.Power[0];
    n++;

    if (zclApp_IsThreePhase()) {
      cmd->attrList[n].attrID = ATTRID_ELECTRICAL_MEASUREMENT_RMS_VOLTAGE_PH_B;
      cmd->attrList[n].dataType = ZCL_UINT16;
      cmd->attrList[n].attrData = (uint8 *)&zclApp_CurrentValues.Voltage[1];
      n++;
      cmd->attrList[n].attrID = ATTRID_ELECTRICAL_MEASUREMENT_RMS_CURRENT_PH_B;
      cmd->attrList[n].dataType = ZCL_UINT16;
      cmd->attrList[n].attrData = (uint8 *)&zclApp_CurrentValues.Current[1];
      n++;
      cmd->attrList[n].attrID = ATTRID_ELECTRICAL_MEASUREMENT_ACTIVE_POWER_PH_B;
      cmd->attrList[n].dataType = ZCL_INT16;
      cmd->attrList[n].attrData = (uint8 *)&zclApp_CurrentValues.Power[1];
      n++;
      cmd->attrList[n].attrID = ATTRID_ELECTRICAL_MEASUREMENT_RMS_VOLTAGE_PH_C;
      cmd->attrList[n].dataType = ZCL_UINT16;
      cmd->attrList[n].attrData = (uint8 *)&zclApp_CurrentValues.Voltage[2];
      n++;
      cmd->attrList[n].attrID = ATTRID_ELECTRICAL_MEASUREMENT_RMS_CURRENT_PH_C;
      cmd->attrList[n].dataType = ZCL_UINT16;
      cmd->attrList[n].attrData = (uint8 *)&zclApp_CurrentValues.Current[2];
      n++;
      cmd->attrList[n].attrID = ATTRID_ELECTRICAL_MEASUREMENT_ACTIVE_POWER_PH_C;
      cmd->attrList[n].dataType = ZCL_INT16;
      cmd->attrList[n].attrData = (uint8 *)&zclApp_CurrentValues.Power[2];
      n++;
      cmd->attrList[n].attrID = ATTRID_ELECTRICAL_MEASUREMENT_NEUTRAL_CURRENT;
      cmd->attrList[n].dataType = ZCL_UINT16;
      cmd->attrList[n].attrData = (uint8 *)&zclApp_CurrentValues.NeutralCurrent;
      n++;
    }
  } else if (cluster == SE_METERING) {
    cmd->attrList[n].attrID = ATTRID_SE_METERING_CURR_SUMM_DLVD;
    zclApp_PutU48(e48[n], zclApp_CurrentValues.Energy[0]);
    cmd->attrList[n].dataType = ZCL_UINT48;
    cmd->attrList[n].attrData = e48[n];
    n++;
    cmd->attrList[n].attrID = ATTRID_SE_METERING_CURR_TIER1_SUMM_DLVD;
    zclApp_PutU48(e48[n], zclApp_CurrentValues.Energy[1]);
    cmd->attrList[n].dataType = ZCL_UINT48;
    cmd->attrList[n].attrData = e48[n];
    n++;
    cmd->attrList[n].attrID = ATTRID_SE_METERING_CURR_TIER2_SUMM_DLVD;
    zclApp_PutU48(e48[n], zclApp_CurrentValues.Energy[2]);
    cmd->attrList[n].dataType = ZCL_UINT48;
    cmd->attrList[n].attrData = e48[n];
    n++;
    cmd->attrList[n].attrID = ATTRID_SE_METERING_CURR_TIER3_SUMM_DLVD;
    zclApp_PutU48(e48[n], zclApp_CurrentValues.Energy[3]);
    cmd->attrList[n].dataType = ZCL_UINT48;
    cmd->attrList[n].attrData = e48[n];
    n++;
    cmd->attrList[n].attrID = ATTRID_SE_METERING_CURR_TIER4_SUMM_DLVD;
    zclApp_PutU48(e48[n], zclApp_CurrentValues.Energy[4]);
    cmd->attrList[n].dataType = ZCL_UINT48;
    cmd->attrList[n].attrData = e48[n];
    n++;
  } else if (cluster == TEMP) {
    cmd->attrList[n].attrID = ATTRID_MS_TEMPERATURE_MEASURED_VALUE;
    cmd->attrList[n].dataType = ZCL_INT16;
    cmd->attrList[n].attrData = (uint8 *)&zclApp_Temperature;
    n++;
  }

  if (n != 0) {
    uint8 ep = (cluster == SE_METERING) ? SECOND_ENDPOINT : FIRST_ENDPOINT;

    cmd->numAttr = n;
    LREP("report cl=%X n=%d st=%d\r\n", cluster, n,
         zcl_SendReportCmd(ep, &dst, cluster, cmd,
                           ZCL_FRAME_SERVER_CLIENT_DIR, TRUE,
                           bdb_getZCLFrameCounter()));
  }
}


/* Publishes the values read by a meter driver into the ZCL attributes.
 * Every field that is still a sentinel is skipped, so a partially read
 * session does not overwrite the previous good value. */
static void zclApp_PublishValues(const current_values_t *values, const char *tag)
{
  int16 temp;

  /* unconditioned trace: proves whether publishing is reached at all and with
   * which model (a wrong DeviceModel would route the poll to another driver
   * and leave this code unused) */
  LREP("%s: publish model=%d\r\n", tag, zclApp_Config.DeviceModel);

  /* energy: Energy[0] (CurrSummDelivered) is always the sum of the four
   * tariffs 1..4, the meter total is not used for the attribute */
  if ((values->Energy[1] != SPODES_INVALID_ENERGY) ||
      (values->Energy[2] != SPODES_INVALID_ENERGY) ||
      (values->Energy[3] != SPODES_INVALID_ENERGY) ||
      (values->Energy[4] != SPODES_INVALID_ENERGY)) {
    uint8 i;

    for (i = 1; i <= 4; i++) {
      /* an unread tariff contributes 0 instead of the sentinel, otherwise
       * the sum becomes a meaningless number */
      zclApp_CurrentValues.Energy[i] =
          (values->Energy[i] != SPODES_INVALID_ENERGY) ? values->Energy[i] : 0;
    }
    zclApp_CurrentValues.Energy[0] = zclApp_CurrentValues.Energy[1]
                                   + zclApp_CurrentValues.Energy[2]
                                   + zclApp_CurrentValues.Energy[3]
                                   + zclApp_CurrentValues.Energy[4];
    /* tier 5 is unused: keep it 0 (z-stack workaround) */
    zclApp_CurrentValues.Energy[5] = 0;

    LREP("%s: energy = %ld\r\n", tag, (long)zclApp_CurrentValues.Energy[0]);
  }

  /* voltage: phase A is always present, B/C only for a three-phase meter */
  if (values->Voltage[0] != SPODES_INVALID_VALUE) {
    zclApp_CurrentValues.Voltage[0] = values->Voltage[0];
    LREP("%s: voltage A = %ld\r\n", tag, (long)zclApp_CurrentValues.Voltage[0]);
  }
  if (values->Voltage[1] != SPODES_INVALID_VALUE) {
    zclApp_CurrentValues.Voltage[1] = values->Voltage[1];
    LREP("%s: voltage B = %ld\r\n", tag, (long)zclApp_CurrentValues.Voltage[1]);
  }
  if (values->Voltage[2] != SPODES_INVALID_VALUE) {
    zclApp_CurrentValues.Voltage[2] = values->Voltage[2];
    LREP("%s: voltage C = %ld\r\n", tag, (long)zclApp_CurrentValues.Voltage[2]);
  }

  if (values->Current[0] != SPODES_INVALID_VALUE) {
    zclApp_CurrentValues.Current[0] = values->Current[0];
    LREP("%s: current A = %ld\r\n", tag, (long)zclApp_CurrentValues.Current[0]);
  }
  if (values->Current[1] != SPODES_INVALID_VALUE) {
    zclApp_CurrentValues.Current[1] = values->Current[1];
    LREP("%s: current B = %ld\r\n", tag, (long)zclApp_CurrentValues.Current[1]);
  }
  if (values->Current[2] != SPODES_INVALID_VALUE) {
    zclApp_CurrentValues.Current[2] = values->Current[2];
    LREP("%s: current C = %ld\r\n", tag, (long)zclApp_CurrentValues.Current[2]);
  }
  if (values->NeutralCurrent != SPODES_INVALID_VALUE) {
    zclApp_CurrentValues.NeutralCurrent = values->NeutralCurrent;
    LREP("%s: neutral current = %ld\r\n", tag, (long)zclApp_CurrentValues.NeutralCurrent);
  }

  if (values->Power[0] != SPODES_INVALID_POWER) {
    zclApp_CurrentValues.Power[0] = values->Power[0];
    LREP("%s: power A = %ld\r\n", tag, (long)zclApp_CurrentValues.Power[0]);
  }
  if (values->Power[1] != SPODES_INVALID_POWER) {
    zclApp_CurrentValues.Power[1] = values->Power[1];
    LREP("%s: power B = %ld\r\n", tag, (long)zclApp_CurrentValues.Power[1]);
  }
  if (values->Power[2] != SPODES_INVALID_POWER) {
    zclApp_CurrentValues.Power[2] = values->Power[2];
    LREP("%s: power C = %ld\r\n", tag, (long)zclApp_CurrentValues.Power[2]);
  }

  temp = readTemperature();
  if (temp == 1) {
    LREPMaster("ReadDS18B20 error\r\n");
  } else {
    zclApp_Temperature = temp;
    LREP("ReadDS18B20 t=%d\r\n", zclApp_Temperature);
  }

  /* explicit reports to the coordinator, one command per cluster */
  zclApp_SendCluster(ELECTRICAL);
  zclApp_SendCluster(SE_METERING);
  zclApp_SendCluster(TEMP);
}

static void zclApp_ReadMercurySpodes(void)
{
  /* static: the SPODES session is split into many timer calls and every value
   * is stored on one call, so the buffer must survive between them. A local
   * variable lives on the stack and a fresh copy comes back uninitialised,
   * which published the stack contents as energy/voltage.
   * The buffer is shared with the Neva driver: only one session runs at a
   * time and XDATA is exhausted, so two 44-byte copies do not fit. */
  static bool sessionStarted = FALSE;

  if (!sessionStarted) {
    sessionStarted = TRUE;
    /* the session drives its own cadence instead of the default reload timer */
    osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
    HalLedSet(HAL_LED_1, HAL_LED_MODE_FLASH);
    LREPMaster("SPODES: poll started\r\n");
  }

  /* one protocol step per call; TRUE means the session is finished */
  if (!MercurySpodes_PollStep(&zclApp_ReadValues)) {
    osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
    osal_start_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT, SPODES_STEP_MS);
    return;
  }

  sessionStarted = FALSE;

  /* a failed session leaves every value invalid: retry sooner than the
     reporting period so a wrong address/baud rate is visible in the log */
  if ((zclApp_ReadValues.Energy[1] == SPODES_INVALID_ENERGY) &&
      (zclApp_ReadValues.Voltage[0] == SPODES_INVALID_VALUE) &&
      (zclApp_ReadValues.Power[0] == SPODES_INVALID_POWER)) {
    HalLedSet(HAL_LED_1, HAL_LED_MODE_OFF);
    osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
    osal_start_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT, SPODES_RETRY_MS);
    return;
  }

  zclApp_PublishValues(&zclApp_ReadValues, "SPODES");

  HalLedSet(HAL_LED_1, HAL_LED_MODE_OFF);
  osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
  osal_clear_event(zclApp_TaskID, APP_READ_SENSORS_EVT);
}

/* Neva MT 113 / MT 313: the session opens at 300 bps, switches the line to
 * 9600 bps and then reads the objects one per step */
static void zclApp_ReadNeva(void)
{
  /* static: the session is split into many timer calls (a whole poll takes
   * 10-20 steps), so the values must survive between them.
   * The buffer is shared with the SPODES driver, see above. */
  static bool sessionStarted = FALSE;

  if (!sessionStarted) {
    sessionStarted = TRUE;
    osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
    HalLedSet(HAL_LED_1, HAL_LED_MODE_FLASH);
    LREPMaster("NEVA: poll started\r\n");
  }

  if (!NevaMT_PollStep(&zclApp_ReadValues)) {
    osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
    osal_start_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT, NevaMT_StepMs());
    return;
  }

  sessionStarted = FALSE;

  /* nothing was read: retry sooner than the reporting period, so a wrong
   * model or a disconnected meter is visible in the log */
  if ((zclApp_ReadValues.Energy[1] == NEVA_INVALID_ENERGY) &&
      (zclApp_ReadValues.Voltage[0] == NEVA_INVALID_VALUE) &&
      (zclApp_ReadValues.Power[0] == NEVA_INVALID_POWER)) {
    HalLedSet(HAL_LED_1, HAL_LED_MODE_OFF);
    osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
    osal_start_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT, SPODES_RETRY_MS);
    return;
  }

  zclApp_PublishValues(&zclApp_ReadValues, "NEVA");

  HalLedSet(HAL_LED_1, HAL_LED_MODE_OFF);
  osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
  osal_clear_event(zclApp_TaskID, APP_READ_SENSORS_EVT);
}

static void zclApp_Report(void) 
{
  /* The reload timer is the tick of the phase machines: it is started here
   * for every reporting period and stopped by the driver when the poll ends.
   * Mercury 200/206 answers in 60-95 ms, so its phases run four times faster;
   * Kaskad and Mercury 230 keep the slower tick. SPODES and Neva stop this
   * timer and drive their own steps. */
  if (zclApp_Config.DeviceModel == DEV_MERCURY_1PH) {
    osal_start_reload_timer(zclApp_TaskID, APP_READ_SENSORS_EVT, MERCURY_1PH_STEP_MS);
  } else {
    osal_start_reload_timer(zclApp_TaskID, APP_READ_SENSORS_EVT, METER_DEFAULT_STEP_MS);
  }
}

static void zclApp_BasicResetCB(void) {
    LREPMaster("BasicResetCB\r\n");
    zclApp_ResetAttributesToDefaultValues();
    zclApp_SaveAttributesToNV();
}

static ZStatus_t zclApp_ReadWriteAuthCB(afAddrType_t *srcAddr, zclAttrRec_t *pAttr, uint8 oper) {
    LREPMaster("AUTH CB called\r\n");
    osal_start_timerEx(zclApp_TaskID, APP_SAVE_ATTRS_EVT, 2000);
    return ZSuccess;
}

static void zclApp_SaveAttributesToNV(void) {
  uint8 writeStatus = osal_nv_write(NW_APP_CONFIG, 0, sizeof(application_config_t), &zclApp_Config);
  LREP("Saving attributes to NV write=%d\r\n", writeStatus);
  osal_start_reload_timer(zclApp_TaskID, APP_REPORT_EVT, (uint32)zclApp_Config.MeasurementPeriod * (uint32)1000);
  if (OldDeviceModel !=  zclApp_Config.DeviceModel) {
    LREP("Change device model, old = %d. new = %d\r\n", OldDeviceModel, zclApp_Config.DeviceModel);
    zclApp_SetDeviceModel(zclApp_Config.DeviceModel);
    OldDeviceModel = zclApp_Config.DeviceModel;
  }
}

static void zclApp_RestoreAttributesFromNV(void) {
    uint8 status = osal_nv_item_init(NW_APP_CONFIG, sizeof(application_config_t), NULL);
    LREP("Restoring attributes from NV  status=%d \r\n", status);
    if (status == NV_ITEM_UNINIT) {
        uint8 writeStatus = osal_nv_write(NW_APP_CONFIG, 0, sizeof(application_config_t), &zclApp_Config);
        LREP("NV was empty, writing %d\r\n", writeStatus);
    }
    if (status == ZSUCCESS) {
        LREPMaster("Reading from NV\r\n");
        osal_nv_read(NW_APP_CONFIG, 0, sizeof(application_config_t), &zclApp_Config);
    }
}

static void zclApp_SetDeviceModel(uint8 DeviceModel) {
//  zclReportCmd_t *pReportCmd;

  switch(DeviceModel) {
  case DEV_MERCURY_1PH:
    zclApp_Config.VoltageDivisor = 10;
    zclApp_Config.CurrentDivisor = 100;
    zclApp_Config.PowerDivisor   = 1;
    zclApp_Config.EnergyDivisor  = 100;
    break;
  case DEV_MERCURY_3PH:
    zclApp_Config.VoltageDivisor = 100;
    zclApp_Config.CurrentDivisor = 1000;
    zclApp_Config.PowerDivisor   = 1;
    zclApp_Config.EnergyDivisor  = 1000;
    break;
  case DEV_KASCAD_1:
    zclApp_Config.VoltageDivisor = 100;
    zclApp_Config.CurrentDivisor = 100;
    zclApp_Config.PowerDivisor   = 1;
    zclApp_Config.EnergyDivisor  = 1000;
    break;
  case DEV_MERCURY_1PH_SPODES:
  case DEV_MERCURY_3PH_SPODES:
    zclApp_Config.VoltageDivisor = 100;
    zclApp_Config.CurrentDivisor = 100;
    zclApp_Config.PowerDivisor   = 100;
    zclApp_Config.EnergyDivisor  = 1000;
    break;
  case DEV_NEVA_1PH:
    /* the MT 113 line carries voltage as 000230.51, current as 000000.26,
     * power as an integer and energy with two decimals */
    zclApp_Config.VoltageDivisor = 100;
    zclApp_Config.CurrentDivisor = 100;
    zclApp_Config.PowerDivisor   = 1;
    zclApp_Config.EnergyDivisor  = 1000;
    break;
  case DEV_NEVA_3PH:
    /* the MT 313 line carries voltage as 0230.84 (0.01 V), current with
     * three decimals (000.263 -> mA) and power with one decimal: 00060.3 is
     * read as 603, so the divisor is 10 to publish 60.3 W */
    zclApp_Config.VoltageDivisor = 100;
    zclApp_Config.CurrentDivisor = 1000;
    zclApp_Config.PowerDivisor   = 10;
    zclApp_Config.EnergyDivisor  = 100;
    break;
  default:
    break;
  }
  MercurySpodes_Reset();
  NevaMT_Reset();
  zclApp_Config.VoltageMultiplier = 1;
  zclApp_Config.CurrentMultiplier = 1;
  zclApp_Config.PowerMultiplier   = 1;
  zclApp_Config.EnergyMultiplier  = 1;
  for (uint8 i=0; i < 3; i++) {
    zclApp_CurrentValues.Voltage[i] = 0;
    zclApp_CurrentValues.Current[i] = 0;
    zclApp_CurrentValues.Power[i]   = 0;
  }
  for (uint8 i=0; i < 5; i++) {
    zclApp_CurrentValues.Energy[i]  = 0;
  }
  /* Energy[5] backs CurrTier5SummDelivered and is never filled by any of the
   * meter drivers; keeping it at 0 avoids the z-stack endianness/report bug
   * that shows a leftover value for the unused tier 5 attribute */
  zclApp_CurrentValues.Energy[5] = 0;

  /* Neva switches the line to 300 bps while it works, and its port is opened
   * with different buffer sizes. Once the model is changed at runtime the
   * shared UART would keep those settings, so the meter driver would transmit
   * at the wrong speed and receive garbage. Re-apply the settings the other
   * drivers expect. */
  zclApp_InitMeterUart(HAL_UART_BR_9600);
}

#if defined (OTA_CLIENT) && (OTA_CLIENT == TRUE)
/*********************************************************************
 * @fn      zclSampleSw_ProcessOTAMsgs
 *
 * @brief   Called to process callbacks from the ZCL OTA.
 *
 * @param   none
 *
 * @return  none
 */
static void zclApp_ProcessOTAMsgs( zclOTA_CallbackMsg_t* pMsg )
{
  uint8 RxOnIdle;

  switch(pMsg->ota_event)
  {
  case ZCL_OTA_START_CALLBACK:
    if (pMsg->hdr.status == ZSuccess)
    {
      // Speed up the poll rate
      RxOnIdle = TRUE;
      ZMacSetReq( ZMacRxOnIdle, &RxOnIdle );
      NLME_SetPollRate( 300 );
    }
    break;

  case ZCL_OTA_DL_COMPLETE_CALLBACK:
    if (pMsg->hdr.status == ZSuccess)
    {
      // Reset the CRC Shadow and reboot.  The bootloader will see the
      // CRC shadow has been cleared and switch to the new image
      HalOTAInvRC();
      SystemReset();
    }
    else
    {
#if (ZG_BUILD_ENDDEVICE_TYPE)    
      // slow the poll rate back down.
      RxOnIdle = FALSE;
      ZMacSetReq( ZMacRxOnIdle, &RxOnIdle );
      NLME_SetPollRate(DEVICE_POLL_RATE);
#endif
    }
    break;

  default:
    break;
  }
}
#endif // defined (OTA_CLIENT) && (OTA_CLIENT == TRUE)

/****************************************************************************
****************************************************************************/
