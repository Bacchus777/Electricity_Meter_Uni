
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
  default:
    break;
  }
}

static void zclApp_ReadMercury_1ph(void) 
{
  zclMercury_1ph_t const *mercury_1ph = &mercury_1ph_dev;
  static uint8 currentSensorsReadingPhase = 0;
  current_values_t CurrentValues;
  int16 temp;

  LREP("currentSensorsReadingPhase %d\r\n", currentSensorsReadingPhase);
    // FYI: split reading sensors into phases, so single call wouldn't block processor
    // for extensive ammount of time
  switch (currentSensorsReadingPhase++) {
  case 0: // 
    HalLedSet(HAL_LED_1, HAL_LED_MODE_FLASH);
    (*mercury_1ph->RequestMeasure)(zclApp_Config.DeviceAddress, 0x63);
    break;
  case 1:
    
    CurrentValues = (*mercury_1ph->ReadCurrentValues)(0);
    if (CurrentValues.Voltage[0] == METER_INVALID_RESPONSE) {
      LREPMaster("Invalid response from meter\r\n");
      break;
    }
    zclApp_CurrentValues = CurrentValues;
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_RMS_VOLTAGE);
    break;
  case 2:
    (*mercury_1ph->RequestMeasure)(zclApp_Config.DeviceAddress, 0x27);
    break;
  case 3:
    CurrentValues = (*mercury_1ph->ReadEnergy)(0);
    if (CurrentValues.Energy[1] == METER_INVALID_RESPONSE) {
      LREPMaster("Invalid response from meter\r\n");
      break;
    }
    zclApp_CurrentValues.Energy[1] = CurrentValues.Energy[1];
    zclApp_CurrentValues.Energy[2] = CurrentValues.Energy[2];
    zclApp_CurrentValues.Energy[3] = CurrentValues.Energy[3];
    zclApp_CurrentValues.Energy[4] = CurrentValues.Energy[4];
    zclApp_CurrentValues.Energy[0] = CurrentValues.Energy[1] + CurrentValues.Energy[2] + CurrentValues.Energy[3] + CurrentValues.Energy[4];
    bdb_RepChangedAttrValue(SECOND_ENDPOINT, SE_METERING, ATTRID_SE_METERING_CURR_TIER1_SUMM_DLVD);
    break;
  case 4:
    temp = readTemperature();
    if (temp == 1) {
      LREPMaster("ReadDS18B20 error\r\n");
      break;
    } else {
      zclApp_Temperature = temp;
      LREP("ReadDS18B20 t=%d\r\n", zclApp_Temperature);
    }
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, TEMP, ATTRID_MS_TEMPERATURE_MEASURED_VALUE);
    break;
  default:
    HalLedSet(HAL_LED_1, HAL_LED_MODE_OFF);
    osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
    osal_clear_event(zclApp_TaskID, APP_READ_SENSORS_EVT);
    currentSensorsReadingPhase = 0;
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

    bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_ACTIVE_POWER);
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
    bdb_RepChangedAttrValue(SECOND_ENDPOINT, SE_METERING, ATTRID_SE_METERING_CURR_SUMM_DLVD);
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
//    bdb_RepChangedAttrValue(FIRST_ENDPOINT, TEMP, ATTRID_MS_TEMPERATURE_MEASURED_VALUE);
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
    bdb_RepChangedAttrValue(SECOND_ENDPOINT, SE_METERING, ATTRID_SE_METERING_CURR_TIER1_SUMM_DLVD);
    bdb_RepChangedAttrValue(SECOND_ENDPOINT, SE_METERING, ATTRID_SE_METERING_CURR_SUMM_DLVD);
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
      bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_RMS_CURRENT);
      bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_ACTIVE_POWER);
    }
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_RMS_VOLTAGE);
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
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_ACTIVE_POWER);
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
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_RMS_CURRENT);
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
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, TEMP, ATTRID_MS_TEMPERATURE_MEASURED_VALUE);
    break;
  default:
    HalLedSet(HAL_LED_1, HAL_LED_MODE_OFF);
    osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
    osal_clear_event(zclApp_TaskID, APP_READ_SENSORS_EVT);
    currentSensorsReadingPhase = 0;
    break;
  }
}


static void zclApp_ReadMercurySpodes(void)
{
  /* static: the SPODES session is split into many timer calls and every value
   * is stored on one call, so the buffer must survive between them. A local
   * variable lives on the stack and a fresh copy comes back uninitialised,
   * which published the stack contents as energy/voltage. */
  static current_values_t CurrentValues;
  int16 temp;
  uint8 i;
  static bool sessionStarted = FALSE;

  if (!sessionStarted) {
    sessionStarted = TRUE;
    /* the session drives its own cadence instead of the default reload timer */
    osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
    HalLedSet(HAL_LED_1, HAL_LED_MODE_FLASH);
    LREPMaster("SPODES: poll started\r\n");
  }

  /* one protocol step per call; TRUE means the session is finished */
  if (!MercurySpodes_PollStep(&CurrentValues)) {
    osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
    osal_start_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT, SPODES_STEP_MS);
    return;
  }

  sessionStarted = FALSE;

  /* a failed session leaves every value invalid: retry sooner than the
     reporting period so a wrong address/baud rate is visible in the log */
  if ((CurrentValues.Energy[1] == SPODES_INVALID_ENERGY) &&
      (CurrentValues.Voltage[0] == SPODES_INVALID_VALUE) &&
      (CurrentValues.Power[0] == SPODES_INVALID_POWER)) {
    HalLedSet(HAL_LED_1, HAL_LED_MODE_OFF);
    osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
    osal_start_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT, SPODES_RETRY_MS);
    return;
  }

  /* energy: Energy[0] (CurrSummDelivered) is always the sum of the four
   * tariffs 1..4, the meter total is not used for the attribute */
  if ((CurrentValues.Energy[1] != SPODES_INVALID_ENERGY) ||
      (CurrentValues.Energy[2] != SPODES_INVALID_ENERGY) ||
      (CurrentValues.Energy[3] != SPODES_INVALID_ENERGY) ||
      (CurrentValues.Energy[4] != SPODES_INVALID_ENERGY)) {
    for (i = 1; i <= 4; i++) {
      /* an unread tariff contributes 0 instead of SPODES_INVALID_ENERGY,
       * otherwise the sum becomes a meaningless number */
      zclApp_CurrentValues.Energy[i] =
          (CurrentValues.Energy[i] != SPODES_INVALID_ENERGY) ? CurrentValues.Energy[i] : 0;
    }
    zclApp_CurrentValues.Energy[0] = zclApp_CurrentValues.Energy[1]
                                   + zclApp_CurrentValues.Energy[2]
                                   + zclApp_CurrentValues.Energy[3]
                                   + zclApp_CurrentValues.Energy[4];
    /* tier 5 is unused: keep it 0 (z-stack workaround) */
    zclApp_CurrentValues.Energy[5] = 0;

    LREP("SPODES: energy = %ld\r\n", (long)zclApp_CurrentValues.Energy[0]);
    bdb_RepChangedAttrValue(SECOND_ENDPOINT, SE_METERING, ATTRID_SE_METERING_CURR_SUMM_DLVD);
    bdb_RepChangedAttrValue(SECOND_ENDPOINT, SE_METERING, ATTRID_SE_METERING_CURR_TIER1_SUMM_DLVD);
    bdb_RepChangedAttrValue(SECOND_ENDPOINT, SE_METERING, ATTRID_SE_METERING_CURR_TIER2_SUMM_DLVD);
    bdb_RepChangedAttrValue(SECOND_ENDPOINT, SE_METERING, ATTRID_SE_METERING_CURR_TIER3_SUMM_DLVD);
    bdb_RepChangedAttrValue(SECOND_ENDPOINT, SE_METERING, ATTRID_SE_METERING_CURR_TIER4_SUMM_DLVD);
  }

  /* voltage: phase A is always present, B/C only for a three-phase meter */
  if (CurrentValues.Voltage[0] != SPODES_INVALID_VALUE) {
    zclApp_CurrentValues.Voltage[0] = CurrentValues.Voltage[0];
    LREP("SPODES: voltage A = %ld\r\n", (long)zclApp_CurrentValues.Voltage[0]);
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_RMS_VOLTAGE);
  }
  if (CurrentValues.Voltage[1] != SPODES_INVALID_VALUE) {
    zclApp_CurrentValues.Voltage[1] = CurrentValues.Voltage[1];
    LREP("SPODES: voltage B = %ld\r\n", (long)zclApp_CurrentValues.Voltage[1]);
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_RMS_VOLTAGE_PH_B);
  }
  if (CurrentValues.Voltage[2] != SPODES_INVALID_VALUE) {
    zclApp_CurrentValues.Voltage[2] = CurrentValues.Voltage[2];
    LREP("SPODES: voltage C = %ld\r\n", (long)zclApp_CurrentValues.Voltage[2]);
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_RMS_VOLTAGE_PH_C);
  }

  if (CurrentValues.Current[0] != SPODES_INVALID_VALUE) {
    zclApp_CurrentValues.Current[0] = CurrentValues.Current[0];
    LREP("SPODES: current A = %ld\r\n", (long)zclApp_CurrentValues.Current[0]);
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_RMS_CURRENT);
  }
  if (CurrentValues.Current[1] != SPODES_INVALID_VALUE) {
    zclApp_CurrentValues.Current[1] = CurrentValues.Current[1];
    LREP("SPODES: current B = %ld\r\n", (long)zclApp_CurrentValues.Current[1]);
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_RMS_CURRENT_PH_B);
  }
  if (CurrentValues.Current[2] != SPODES_INVALID_VALUE) {
    zclApp_CurrentValues.Current[2] = CurrentValues.Current[2];
    LREP("SPODES: current C = %ld\r\n", (long)zclApp_CurrentValues.Current[2]);
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_RMS_CURRENT_PH_C);
  }
  if (CurrentValues.NeutralCurrent != SPODES_INVALID_VALUE) {
    zclApp_CurrentValues.NeutralCurrent = CurrentValues.NeutralCurrent;
    LREP("SPODES: neutral current = %ld\r\n", (long)zclApp_CurrentValues.NeutralCurrent);
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_NEUTRAL_CURRENT);
  }

  if (CurrentValues.Power[0] != SPODES_INVALID_POWER) {
    zclApp_CurrentValues.Power[0] = CurrentValues.Power[0];
    LREP("SPODES: power A = %ld\r\n", (long)zclApp_CurrentValues.Power[0]);
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_ACTIVE_POWER);
  }
  if (CurrentValues.Power[1] != SPODES_INVALID_POWER) {
    zclApp_CurrentValues.Power[1] = CurrentValues.Power[1];
    LREP("SPODES: power B = %ld\r\n", (long)zclApp_CurrentValues.Power[1]);
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_ACTIVE_POWER_PH_B);
  }
  if (CurrentValues.Power[2] != SPODES_INVALID_POWER) {
    zclApp_CurrentValues.Power[2] = CurrentValues.Power[2];
    LREP("SPODES: power C = %ld\r\n", (long)zclApp_CurrentValues.Power[2]);
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, ELECTRICAL, ATTRID_ELECTRICAL_MEASUREMENT_ACTIVE_POWER_PH_C);
  }

  temp = readTemperature();
  if (temp == 1) {
    LREPMaster("ReadDS18B20 error\r\n");
  } else {
    zclApp_Temperature = temp;
    LREP("ReadDS18B20 t=%d\r\n", zclApp_Temperature);
    bdb_RepChangedAttrValue(FIRST_ENDPOINT, TEMP, ATTRID_MS_TEMPERATURE_MEASURED_VALUE);
  }

  HalLedSet(HAL_LED_1, HAL_LED_MODE_OFF);
  osal_stop_timerEx(zclApp_TaskID, APP_READ_SENSORS_EVT);
  osal_clear_event(zclApp_TaskID, APP_READ_SENSORS_EVT);
}

static void zclApp_Report(void) 
{ 
  osal_start_reload_timer(zclApp_TaskID, APP_READ_SENSORS_EVT, 500); 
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
  default:
    break;
  }
  MercurySpodes_Reset();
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
