
/**
 * @brief areaDetector driver that is a V4 neutron data client for tED.
 *
 * @author Matt Pearson
 * @date Sept 2014
 */

#ifndef ADTED_H
#define ADTED_H

#include <stddef.h>
#include <stdlib.h>
#include <stdarg.h>
#include <math.h>
#include <stdio.h>
#include <errno.h>
#include <string.h>
#include <ctype.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <epicsTime.h>
#include <epicsTypes.h>
#include <epicsThread.h>
#include <epicsEvent.h>
#include <epicsMutex.h>
#include <epicsString.h>
#include <epicsStdio.h>
#include <cantProceed.h>
#include <epicsTypes.h>

#include <asynOctetSyncIO.h>

#include <pv/pvTimeStamp.h>
#include "ADDriver.h"
#include "tEDChannel.h"
#include "ADtEDGlobals.h"

/* These are the drvInfo strings that are used to identify the parameters.
 * They are used by asyn clients, including standard asyn device support */

#define ADtEDResetParamString              "ADTED_RESET"
#define ADtEDStartParamString              "ADTED_START"
#define ADtEDStopParamString               "ADTED_STOP"
#define ADtEDStopDelayParamString          "ADTED_STOP_DELAY"
#define ADtEDPauseParamString              "ADTED_PAUSE"
#define ADtEDEventDebugParamString         "ADTED_EVENT_DEBUG"
#define ADtEDSeqCounterParamString         "ADTED_SEQ_COUNTER"
#define ADtEDSeqRateParamString            "ADTED_SEQ_RATE"
#define ADtEDPulseCounterParamString       "ADTED_PULSE_COUNTER"
#define ADtEDEventRateParamString          "ADTED_EVENT_RATE"
#define ADtEDEventTotalParamString         "ADTED_EVENT_TOTAL"
#define ADtEDSeqIDParamString              "ADTED_SEQ_ID"
#define ADtEDSeqIDMissingParamString       "ADTED_SEQ_ID_MISSING"
#define ADtEDSeqIDNumMissingParamString    "ADTED_SEQ_ID_NUM_MISSING"
#define ADtEDBadTimeStampParamString       "ADTED_BAD_TIMESTAMP"
#define ADtEDPChargeParamString            "ADTED_PCHARGE"
#define ADtEDPChargeIntParamString         "ADTED_PCHARGE_INT"
#define ADtEDEventUpdatePeriodParamString  "ADTED_EVENT_UPDATE_PERIOD"
#define ADtEDFrameUpdatePeriodParamString  "ADTED_FRAME_UPDATE_PERIOD"
#define ADtEDNumChannelsParamString        "ADTED_NUM_CHANNELS"
#define ADtEDPVNameParamString             "ADTED_PV_NAME"
#define ADtEDReqTypeParamString            "ADTED_REQ_TYPE"
#define ADtEDNumDetParamString             "ADTED_NUM_DET"
#define ADtEDPixelNumStartParamString      "ADTED_PIXEL_NUM_START"
#define ADtEDPixelNumEndParamString        "ADTED_PIXEL_NUM_END"
#define ADtED2DSizeXParamString            "ADTED_2D_SIZE_X"
#define ADtED2DSizeYParamString            "ADTED_2D_SIZE_Y"
#define ADtED2DSizeParamString             "ADTED_2D_SIZE"
#define ADtEDPixelOffsetParamString        "ADTED_PIXEL_OFFSET"

#define ADtEDTSStartParamString            "ADTED_TS_START"
#define ADtEDTSSizeParamString             "ADTED_TS_SIZE"
#define ADtEDTSNumParamString              "ADTED_TS_NUM"

#define ADtEDTOFNumBinsParamString         "ADTED_TOF_NUM_BINS"
#define ADtEDTOFTransOffsetParamString     "ADTED_TOF_TRANS_OFFSET"
#define ADtEDTOFTransScaleParamString      "ADTED_TOF_TRANS_SCALE"

#define ADtEDPixelMapFileParamString       "ADTED_PIXEL_MAP_FILE"
#define ADtEDPixelMapPrintParamString      "ADTED_DET_PIXEL_MAP_PRINT"
#define ADtEDPixelMapEnableParamString     "ADTED_DET_PIXEL_MAP_ENABLE"

#define ADtEDCheckTimestampParamString     "ADtED_CHECK_TIMESTAMP"
#define ADtEDCheckTimeWinParamString       "ADtED_CHECK_TIMEWIN"

#define ADtEDTOFMaxParamString             "ADTED_DET_TOF_MAX"
#define ADtEDAllocSpaceParamString         "ADTED_ALLOC_SPACE"
#define ADtEDAllocSpaceStatusParamString   "ADTED_ALLOC_SPACE_STATUS"

// Parameters to control overall data integration, memory allocation and
// NDArray callbacks for each type of data (1D, 2D and ND, as well as single
// plot extraction from the ND array which we call N1).
#define ADtEDData1DAllocParamString      "ADTED_DATA_ALLOC"
#define ADtEDData2DAllocParamString      "ADTED_DATA_2D_ALLOC"
#define ADtEDDataNDAllocParamString      "ADTED_DATA_ND_ALLOC"
#define ADtEDData1DCountParamString      "ADTED_DATA_1D_COUNT"
#define ADtEDData2DCountParamString      "ADTED_DATA_2D_COUNT"
#define ADtEDDataNDCountParamString      "ADTED_DATA_ND_COUNT"
#define ADtEDDataN1CountParamString      "ADTED_DATA_N1_COUNT"
#define ADtEDDataNDTriggerParamString    "ADTED_DATA_ND_TRIGGER"

extern "C" {
  asynStatus ADtEDConfig(const char *portName, int maxSizeX, int maxSizeY, int maxSizeTOF, int maxSizeTS,
			 int maxBuffers, size_t maxMemory);
  asynStatus ADtEDCreateFactory();
}

namespace epics {
  namespace pvData {
    class PVStructure;
  }
}

class ADtED : public ADDriver {

 public:
  ADtED(const char *portName, int maxSizeX, int maxSizeY, int maxSizeTOF, int maxSizeTS,
	int maxBuffers, size_t maxMemory);
  virtual ~ADtED();

  /* These are the methods that we override from asynPortDriver */
  virtual asynStatus writeInt32(asynUser *pasynUser, epicsInt32 value);
  virtual asynStatus writeFloat64(asynUser *pasynUser, epicsFloat64 value);
  virtual asynStatus writeOctet(asynUser *pasynUser, const char *value, 
                                  size_t nChars, size_t *nActual);
  virtual void report(FILE *fp, int details);

  static asynStatus createFactory();

  void eventTask(void);
  void frameTask(void);
  void eventHandler(std::tr1::shared_ptr<epics::pvData::PVStructure> const &pv_struct, epicsUInt32 channelID);
  asynStatus allocArray(void);
  asynStatus checkArrays(void);
  asynStatus clearArrays(void);
  asynStatus clearData(void);

  void updateEvents();

  

  
 private:

  //Put private functions here
  void printPixelMap();
  asynStatus checkPixelMap();
  asynStatus setupChannelMonitor(const char *pvName, int channel);
  void resetTOFArray();
  void reset2DArray();
  void calculate2DSize(int sizeX, int sizeY);
  asynStatus rejectDuringAcquire(int paramIndex, int acquireStatus);
 
  //Put private static data members here
  static const epicsInt32 s_ADTED_MAX_STRING_SIZE;
  static const epicsInt32 s_ADTED_MAX_ADDR;
  static const epicsInt32 s_ADTED_MAX_CHANNELS;
  static const std::string s_className;

  // Status for alloc memory.
  // The order needs to match the mbbi in the database. 
  enum class e_alloc_status {
    ok = 0,
    required,
    failed
  };

  //Put private dynamic here
  epicsUInt32 m_acquiring; 
  epicsUInt32 m_seqCounter[ADTED_MAX_CHANNELS];
  epicsUInt32 m_seqID[ADTED_MAX_CHANNELS];
  epicsUInt32 m_lastSeqID[ADTED_MAX_CHANNELS];
  epicsUInt32 m_pulseCounter;
  epicsFloat64 m_pCharge;
  epicsFloat64 m_pChargeInt;
  epicsTimeStamp m_nowTime;
  epicsTimeStamp m_startTime;
  double m_nowTimeSecs;
  double m_startTimeSecs;
  double m_lastTimeSecs;
  std::vector<epicsUInt32> m_DataInt1D;
  std::vector<epicsUInt32> m_DataInt2D;
  std::vector<epicsUInt32> m_DataIntND;
  epicsUInt32 *p_PixelMap;
  epicsUInt32 m_PixelMapSize;
  bool m_dataAlloc;
  bool m_newMonitor[ADTED_MAX_CHANNELS];
  epicsUInt32 m_dataMaxSize;
  epicsUInt32 m_bufferMaxSize;
  epicsUInt32 m_detTofMax;
  epics::pvData::PVTimeStamp m_PVTimeStamp;
  epics::pvData::TimeStamp m_TimeStamp[ADTED_MAX_CHANNELS];
  epics::pvData::TimeStamp m_TimeStampLast[ADTED_MAX_CHANNELS];
  epics::pvData::TimeStamp m_TimeStampLocal[ADTED_MAX_CHANNELS];
  int m_detStartValues;
  int m_detEndValues;
  int m_detSizeValues;
  int m_detPixelMappingEnabled;
  epicsUInt32 m_eventsSinceLastUpdate;
  epicsUInt32 m_detEventsSinceLastUpdate;
  epicsFloat64 m_totalEvents;
  epicsFloat64 m_detTotalEvents;
  double timeDiffSecs = 0.0;
  int m_pixelOffset;

  epics::pvAccess::ChannelProvider::shared_pointer p_ChannelProvider;
  std::tr1::shared_ptr<tEDChannel::tEDChannelRequester> p_ChannelRequester;
  std::tr1::shared_ptr<tEDChannel::tEDMonitorRequester> p_MonitorRequester[ADTED_MAX_CHANNELS];
  epics::pvData::Monitor::shared_pointer p_Monitor[ADTED_MAX_CHANNELS];
  epics::pvAccess::Channel::shared_pointer p_Channel[ADTED_MAX_CHANNELS];

  //These are initialized once as constructor arguments
  const epicsUInt32 m_maxSizeX;
  const epicsUInt32 m_maxSizeY;
  const epicsUInt32 m_maxSizeTOF;
  const epicsUInt32 m_maxSizeTS;

  epicsEventId m_startEvent;
  epicsEventId m_stopEvent;
  epicsEventId m_startFrame;
  epicsEventId m_stopFrame;
  
  //Values used for pasynUser->reason, and indexes into the parameter library.
  int ADtEDResetParam;
  int ADtEDStartParam;
  int ADtEDStopParam;
  int ADtEDStopDelayParam;
  int ADtEDPauseParam;
  int ADtEDEventDebugParam;
  int ADtEDSeqCounterParam;
  int ADtEDSeqRateParam;
  int ADtEDPulseCounterParam;
  int ADtEDEventRateParam;
  int ADtEDEventTotalParam;
  int ADtEDSeqIDParam;
  int ADtEDSeqIDMissingParam;
  int ADtEDSeqIDNumMissingParam;
  int ADtEDBadTimeStampParam;
  int ADtEDPChargeParam;
  int ADtEDPChargeIntParam;
  int ADtEDEventUpdatePeriodParam;
  int ADtEDFrameUpdatePeriodParam;
  int ADtEDNumChannelsParam;
  int ADtEDPVNameParam;
  int ADtEDReqTypeParam;
  int ADtEDNumDetParam;
  int ADtEDPixelNumStartParam;
  int ADtEDPixelNumEndParam;
  int ADtED2DSizeXParam;
  int ADtED2DSizeYParam;
  int ADtED2DSizeParam;
  int ADtEDTSStartParam;
  int ADtEDTSSizeParam;
  int ADtEDTSNumParam;
  int ADtEDTOFNumBinsParam;
  int ADtED2DTypeParam;
  int ADtED2DDebugParam;
  int ADtED2DP1NumBinsParam;
  int ADtED2DP2NumBinsParam;
  int ADtEDNDArrayStartParam;
  int ADtEDNDArrayEndParam;
  int ADtEDNDArraySizeParam;
  int ADtEDNDArrayTOFStartParam;
  int ADtEDNDArrayTOFEndParam;
  int ADtEDEventTotalManualParam;
  int ADtEDTOFROIStartParam;
  int ADtEDTOFROISizeParam;
  int ADtEDTOFROIEnableParam;
  int ADtEDTOFArrayResetParam;
  int ADtED2DArrayResetParam;
  int ADtEDTOFArrayAutoResetParam;
  int ADtED2DArrayAutoResetParam;
  int ADtEDEnabledParam;
  int ADtEDPixelOffsetParam;
  int ADtEDTOFTransOffsetParam;
  int ADtEDTOFTransScaleParam;

  int ADtEDPixelMapFileParam;
  int ADtEDPixelMapPrintParam;
  int ADtEDPixelMapEnableParam;
  int ADtEDPixelSizeXParam;
  int ADtEDPixelROIEnableParam;
  int ADtEDTOFMaxParam;
  int ADtEDAllocSpaceParam;
  int ADtEDAllocSpaceStatusParam;
  int ADtEDAcquireTimerParam;
  int ADtEDISAcquireTimerParam;
  int ADtEDISDetectorParam;
  int ADtEDCheckTimestampParam;
  int ADtEDCheckTimeWinParam;

  int ADtEDData1DAllocParam;
  int ADtEDData2DAllocParam;
  int ADtEDDataNDAllocParam;
  
  int ADtEDData1DCountParam;
  int ADtEDData2DCountParam;
  int ADtEDDataNDCountParam;
  int ADtEDDataN1CountParam;
  int ADtEDDataNDTriggerParam;

};

#endif //ADTED_H
