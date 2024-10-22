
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
#include <memory>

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
#define ADtEDCountRateParamString          "ADTED_COUNT_RATE"
#define ADtEDEventTotalParamString         "ADTED_EVENT_TOTAL"
#define ADtEDCountTotalParamString         "ADTED_COUNT_TOTAL"
#define ADtEDSeqIDParamString              "ADTED_SEQ_ID"
#define ADtEDSeqIDMissingParamString       "ADTED_SEQ_ID_MISSING"
#define ADtEDSeqIDNumMissingParamString    "ADTED_SEQ_ID_NUM_MISSING"
#define ADtEDBadTimeStampParamString       "ADTED_BAD_TIMESTAMP"
#define ADtEDPChargeParamString            "ADTED_PCHARGE"
#define ADtEDPChargeIntParamString         "ADTED_PCHARGE_INT"
#define ADtEDEventUpdatePeriodParamString  "ADTED_EVENT_UPDATE_PERIOD"
#define ADtEDFrameUpdatePeriodParamString  "ADTED_FRAME_UPDATE_PERIOD"
#define ADtEDAcquireTimerParamString       "ADTED_ACQUIRE_TIMER"
#define ADtEDCountTimerParamString         "ADTED_COUNT_TIMER"
#define ADtEDNumChannelsParamString        "ADTED_NUM_CHANNELS"
#define ADtEDPVNameParamString             "ADTED_PV_NAME"
#define ADtEDReqTypeParamString            "ADTED_REQ_TYPE"
#define ADtEDPixelIDStartParamString       "ADTED_PIXEL_ID_START"
#define ADtEDPixelIDEndParamString         "ADTED_PIXEL_ID_END"

#define ADtED1DSizeParamString             "ADTED_1D_SIZE"
#define ADtED2DSizeParamString             "ADTED_2D_SIZE"

#define ADtED1DArraySizeParamString         "ADTED_1D_ARRAY_SIZE"
#define ADtEDTSArraySizeParamString         "ADTED_TS_ARRAY_SIZE"

#define ADtEDTSStartParamString            "ADTED_TS_START"
#define ADtEDTSBinSizeParamString          "ADTED_TS_BINSIZE"
#define ADtEDTSSizeParamString             "ADTED_TS_SIZE"

#define ADtED1DMaxSizeParamString          "ADTED_1D_MAXSIZE"
#define ADtEDTSMaxSizeParamString          "ADTED_TS_MAXSIZE"

#define ADtED1DOffsetParamString           "ADTED_1D_OFFSET"
#define ADtED1DScaleParamString            "ADTED_1D_SCALE"

#define ADtEDTimeResParamString            "ADTED_TIME_RES"

#define ADtEDPixelMapFileParamString       "ADTED_PIXEL_MAP_FILE"
#define ADtEDPixelMapPrintParamString      "ADTED_DET_PIXEL_MAP_PRINT"
#define ADtEDPixelMapEnableParamString     "ADTED_DET_PIXEL_MAP_ENABLE"

#define ADtEDCheckTimestampParamString     "ADTED_CHECK_TIMESTAMP"
#define ADtEDCheckTimeWinParamString       "ADTED_CHECK_TIMEWIN"

#define ADtEDAllocSpaceParamString         "ADTED_ALLOC_SPACE"
#define ADtEDAllocSpaceStatusParamString   "ADTED_ALLOC_SPACE_STATUS"

#define ADtED1DArrayResetParamString       "ADTED_1D_RESET"
#define ADtED2DArrayResetParamString       "ADTED_2D_RESET"

// Parameters to control overall data integration, memory allocation and
// NDArray callbacks for each type of data (1D, 2D and TS)
#define ADtEDData1DAllocParamString      "ADTED_1D_ALLOC"
#define ADtEDData2DAllocParamString      "ADTED_2D_ALLOC"
#define ADtEDDataTSAllocParamString      "ADTED_TS_ALLOC"
#define ADtEDDataCountParamString      "ADTED_COUNT"
#define ADtEDDataTSTriggerParamString    "ADTED_TS_TRIGGER"
#define ADtEDDataT1SelectParamString     "ADTED_T1_SELECT"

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
  ADtED(const char *portName, int maxSizeX, int maxSizeY, int maxSize1D, int maxSizeTS,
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
  
  
  

  

  
 private:

  //Put private functions here
  void printPixelMap();
  asynStatus checkPixelMap();
  asynStatus setupChannelMonitor(const char *pvName, int channel);
  void resetTOFArray();
  void reset2DArray();
  void calculate2DSize(int sizeX, int sizeY);
  asynStatus rejectDuringAcquire(int paramIndex, int acquireStatus);
  void updateNDArrayTimestamp(NDArray *pNDArray, const epicsTimeStamp &nowTime);
  
  asynStatus allocArray(void);
  asynStatus clear1DArray(void);
  asynStatus clear2DArray(void);
  asynStatus clearAllArrays(void);
  asynStatus clearArrays(bool clear1D, bool clear2D, bool clearTS);
  asynStatus clearData(void);
  void updateEvents();
  
  template <typename T> asynStatus checkArrays(const std::vector<T> &vec_1d,
					       const std::vector<T> &vec_2d,
					       const std::vector<T> &vec_ts);
  template <typename T> size_t resizeArray(std::vector<T> &vec, int size, int asynParam);
  template <typename T> void generateNDArrays(NDDataType_t dataType, const std::vector<T> &vec_1d, const std::vector<T> &vec_2d,
					 const std::vector<T> &vec_ts, int arrayCounter,
					 const epicsTimeStamp &nowTime, bool stopping);
  template <typename T> void generateNDArray(size_t sizex, size_t sizey, NDDataType_t dataType,
					     const std::vector<T> &arrayData, int offset,
					     int arrayCounter, int addr, const epicsTimeStamp &nowTime);
  template <typename T> void integrateData(epics::pvData::uint32 pixelsLength,
					   const epics::pvData::shared_vector<const epics::pvData::uint32> &pixelsData,
					   const epics::pvData::shared_vector<const epics::pvData::uint32> &tofData,
					   std::vector<T> &vec_1d, std::vector<T> &vec_2d, std::vector<T> &vec_ts);
 
  //Put private static data members here
  static const epicsInt32 s_ADTED_MAX_STRING_SIZE;
  static const epicsInt32 s_ADTED_MAX_ADDR;
  static const epicsInt32 s_ADTED_MAX_CHANNELS;
  static const epicsUInt32 s_ADTED_NSEC_TO_SEC;
  static const epicsUInt32 s_ADTED_MSEC_TO_SEC;
  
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
  double m_lastUpdateSecs;
  double m_lastTimeSecs;
  double m_pauseTimeSecs;
  double m_timeDiffSecs;
  std::vector<epicsUInt32> m_DataInt32_1D;
  std::vector<epicsUInt32> m_DataInt32_2D;
  std::vector<epicsUInt32> m_DataInt32_TS;
  std::vector<epicsUInt16> m_DataInt16_1D;
  std::vector<epicsUInt16> m_DataInt16_2D;
  std::vector<epicsUInt16> m_DataInt16_TS;
  epicsUInt32 *p_pixelMap;
  epicsUInt32 m_pixelMapSize;
  bool m_dataAlloc;
  bool m_newMonitor[ADTED_MAX_CHANNELS];
  epicsUInt32 m_dataMaxSize;
  epicsUInt32 m_bufferMaxSize;
  epicsUInt32 m_detTofMax;
  epics::pvData::PVTimeStamp m_PVTimeStamp;
  epics::pvData::TimeStamp m_TimeStamp[ADTED_MAX_CHANNELS];
  epics::pvData::TimeStamp m_TimeStampLast[ADTED_MAX_CHANNELS];
  epics::pvData::TimeStamp m_TimeStampLocal[ADTED_MAX_CHANNELS];
  int m_pixelMappingEnabled;
  epicsUInt32 m_eventsSinceLastUpdate;
  epicsUInt32 m_countsSinceLastUpdate;
  epicsUInt64 m_totalEvents;
  epicsUInt64 m_totalCounts;
  epicsFloat64 m_timeResolution;
  
  epics::pvAccess::ChannelProvider::shared_pointer p_ChannelProvider;
  std::tr1::shared_ptr<tEDChannel::tEDChannelRequester> p_ChannelRequester;
  std::tr1::shared_ptr<tEDChannel::tEDMonitorRequester> p_MonitorRequester[ADTED_MAX_CHANNELS];
  epics::pvData::Monitor::shared_pointer p_Monitor[ADTED_MAX_CHANNELS];
  epics::pvAccess::Channel::shared_pointer p_Channel[ADTED_MAX_CHANNELS];

  //These are initialized once as constructor arguments
  const epicsUInt32 m_maxSizeX;
  const epicsUInt32 m_maxSizeY;
  const epicsUInt32 m_maxSize1D;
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
  int ADtEDCountRateParam;
  int ADtEDEventTotalParam;
  int ADtEDCountTotalParam;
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
  int ADtEDPixelIDStartParam;
  int ADtEDPixelIDEndParam;
  int ADtED1DSizeParam;
  int ADtED2DSizeParam;
  int ADtEDTSStartParam;
  int ADtEDTSBinSizeParam;
  int ADtEDTSSizeParam;
  int ADtED1DArraySizeParam;
  int ADtEDTSArraySizeParam;
  int ADtED1DMaxSizeParam;
  int ADtEDTSMaxSizeParam;
  int ADtED1DArrayResetParam;
  int ADtED2DArrayResetParam;
  //int ADtEDTOFArrayAutoResetParam;
  //int ADtED2DArrayAutoResetParam;
  int ADtEDEnabledParam;
  int ADtED1DOffsetParam;
  int ADtED1DScaleParam;
  int ADtEDTimeResParam;

  int ADtEDPixelMapFileParam;
  int ADtEDPixelMapPrintParam;
  int ADtEDPixelMapEnableParam;
  int ADtED1DMaxParam;
  int ADtEDAllocSpaceParam;
  int ADtEDAllocSpaceStatusParam;
  int ADtEDAcquireTimerParam;
  int ADtEDCountTimerParam;
  int ADtEDCheckTimestampParam;
  int ADtEDCheckTimeWinParam;

  int ADtEDData1DAllocParam;
  int ADtEDData2DAllocParam;
  int ADtEDDataTSAllocParam;
  
  int ADtEDDataCountParam;
  int ADtEDDataTSTriggerParam;
  int ADtEDDataT1SelectParam;

  
  

};

#endif //ADTED_H
