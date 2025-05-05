/**
 * /brief areaDetector driver that is a PVAccess neutron data client for tED.
 *
 * More detailed documentation can be found in the source file.
 * 
 * /author Matt Pearson
 * /date Sept 2024
 * 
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

// These are the drvInfo strings that are used to identify the parameters.
// They are used by asyn clients, including standard asyn device support.

// Main start, stop, reset parameters
#define ADtEDResetString            "ADTED_RESET"
#define ADtEDStartString            "ADTED_START"
#define ADtEDStopString             "ADTED_STOP"
#define ADtEDStopDelayString        "ADTED_STOP_DELAY"
#define ADtEDPauseString            "ADTED_PAUSE"
#define ADtEDEventDebugString       "ADTED_EVENT_DEBUG"
#define ADtEDStopMechString         "ADTED_STOP_MECH"
#define ADtEDStopValString          "ADTED_STOP_VAL"

// Status parameters, totals, rates, status flags, timers, etc
#define ADtEDSeqCounterString       "ADTED_SEQ_COUNTER"
#define ADtEDSeqRateString          "ADTED_SEQ_RATE"
#define ADtEDPulseCounterString     "ADTED_PULSE_COUNTER"
#define ADtEDEventRateString        "ADTED_EVENT_RATE"
#define ADtEDCountRateString        "ADTED_COUNT_RATE"
#define ADtEDEventTotalString       "ADTED_EVENT_TOTAL"
#define ADtEDCountTotalString       "ADTED_COUNT_TOTAL"
#define ADtEDSeqIDString            "ADTED_SEQ_ID"
#define ADtEDSeqIDMissingString     "ADTED_SEQ_ID_MISSING"
#define ADtEDSeqIDNumMissingString  "ADTED_SEQ_ID_NUM_MISSING"
#define ADtEDBadTimeStampString     "ADTED_BAD_TIMESTAMP"
#define ADtEDPChargeString          "ADTED_PCHARGE"
#define ADtEDPChargeIntString       "ADTED_PCHARGE_INT"
#define ADtEDAcquireTimerString     "ADTED_ACQUIRE_TIMER"
#define ADtEDNotPausedTimerString   "ADTED_NOTPAUSED_TIMER"

// Configuration parameters
#define ADtEDNumChannelsString       "ADTED_NUM_CHANNELS"
#define ADtEDPVNameString            "ADTED_PV_NAME"
#define ADtEDReqTypeString           "ADTED_REQ_TYPE"
#define ADtEDPixelIDStartString      "ADTED_PIXEL_ID_START"
#define ADtEDPixelIDEndString        "ADTED_PIXEL_ID_END"
#define ADtED1DSizeString            "ADTED_1D_SIZE"
#define ADtED2DSizeString            "ADTED_2D_SIZE"
#define ADtED1DArraySizeString       "ADTED_1D_ARRAY_SIZE"
#define ADtEDTSArraySizeString       "ADTED_TS_ARRAY_SIZE"
#define ADtEDTSStartString           "ADTED_TS_START"
#define ADtEDTSBinSizeString         "ADTED_TS_BINSIZE"
#define ADtEDTSSizeString            "ADTED_TS_SIZE"
#define ADtEDTSIdxString             "ADTED_TS_IDX"
#define ADtED1DMaxSizeString         "ADTED_1D_MAXSIZE"
#define ADtEDTSMaxSizeString         "ADTED_TS_MAXSIZE"
#define ADtED1DOffsetString          "ADTED_1D_OFFSET"
#define ADtED1DScaleString           "ADTED_1D_SCALE"
#define ADtED1DSOCtrlString          "ADTED_1D_SOCTRL"
#define ADtEDTimeResString           "ADTED_TIME_RES"
#define ADtEDCheckTimestampString    "ADTED_CHECK_TIMESTAMP"
#define ADtEDCheckTimeWinString      "ADTED_CHECK_TIMEWIN"

// Pixel mapping parameters
#define ADtEDPixelMapFileString     "ADTED_PIXEL_MAP_FILE"
#define ADtEDPixelMapPrintString    "ADTED_PIXEL_MAP_PRINT"
#define ADtEDPixelMapCtrlString   "ADTED_PIXEL_MAP_CTRL"

// Data integration, memory allocation and NDArray callbacks
#define ADtEDData1DAllocString       "ADTED_1D_ALLOC"
#define ADtEDData2DAllocString       "ADTED_2D_ALLOC"
#define ADtEDDataTSAllocString       "ADTED_TS_ALLOC"
#define ADtEDAllocSpaceString        "ADTED_ALLOC_SPACE"
#define ADtEDAllocSpaceStatusString  "ADTED_ALLOC_SPACE_STATUS"
#define ADtEDEventUpdatePeriodString "ADTED_EVENT_UPDATE_PERIOD"
#define ADtEDFrameUpdatePeriodString "ADTED_FRAME_UPDATE_PERIOD"
#define ADtEDDataCountString         "ADTED_COUNT"
#define ADtEDDataTSTriggerString     "ADTED_TS_TRIGGER"
#define ADtEDDataT1SelectString      "ADTED_T1_SELECT"
#define ADtED1DArrayResetString      "ADTED_1D_RESET"
#define ADtED2DArrayResetString      "ADTED_2D_RESET"
#define ADtEDDataTSStopCtrlString    "ADTED_TS_STOP_CTRL"
#define ADtEDData2DSaveString        "ADTED_2D_SAVE"
#define ADtEDDataTSSaveString        "ADTED_TS_SAVE"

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

  // These are the methods that we override from asynPortDriver 
  virtual asynStatus writeInt32(asynUser *pasynUser, epicsInt32 value);
  virtual asynStatus writeFloat64(asynUser *pasynUser, epicsFloat64 value);
  virtual asynStatus writeOctet(asynUser *pasynUser, const char *value, 
                                  size_t nChars, size_t *nActual);
  virtual void report(FILE *fp, int details);

  // Public functions that we need to tie into EPICS
  static asynStatus createFactory();
  void eventTask(void);
  void frameTask(void);
  void eventHandler(std::tr1::shared_ptr<epics::pvData::PVStructure> const &pv_struct, epicsUInt32 channelID);
  
 private:

  // Status for alloc memory.
  // The order needs to match the mbbi in the database. 
  enum class e_alloc_status {
    ok = 0,
    required,
    failed
  };

  // Asyn addresses for the NDArray types
  enum class e_asyn_addr {
    addr_1d = 0,
    addr_2d,
    addr_ts,
    addr_t1,
    addr_2d_save,
    addr_ts_save
  };

  // Stop mechanism options
  // The order needs to match the mbbo/mbbi in the database. 
  enum class e_stop_mech {
    external = 0,
    internal_time,
    internal_pcharge,
    internal_counts
  };
  
  // Private functions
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
  void checkForInternalStop(bool &eventUpdate);
  void updateParameters();
  bool updateTimestamps(int paused);
  asynStatus timestampHandler(std::tr1::shared_ptr<epics::pvData::PVStructure> const &pv_struct,
			      epicsUInt32 channelID, bool eventUpdate, bool &newPulse);

  // Function templates
  template <typename T, typename E>
  asynStatus checkArrays(const std::vector<T> &vec_1d,
			 const std::vector<T> &vec_2d,
			 const std::vector<E> &vec_ts);

  template <typename T>
  size_t resizeArray(std::vector<T> &vec, uint64_t size, int asynParam);

  template <typename T, typename E>
  void generateNDArrays(NDDataType_t dataType, const std::vector<T> &vec_1d, const std::vector<T> &vec_2d,
			const std::vector<E> &vec_ts, int arrayCounter,
			const epicsTimeStamp &nowTime, bool stopping);

  template <typename T>
  void generateNDArray(size_t sizex, size_t sizey, NDDataType_t dataType,
		       const std::vector<T> &arrayData, epicsUInt64 offset,
		       int arrayCounter, e_asyn_addr addr, const epicsTimeStamp &nowTime);

  template <typename T, typename E>
  void integrateData(epics::pvData::uint32 pixelsLength,
		     const epics::pvData::shared_vector<const epics::pvData::uint32> &pixelsData,
		     const epics::pvData::shared_vector<const epics::pvData::uint32> &tofData,
		     std::vector<T> &vec_1d, std::vector<T> &vec_2d, std::vector<E> &vec_ts);
  
  // Static data members
  static const epicsInt32 s_ADTED_MAX_STRING_SIZE;
  static const epicsInt32 s_ADTED_MAX_ADDR;
  static const epicsInt32 s_ADTED_MAX_CHANNELS;
  static const epicsInt32 s_ADTED_TS_IDX_2D;
  static const epicsInt32 s_ADTED_TS_IDX_TS;
  static const epicsUInt32 s_ADTED_NSEC_TO_SEC;
  static const epicsUInt32 s_ADTED_MSEC_TO_SEC;
  static const epicsFloat64 s_ADTED_DEFAULT_UPDATE_PERIOD;
  static const epicsFloat64 s_ADTED_MIN_DOUBLE;
  static const std::string s_className;

  // Dynamic members
  epicsUInt32 m_acquiring; 
  epicsUInt32 m_seqCounter[ADTED_MAX_CHANNELS];
  epicsUInt32 m_seqID[ADTED_MAX_CHANNELS];
  epicsUInt32 m_lastSeqID[ADTED_MAX_CHANNELS];
  bool m_newMonitor[ADTED_MAX_CHANNELS];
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
  std::vector<epicsInt32> m_pixelMap;
  bool m_dataAlloc;
  bool m_manualStop;
  epicsUInt32 m_eventsSinceLastUpdate;
  epicsUInt32 m_countsSinceLastUpdate;
  epicsUInt64 m_totalEvents;
  epicsUInt64 m_totalCounts;
  epics::pvData::PVTimeStamp m_PVTimeStamp;
  epics::pvData::TimeStamp m_TimeStamp[ADTED_MAX_CHANNELS];
  epics::pvData::TimeStamp m_TimeStampLast[ADTED_MAX_CHANNELS];
  epics::pvData::TimeStamp m_TimeStampLocal[ADTED_MAX_CHANNELS];
  epics::pvAccess::ChannelProvider::shared_pointer p_ChannelProvider;
  std::tr1::shared_ptr<tEDChannel::tEDChannelRequester> p_ChannelRequester;
  std::tr1::shared_ptr<tEDChannel::tEDMonitorRequester> p_MonitorRequester[ADTED_MAX_CHANNELS];
  epics::pvData::Monitor::shared_pointer p_Monitor[ADTED_MAX_CHANNELS];
  epics::pvAccess::Channel::shared_pointer p_Channel[ADTED_MAX_CHANNELS];

  // How best to deal with vectors of different types without resorting to
  // casting from void pointers or additional layers of indirection? For now
  // just define vectors to deal with the two expected cases (UInt16 and UInt32).
  // This only applies to the time series data and the other arrays are
  // kept at UInt32. For the time series arrays the space is only reserved
  // for the data type that we want to use.
  std::vector<epicsUInt32> m_DataInt32_1D;
  std::vector<epicsUInt32> m_DataInt32_2D;
  std::vector<epicsUInt32> m_DataInt32_TS;
  std::vector<epicsUInt16> m_DataInt16_TS;
  
  // Thread signaling
  epicsEventId m_startEvent;
  epicsEventId m_stopEvent;
  epicsEventId m_startFrame;
  epicsEventId m_stopFrame;

  // Const data initialized via constructor arguments
  const epicsUInt32 m_maxSizeX;
  const epicsUInt32 m_maxSizeY;
  const epicsUInt32 m_maxSize1D;
  const epicsUInt32 m_maxSizeTS;
  
  // Values used for pasynUser->reason, and indexes into the parameter library.
  // Main start, stop, reset parameters
  int ADtEDReset;
  int ADtEDStart;
  int ADtEDStop;
  int ADtEDStopDelay;
  int ADtEDPause;
  int ADtEDEventDebug;
  int ADtEDStopMech;
  int ADtEDStopVal;
  // Status parameters, totals, rates, status flags, timers, etc
  int ADtEDSeqCounter;
  int ADtEDSeqRate;
  int ADtEDPulseCounter;
  int ADtEDEventRate;
  int ADtEDCountRate;
  int ADtEDEventTotal;
  int ADtEDCountTotal;
  int ADtEDSeqID;
  int ADtEDSeqIDMissing;
  int ADtEDSeqIDNumMissing;
  int ADtEDBadTimeStamp;
  int ADtEDPCharge;
  int ADtEDPChargeInt;
  int ADtEDAcquireTimer;
  int ADtEDNotPausedTimer;
  // Configuration parameters
  int ADtEDNumChannels;
  int ADtEDPVName;
  int ADtEDReqType;
  int ADtEDPixelIDStart;
  int ADtEDPixelIDEnd;
  int ADtED1DSize;
  int ADtED2DSize;
  int ADtED1DArraySize;
  int ADtEDTSArraySize;
  int ADtEDTSStart;
  int ADtEDTSBinSize;
  int ADtEDTSSize;
  int ADtEDTSIdx;
  int ADtED1DMaxSize;
  int ADtEDTSMaxSize;
  int ADtED1DOffset;
  int ADtED1DScale;
  int ADtED1DSOCtrl;
  int ADtEDTimeRes;
  int ADtEDCheckTimestamp;
  int ADtEDCheckTimeWin;
  // Pixel mapping parameters
  int ADtEDPixelMapFile;
  int ADtEDPixelMapPrint;
  int ADtEDPixelMapCtrl;
  // Data integration, memory allocation and NDArray callbacks
  int ADtEDData1DAlloc;
  int ADtEDData2DAlloc;
  int ADtEDDataTSAlloc;
  int ADtEDAllocSpace;
  int ADtEDAllocSpaceStatus;  
  int ADtEDEventUpdatePeriod;
  int ADtEDFrameUpdatePeriod;
  int ADtEDDataCount;
  int ADtEDDataTSTrigger;
  int ADtEDDataT1Select;            
  int ADtED1DArrayReset;
  int ADtED2DArrayReset;
  int ADtEDDataTSStopCtrl;
  int ADtEDData2DSave;
  int ADtEDDataTSSave;

};

#endif //ADTED_H
