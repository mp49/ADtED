/**
 * /brief areaDetector driver that is a PVAccess for tED.
 * 
 * /author Matt Pearson
 * /date Sept 2024
 */

#include <iostream>
#include <string>
#include <stdexcept>
#include "dirent.h"
#include <sys/types.h>
#include <syscall.h> 
#include <stdexcept>
#include <algorithm>

// Epics headers
#include <epicsTime.h>
#include <epicsThread.h>
#include <epicsExport.h>
#include <epicsString.h>
#include <iocsh.h>
#include <drvSup.h>
#include <registryFunction.h>

// ADtED & PVAccess
#include "ADtED.h"
#include "tEDChannel.h"
#include "ADtEDFile.h"
#include <pv/pvData.h>
//May need these for compiling with V7
#if EPICS_PVA_MAJOR_VERSION >=6
  #include <pv/epicsException.h>
  #include <pv/createRequest.h>
  #include <pv/event.h>
  #include <pv/pvData.h>
  #include <pv/clientFactory.h>
  #include <pv/pvAccess.h>
  #include <pv/monitor.h>
#endif

using std::cout;
using std::cerr;
using std::endl;
using std::string;

//Note: we need this to compile with V7
#if EPICS_PVA_MAJOR_VERSION >=6
using epics::pvAccess::ChannelProviderRegistry;
#endif

using std::tr1::shared_ptr;
using tEDChannel::tEDChannelRequester;
using tEDChannel::tEDMonitorRequester;

//Definitions of static class data members
const epicsInt32 ADtED::s_ADTED_MAX_STRING_SIZE = ADTED_MAX_STRING_SIZE;
const epicsInt32 ADtED::s_ADTED_MAX_ADDR = ADTED_MAX_ADDR;
const epicsInt32 ADtED::s_ADTED_MAX_CHANNELS = ADTED_MAX_CHANNELS;
const epicsUInt32 ADtED::s_ADTED_NSEC_TO_SEC = ADTED_NSEC_TO_SEC;
const epicsUInt32 ADtED::s_ADTED_MSEC_TO_SEC = ADTED_MSEC_TO_SEC;

const string ADtED::s_className = "ADtED";

//C Function prototypes to tie in with EPICS
static void ADtEDEventTaskC(void *drvPvt);
static void ADtEDFrameTaskC(void *drvPvt);

/**
 * Constructor. 
 * This must be called in the Epics IOC startup file.
 * \param portName The Asyn port name to use
 * \param maxSizeX The max size of the 2D array in the X direction
 * \param maxSizeY The max size of the 2D array in the Y direction
 * \param maxSize1D The max size of the 1D TOF array
 * \param maxSizeTS The max number of 2D time slice bins
 * \param maxBuffers Used by asynPortDriver (set to -1 for unlimited)
 * \param maxMemory Used by asynPortDriver (set to -1 for unlimited)
 */
ADtED::ADtED(const char *portName, int maxSizeX, int maxSizeY, int maxSize1D, int maxSizeTS,
	     int maxBuffers, size_t maxMemory)
  : ADDriver(portName,
             s_ADTED_MAX_ADDR, /* maxAddr (each data array uses different asyn address for NDArray callbacks)*/ 
             0,
             maxBuffers,
             maxMemory,
             asynInt32Mask | asynInt32ArrayMask | asynInt64Mask | asynFloat64Mask | asynFloat32ArrayMask | asynFloat64ArrayMask | asynDrvUserMask | asynOctetMask | asynGenericPointerMask, /* Interface mask */
             asynInt32Mask | asynInt32ArrayMask | asynInt64Mask | asynFloat64Mask | asynFloat32ArrayMask | asynFloat64ArrayMask | asynOctetMask | asynGenericPointerMask,  /* Interrupt mask */
             ASYN_CANBLOCK | ASYN_MULTIDEVICE, /* asynFlags.*/
             1, /* Autoconnect */
             0, /* default priority */
             0), /* Default stack size*/
    m_maxSizeX(maxSizeX),
    m_maxSizeY(maxSizeY),
    m_maxSize1D(maxSize1D),
    m_maxSizeTS(maxSizeTS)
{
  int status = asynSuccess;
  string functionName(s_className + "::" + __func__);

  // Create the epicsEvents for signaling the threads.
  m_startEvent = epicsEventMustCreate(epicsEventEmpty);
  if (!m_startEvent) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s epicsEventCreate failure for start event.\n", functionName.c_str());
    return;
  }
  m_stopEvent = epicsEventMustCreate(epicsEventEmpty);
  if (!m_stopEvent) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s epicsEventCreate failure for stop event.\n", functionName.c_str());
    return;
  }
  m_startFrame = epicsEventMustCreate(epicsEventEmpty);
  if (!m_startFrame) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s epicsEventCreate failure for start frame.\n", functionName.c_str());
    return;
  }
  m_stopFrame = epicsEventMustCreate(epicsEventEmpty);
  if (!m_stopFrame) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s epicsEventCreate failure for stop frame.\n", functionName.c_str());
    return;
  }

  // Add the params to the paramLib 
  // createParam adds the parameters to all parameter lists automatically (using maxAddr).
  createParam(ADtEDResetParamString,              asynParamInt32,    &ADtEDResetParam);
  createParam(ADtEDStartParamString,              asynParamInt32,    &ADtEDStartParam);
  createParam(ADtEDStopParamString,               asynParamInt32,    &ADtEDStopParam);
  createParam(ADtEDStopDelayParamString,          asynParamFloat64,  &ADtEDStopDelayParam);
  createParam(ADtEDPauseParamString,              asynParamInt32,    &ADtEDPauseParam);
  createParam(ADtEDEventDebugParamString,         asynParamInt32,    &ADtEDEventDebugParam);
  createParam(ADtEDSeqCounterParamString,         asynParamInt32,    &ADtEDSeqCounterParam);
  createParam(ADtEDSeqRateParamString,            asynParamFloat64,  &ADtEDSeqRateParam);
  createParam(ADtEDPulseCounterParamString,       asynParamInt32,    &ADtEDPulseCounterParam);
  createParam(ADtEDEventRateParamString,          asynParamInt32,    &ADtEDEventRateParam);
  createParam(ADtEDCountRateParamString,          asynParamInt32,    &ADtEDCountRateParam);
  createParam(ADtEDEventTotalParamString,         asynParamInt64,    &ADtEDEventTotalParam);
  createParam(ADtEDCountTotalParamString,         asynParamInt64,    &ADtEDCountTotalParam);
  createParam(ADtEDAcquireTimerParamString,       asynParamFloat64,  &ADtEDAcquireTimerParam);
  createParam(ADtEDCountTimerParamString,         asynParamFloat64,  &ADtEDCountTimerParam);
  
  createParam(ADtEDSeqIDParamString,              asynParamInt32,    &ADtEDSeqIDParam);
  createParam(ADtEDSeqIDMissingParamString,       asynParamInt32,    &ADtEDSeqIDMissingParam);
  createParam(ADtEDSeqIDNumMissingParamString,    asynParamInt32,    &ADtEDSeqIDNumMissingParam);
  createParam(ADtEDBadTimeStampParamString,       asynParamInt32,    &ADtEDBadTimeStampParam);
  createParam(ADtEDPChargeParamString,            asynParamFloat64,  &ADtEDPChargeParam);
  createParam(ADtEDPChargeIntParamString,         asynParamFloat64,  &ADtEDPChargeIntParam);
  createParam(ADtEDEventUpdatePeriodParamString,  asynParamFloat64,  &ADtEDEventUpdatePeriodParam);
  createParam(ADtEDFrameUpdatePeriodParamString,  asynParamFloat64,  &ADtEDFrameUpdatePeriodParam);
  createParam(ADtEDNumChannelsParamString,        asynParamInt32,    &ADtEDNumChannelsParam);
  createParam(ADtEDPVNameParamString,             asynParamOctet,    &ADtEDPVNameParam);
  createParam(ADtEDReqTypeParamString,            asynParamInt32,    &ADtEDReqTypeParam);

  createParam(ADtEDPixelIDStartParamString,   asynParamInt32,    &ADtEDPixelIDStartParam);
  createParam(ADtEDPixelIDEndParamString,     asynParamInt32,    &ADtEDPixelIDEndParam);
  createParam(ADtED1DSizeParamString,    asynParamInt32,    &ADtED1DSizeParam);
  createParam(ADtED2DSizeParamString,    asynParamInt32,    &ADtED2DSizeParam);
  createParam(ADtEDTSStartParamString,      asynParamFloat64,    &ADtEDTSStartParam);
  createParam(ADtEDTSBinSizeParamString,      asynParamFloat64,    &ADtEDTSBinSizeParam);
  createParam(ADtEDTSSizeParamString,      asynParamInt32,    &ADtEDTSSizeParam);
  createParam(ADtED1DMaxSizeParamString,    asynParamInt32,    &ADtED1DMaxSizeParam);
  createParam(ADtEDTSMaxSizeParamString,    asynParamInt32,    &ADtEDTSMaxSizeParam);
  createParam(ADtED1DArraySizeParamString,    asynParamInt32,    &ADtED1DArraySizeParam);
  createParam(ADtEDTSArraySizeParamString,    asynParamInt32,    &ADtEDTSArraySizeParam);
  
  createParam(ADtED1DOffsetParamString,  asynParamFloat64,  &ADtED1DOffsetParam);
  createParam(ADtED1DScaleParamString,   asynParamFloat64,  &ADtED1DScaleParam);
  createParam(ADtEDTimeResParamString,   asynParamFloat64,  &ADtEDTimeResParam);
  createParam(ADtEDCheckTimestampParamString,     asynParamInt32,    &ADtEDCheckTimestampParam);
  createParam(ADtEDCheckTimeWinParamString,       asynParamFloat64,  &ADtEDCheckTimeWinParam);

  createParam(ADtED1DArrayResetParamString,     asynParamInt32,    &ADtED1DArrayResetParam);
  createParam(ADtED2DArrayResetParamString,     asynParamInt32,    &ADtED2DArrayResetParam);

  createParam(ADtEDPixelMapFileParamString,    asynParamOctet,    &ADtEDPixelMapFileParam);
  createParam(ADtEDPixelMapPrintParamString,   asynParamInt32,    &ADtEDPixelMapPrintParam);
  createParam(ADtEDPixelMapEnableParamString,  asynParamInt32,    &ADtEDPixelMapEnableParam);

  createParam(ADtEDAllocSpaceParamString,         asynParamInt32,    &ADtEDAllocSpaceParam);
  createParam(ADtEDAllocSpaceStatusParamString,   asynParamInt32,    &ADtEDAllocSpaceStatusParam);

  createParam(ADtEDData1DAllocParamString,           asynParamInt32,  &ADtEDData1DAllocParam);
  createParam(ADtEDData2DAllocParamString,           asynParamInt32,  &ADtEDData2DAllocParam);
  createParam(ADtEDDataTSAllocParamString,           asynParamInt32,  &ADtEDDataTSAllocParam);
  createParam(ADtEDDataCountParamString,           asynParamInt32,  &ADtEDDataCountParam);
  createParam(ADtEDDataTSTriggerParamString,         asynParamInt32,  &ADtEDDataTSTriggerParam);
  createParam(ADtEDDataT1SelectParamString,          asynParamInt32,  &ADtEDDataT1SelectParam);
  
  //Initialize non static, non const, data members
  m_acquiring = 0;
  for (int chan=0; chan<s_ADTED_MAX_CHANNELS; ++chan) {
    m_seqCounter[chan] = 0;
    m_seqID[chan] = 0;
    m_lastSeqID[chan] = -1; //Init to -1 to catch packet trains stuck at zero
    m_newMonitor[chan] = false;
  }
  m_pulseCounter = 0;
  m_pChargeInt = 0.0;
  m_nowTimeSecs = 0.0;
  m_startTimeSecs = 0.0;
  m_lastUpdateSecs = 0.0;
  m_lastTimeSecs = 0.0;
  m_pauseTimeSecs = 0.0;
  
  m_dataAlloc = true;
  m_dataMaxSize = 0;
  m_bufferMaxSize = 0;
  for (int chan=0; chan<s_ADTED_MAX_CHANNELS; ++chan) {
    m_TimeStamp[chan].put(0,0);
    m_TimeStampLast[chan].put(0,0);
    m_TimeStampLocal[chan].put(0,0);
  }

  p_pixelMap = NULL;
  m_pixelMapSize = 0;
  m_pixelMappingEnabled = 0;
  m_eventsSinceLastUpdate = 0;
  m_countsSinceLastUpdate = 0;
  m_totalEvents = 0;
  m_totalCounts = 0;
  
  // Create the thread that reads the events and does integration 
  status = (epicsThreadCreate("ADtEDEventTask",
                            epicsThreadPriorityHigh,
                            epicsThreadGetStackSize(epicsThreadStackMedium),
                            (EPICSTHREADFUNC)ADtEDEventTaskC,
                            this) == NULL);
  if (status) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s epicsThreadCreate failure for ADtEDEventTask.\n", functionName.c_str());
    return;
  }

  // Create the thread that copies the frames for areaDetector plugins 
  status = (epicsThreadCreate("ADtEDFrameTask",
                            epicsThreadPriorityMedium,
                            epicsThreadGetStackSize(epicsThreadStackMedium),
                            (EPICSTHREADFUNC)ADtEDFrameTaskC,
                            this) == NULL);
  if (status) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s epicsThreadCreate failure for ADtEDFrameTask.\n", functionName.c_str());
    return;
  }

  std::string channelStr("ADtED Channel");
  std::string monitorStr("ADtED Monitor");
  p_ChannelRequester = (shared_ptr<tEDChannelRequester>)(new tEDChannelRequester(channelStr)); 
  if (!p_ChannelRequester) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s ERROR: failed to create tEDChannelRequester.\n", functionName.c_str());
    return;
  }
  
  // Create a different monitor requestor for each PVAccess channel that we want to connect to. This is
  // so we can distinguish which channel caused a monitor, which is necessary in the eventHandler function.
  for (int channel=0; channel<s_ADTED_MAX_CHANNELS; ++channel) {
    p_MonitorRequester[channel] = (shared_ptr<tEDMonitorRequester>)(new tEDMonitorRequester(monitorStr, this, channel));  
    if (!p_MonitorRequester[channel]) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
		"%s ERROR: failed to create tEDMonitorRequester. channel: %d\n", functionName.c_str(), channel);
      return;
    }
  }

  bool paramStatus = true;
  // Initialise any paramLib parameters that need passing up to device support
  paramStatus = ((setIntegerParam(ADAcquire, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADStatus, ADStatusIdle) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtED1DMaxSizeParam, m_maxSize1D) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADMaxSizeX, m_maxSizeX) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADMaxSizeY, m_maxSizeY) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDTSMaxSizeParam, m_maxSizeTS) == asynSuccess) && paramStatus);
  
  paramStatus = ((setIntegerParam(ADtEDResetParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDStartParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDStopParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDPauseParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDEventDebugParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDPulseCounterParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDEventRateParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDCountRateParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setInteger64Param(ADtEDEventTotalParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setInteger64Param(ADtEDCountTotalParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDPChargeParam, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDPChargeIntParam, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDNumChannelsParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDAcquireTimerParam, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDCountTimerParam, 0.0) == asynSuccess) && paramStatus);
  
  // Channel params (0-based)
  for (int chan=0; chan<s_ADTED_MAX_CHANNELS; chan++) {
    paramStatus = ((setIntegerParam(chan, ADtEDSeqCounterParam, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setDoubleParam(chan, ADtEDSeqRateParam, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setIntegerParam(chan, ADtEDSeqIDParam, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setStringParam(chan, ADtEDPVNameParam, " ") == asynSuccess) && paramStatus);
    paramStatus = ((setIntegerParam(chan, ADtEDSeqIDMissingParam, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setIntegerParam(chan, ADtEDSeqIDNumMissingParam, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setIntegerParam(chan, ADtEDCheckTimestampParam, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setDoubleParam(chan, ADtEDCheckTimeWinParam, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setIntegerParam(chan, ADtEDBadTimeStampParam, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setIntegerParam(chan, ADtEDReqTypeParam, 0) == asynSuccess) && paramStatus);
  }
 
  paramStatus = ((setIntegerParam(ADtEDPixelIDStartParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDPixelIDEndParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtED1DSizeParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADSizeX, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADSizeY, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(NDArraySize, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtED1DArraySizeParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDTSArraySizeParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtED2DSizeParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDTSStartParam, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDTSBinSizeParam, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDTSSizeParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtED1DOffsetParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtED1DScaleParam, 1) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDTimeResParam, 0) == asynSuccess) && paramStatus);
  
  paramStatus = ((setStringParam(ADtEDPixelMapFileParam, " ") == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDPixelMapEnableParam, 0) == asynSuccess) && paramStatus);
 
  paramStatus = ((setIntegerParam(ADtEDData1DAllocParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDData2DAllocParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDDataTSAllocParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDDataCountParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDDataTSTriggerParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDDataT1SelectParam, 0) == asynSuccess) && paramStatus);
  
  paramStatus = ((setIntegerParam(ADtEDAllocSpaceParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDAllocSpaceStatusParam, static_cast<epicsUInt32>(e_alloc_status::ok)) == asynSuccess) && paramStatus);
  paramStatus = ((setStringParam (ADManufacturer, "SNS") == asynSuccess) && paramStatus);
  paramStatus = ((setStringParam (ADModel, "tED areaDetector") == asynSuccess) && paramStatus);
 
  callParamCallbacks();

  if (!paramStatus) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s. unable to initialize driver parameters.\n", functionName.c_str());
  }

  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s end of constructor.\n", functionName.c_str());

}

/**
 * Destructor. Should never get here.
 */
ADtED::~ADtED() 
{
  string functionName(s_className + "::" + __func__);
  asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s called.\n", functionName.c_str());
}

/**
 * Class function to create a PVAccess client factory
 */
asynStatus ADtED::createFactory()
{
  try {
    printf("Starting ClientFactory::start()\n");
    epics::pvAccess::ClientFactory::start();
  } catch (std::exception &e)  {
    fprintf(stderr, "ERROR: Exception for ClientFactory::start(). Exception: %s\n", e.what());
    return asynError;
  }

  epicsThreadSleep(1);

  return asynSuccess;

}


/** Report status of the driver.
  * Prints details about the detector in us if details>0.
  * It then calls the ADDriver::report() method.
  * \param[in] fp File pointed passed by caller where the output is written to.
  * \param[in] details Controls the level of detail in the report. */
void ADtED::report(FILE *fp, int details)
{
 
  fprintf(fp, "ADtED::report.\n");

  fprintf(fp, "ADtED port=%s\n", this->portName);
  if (details > 0) { 
    fprintf(fp, "ADtED driver details...\n");
  }

  fprintf(fp, "ADtED finished.\n");
  
  //Call the base class method
  asynNDArrayDriver::report(fp, details);

}

/**
 * Reimplementing this function from ADDriver to deal with integer values.
 */ 
asynStatus ADtED::writeInt32(asynUser *pasynUser, epicsInt32 value)
{
  asynStatus status = asynSuccess;
  int function = pasynUser->reason;
  int addr = 0;
  int adStatus = 0;
  epicsTimeStamp currentTime;
  double currentTimeSecs = 0.0;
  string functionName(s_className + "::" + __func__);
  
  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s entry.\n", functionName.c_str());

  //Read address
  status = getAddress(pasynUser, &addr); 
  if (status!=asynSuccess) {
    return(status);
  }

  getIntegerParam(ADStatus, &adStatus);
  
  if (function == ADtEDResetParam) {
    cout << "Reset Data." << endl;
    //On a reset need to set the m_lastUpdateSecs to the current time so that the next update
    //to the PVs is synchronous to the reset.
    epicsTimeGetCurrent(&currentTime);
    currentTimeSecs = currentTime.secPastEpoch + (static_cast<epicsFloat64>(currentTime.nsec) / s_ADTED_NSEC_TO_SEC);
    m_lastUpdateSecs = currentTimeSecs;
    if (clearData() != asynSuccess) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: ERROR: failed to run clearData on reset.\n", functionName.c_str());
    }
  } else if (function == ADtEDPauseParam) {
    if (value) {
      printf("%s pause.\n", functionName.c_str());
    } else {
      int paused = 0;
      getIntegerParam(ADtEDPauseParam, &paused);
      if (paused) {
        printf("%s unpause.\n", functionName.c_str());
      }
    }
  } else if (function == ADtEDStartParam) {
    if (value) {
      if ((adStatus == ADStatusIdle) || (adStatus == ADStatusError) || (adStatus == ADStatusAborted)) {
	printf("%s start acqusition & clear data.\n", functionName.c_str());
        if (clearData() != asynSuccess) {
          asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: ERROR: failed to run clearData on start.\n", functionName.c_str());
        }
	asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s start reading events.\n", functionName.c_str());
        setIntegerParam(ADtEDPauseParam, 0);
	setIntegerParam(ADtEDDataTSTriggerParam, 0);
        epicsEventSignal(this->m_startEvent);
      } else {
        // If we have tried to Start while still acquiring, we need
        // to clear the busy record anyway. Print an error so we know about it. This should be
	// be prevented by correct use of the database logic. Cannot clear the busy record from this thread.
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
                  "%s: tried to Start from an invalid state (ADStatus=%d).\n", functionName.c_str(), adStatus);
        return asynError;
      }
    } 
  } else if (function == ADtEDStopParam) {
    if (value) {
      if (adStatus == ADStatusAcquire) {
        printf("%s stop acqusition.\n", functionName.c_str());
        asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s stop reading events.\n", functionName.c_str());
        setIntegerParam(ADtEDPauseParam, 0);
        epicsEventSignal(this->m_stopEvent);
      } else {
        // If we have tried to Stop while not acquiring, or some other state, we need
        // to clear the busy record anyway. Print an error so we know about it. This should be
	// be prevented by correct use of the database logic. Cannot clear the busy record from this thread.
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
                  "%s: Tried to Stop from an invalid state (ADStatus=%d).\n", functionName.c_str(), adStatus);
        return asynError;
      }
    }
  } else if (function == ADtEDReqTypeParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      if (value == 0) { 
        printf("%s setting monitor request type to Default for channel %d\n", functionName.c_str(), addr);
      } else {
	printf("%s Setting monitor request type to No Data Events for channel %d\n", functionName.c_str(), addr);
      }
      m_newMonitor[addr] = true;
    } else {
      return asynError;
    }
  } else if (function == ADtEDPixelIDStartParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      m_dataAlloc = true;
    } else {
      return asynError;
    }
  } else if (function == ADtEDPixelIDEndParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      m_dataAlloc = true;
    } else {
      return asynError;
    }
  } else if (function == ADtED1DSizeParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      m_dataAlloc = true;
      value = std::max(1, std::min(value, static_cast<int32_t>(m_maxSize1D)));
    } else {
      return asynError;
    }
  } else if (function == ADSizeX) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      m_dataAlloc = true;
      value = std::max(1, std::min(value, static_cast<int32_t>(m_maxSizeX)));
      int sizeY = 0;
      getIntegerParam(ADSizeY, &sizeY);
      calculate2DSize(value, sizeY);
    } else {
      return asynError;
    }
  } else if (function == ADSizeY) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      m_dataAlloc = true;
      value = std::max(1, std::min(value, static_cast<int32_t>(m_maxSizeY)));
      int sizeX = 0;
      getIntegerParam(ADSizeX, &sizeX);
      calculate2DSize(sizeX, value);
    } else {
      return asynError;
    } 
  } else if (function == ADtEDTSSizeParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      m_dataAlloc = true;
      value = std::max(1, std::min(value, static_cast<int32_t>(m_maxSizeTS)));
    } else {
      return asynError;
    } 
  } else if (function == ADtEDDataT1SelectParam) {
    int size_ts = 0;
    getIntegerParam(ADtEDTSSizeParam, &size_ts);
    value = std::max(0, std::min(value, static_cast<int32_t>(size_ts)));

    // If we are not acquiring data, permit the user to generate a single time
    // slice from the series of 2D image data (addr 3). This allows single time
    // slice visualization after acquisition has stopped.
    if (adStatus != ADStatusAcquire) {
      int count = 0;
      int alloc_ts = 0;
      int size_x = 0;
      int size_y = 0;
      int arrayCounter = 0;
      int data_type = 0;
      epicsTimeStamp nowTime;
      getIntegerParam(ADtEDDataCountParam, &count);
      getIntegerParam(ADtEDDataTSAllocParam, &alloc_ts);
      getIntegerParam(ADSizeX, &size_x);
      getIntegerParam(ADSizeY, &size_y);
      getIntegerParam(NDArrayCounter, &arrayCounter);
      getIntegerParam(NDDataType, &data_type);
      epicsTimeGetCurrent(&nowTime);
      if (count && alloc_ts) {
	int offset = size_x * size_y * value;
	if ((data_type == NDUInt16) && (checkArrays(m_DataInt16_1D, m_DataInt16_2D, m_DataInt16_TS) == asynSuccess)) {
	  generateNDArray(size_x, size_y, NDUInt16, m_DataInt16_TS, offset, arrayCounter, 3, nowTime);
	} else if ((data_type == NDUInt32) && (checkArrays(m_DataInt16_1D, m_DataInt16_2D, m_DataInt16_TS) == asynSuccess)) {
	  generateNDArray(size_x, size_y, NDUInt32, m_DataInt32_TS, offset, arrayCounter, 3, nowTime);
	}
      }
    }
  } else if ((function == ADtEDData1DAllocParam) ||
	     (function == ADtEDData2DAllocParam) ||
	     (function == ADtEDDataTSAllocParam) ||
	     (function == NDDataType)) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      m_dataAlloc = true;
    } else {
      return asynError;
    }
  } else if (function == ADtEDAllocSpaceParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      if (allocArray() != asynSuccess) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: ERROR: failed to allocate array.\n", functionName.c_str());
        setIntegerParam(ADtEDAllocSpaceStatusParam, static_cast<epicsUInt32>(e_alloc_status::failed));
        setStringParam(ADStatusMessage, "allocArray Error");
        setIntegerParam(ADStatus, ADStatusError);
        callParamCallbacks();
        return asynError;
      }
    } else {
	return asynError;
    }
  } else if (function == ADtEDNumChannelsParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      value = std::max(1, std::min(value, static_cast<int32_t>(s_ADTED_MAX_CHANNELS)));
    } else {
      return asynError;
    }
  } else if (function == ADtEDPixelMapPrintParam) {
    //printPixelMap(addr);
  } else if (function == ADtED1DArrayResetParam) {
    clear1DArray();
  } else if (function == ADtED2DArrayResetParam) {
    clear2DArray();
  } else if (function == ADtEDCheckTimestampParam) {
    if (value == 0) {
      setIntegerParam(addr, ADtEDBadTimeStampParam, 0);
    }
  } else if (function == ADtEDDataTSTriggerParam) {
    printf("%s. time slices arrays output request.\n", functionName.c_str());
  }

  if (m_dataAlloc) {
    setIntegerParam(ADtEDAllocSpaceStatusParam, static_cast<epicsUInt32>(e_alloc_status::required));
    callParamCallbacks();
  }

  if (status != asynSuccess) {
    callParamCallbacks(addr);
    return asynError;
  }

  status = (asynStatus) setIntegerParam(addr, function, value);
  if (status!=asynSuccess) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
              "%s error setting parameter. addr: %d, asynUser->reason: %d, value: %d\n", 
              functionName.c_str(), addr, function, value);
    return(status);
  }

  //Do callbacks so higher layers see any changes 
  callParamCallbacks(addr);

  return status;
}

/**
 * Calculate and set the 2D image size based on X and Y size
 *
 * \param sizeX The size in the X direction
 * \param sizeY The size in the Y direction
 */
void ADtED::calculate2DSize(int sizeX, int sizeY)
{
  setIntegerParam(ADtED2DSizeParam, sizeX*sizeY);
}

/**
 * Reject setting a parameter (by returning asynError) if we are
 * acquiring data. This is useful when attempting to set parameters
 * that affect the array sizes.
 *
 * \param paramIndex The parameter index
 * \param acquireStatus The acquisition status
 */
asynStatus ADtED::rejectDuringAcquire(int paramIndex, int acquireStatus)
{
  string functionName(s_className + "::" + __func__);
  if (acquireStatus == ADStatusAcquire) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s cannot configure param %d during acquisition.\n",
	      functionName.c_str(), paramIndex);
    return asynError;
  }
  return asynSuccess;
}


  

/**
 * Reimplementing this function from ADDriver to deal with floating point values.
 */ 
asynStatus ADtED::writeFloat64(asynUser *pasynUser, epicsFloat64 value)
{
  int function = pasynUser->reason;
  int addr = 0;
  int adStatus = 0;
  asynStatus status = asynSuccess;
  string functionName(s_className + "::" + __func__);
 
  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW,
	    "%s asynUser->reason: %d, value: %f, addr: %d\n",
	    functionName.c_str(), function, value, addr);

  //Read address (ie. det number).
  status = getAddress(pasynUser, &addr); 
  if (status!=asynSuccess) {
    return(status);
  }

  getIntegerParam(ADStatus, &adStatus);
  
  if (function == ADtEDTimeResParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      value = std::max(0.0, value);
    } else {
      return asynError;
    }
  } else if (function == ADtEDTSStartParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      value = std::max(0.0, value);
    } else {
      return asynError;
    }
  } else if (function == ADtEDTSBinSizeParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      value = std::max(0.0, value);
    } else {
      return asynError;
    }
  }

  
  if (status != asynSuccess) {
    callParamCallbacks(addr);
    return asynError;
  }

  //Set in param lib so the user sees a readback straight away. We might overwrite this in the 
  //status task, depending on the parameter.
  status = (asynStatus) setDoubleParam(addr, function, value);
  if (status!=asynSuccess) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
              "%s Error Setting Parameter. Asyn addr: %d, asynUser->reason: %d, value: %f\n", 
              functionName.c_str(), addr, function, value);
    return(status);
  }
  
  //Do callbacks so higher layers see any changes 
  callParamCallbacks(addr);
  
  return status;
}



/**
 * Reimplementing this function from asynNDArrayDriver to deal with strings.
 */
asynStatus ADtED::writeOctet(asynUser *pasynUser, const char *value, 
                                    size_t nChars, size_t *nActual)
{
  int function = pasynUser->reason;
  int addr = 0;
  asynStatus status = asynSuccess;
  string functionName(s_className + "::" + __func__);

  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s entry.\n", functionName.c_str());
   
  //Read address (ie. det number).
  status = getAddress(pasynUser, &addr); 
  if (status!=asynSuccess) {
    return(status);
  }
    
  if (function == ADtEDPixelMapFileParam) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, 
              "%s Set Pixel Map File: %s.\n", functionName.c_str(), value);
    
    if (p_pixelMap) {
      free(p_pixelMap);
      p_pixelMap = NULL;
      m_pixelMapSize = 0;
    }
    
    try {
      ADtEDFile file = ADtEDFile(value);
      if (file.getSize() != 0) {
        m_pixelMapSize = file.getSize();
        if (p_pixelMap == NULL) {
          p_pixelMap = static_cast<epicsUInt32 *>(calloc(m_pixelMapSize, sizeof(epicsUInt32)));
        }
        file.readDataIntoIntArray(&p_pixelMap);
        
	if ((status = checkPixelMap()) == asynError) {
	  free(p_pixelMap);
	  p_pixelMap = NULL;
	}
        
      }
    } catch (std::exception &e) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
                "%s error parsing pixel mapping file. addr: %d. %s\n", functionName.c_str(), addr, e.what());
      free(p_pixelMap);
      p_pixelMap = NULL;
    }
  } 
  
  if (status != asynSuccess) {
    callParamCallbacks(addr);
    return asynError;
  }
  
  // Set the parameter in the parameter library. 
  status = (asynStatus)setStringParam(addr, function, (char *)value);
  // Do callbacks so higher layers see any changes 
  status = (asynStatus)callParamCallbacks(addr);
  
  if (status) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
              "%s Error Setting Parameter. asynUser->reason: %d\n", 
              functionName.c_str(), function);
  }
  
  *nActual = nChars;
  return status;
}

/**
 * Allocate local storage for event handler. This is only done when any of the detector
 * sizes, time-slicing or TOF range has changed. The function allocates several arrays 
 * according to this scheme:
 *
 * m_DataInt[16|32]_1D - Array for 1D TOF spectrum (single 1D array)
 * m_DataInt[16|32]_2D - Array for fully integrated 2D image (single 1D array large enough to hold the 2D image)
 * m_DataInt[16|32]_TS - Array for N 2D images according to the time-slice scheme (single 1D array large enough 
 *                       to hold the entire series of 2D images)
 */
asynStatus ADtED::allocArray(void) 
{
  asynStatus status = asynSuccess;
  string functionName(s_className + "::" + __func__);
  
  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s entry.", functionName.c_str());
 
  if (m_dataAlloc != true) {
    //Nothing has changed
    return asynSuccess;
  }

  // read 1D and 2D sizes, and number of time-slices
  int size_1d = 0;
  int size_2d = 0;
  int size_ts = 0;
  int alloc_1d = 0;
  int alloc_2d = 0;
  int alloc_ts = 0;
  int data_type = 0;
  getIntegerParam(ADtED1DSizeParam, &size_1d);
  getIntegerParam(ADtED2DSizeParam, &size_2d);
  getIntegerParam(ADtEDTSSizeParam, &size_ts);
  getIntegerParam(ADtEDData1DAllocParam, &alloc_1d);
  getIntegerParam(ADtEDData2DAllocParam, &alloc_2d);
  getIntegerParam(ADtEDDataTSAllocParam, &alloc_ts);
  getIntegerParam(NDDataType, &data_type);
  
  // enforce limits
  size_1d = std::max(1, std::min(size_1d, static_cast<int32_t>(m_maxSize1D)));
  size_2d = std::max(1, std::min(size_2d, static_cast<int32_t>(m_maxSizeX*m_maxSizeY)));
  size_ts = std::max(1, std::min(size_ts, static_cast<int32_t>(m_maxSizeTS)));

  if (alloc_1d == 0) size_1d = 0;
  if (alloc_2d == 0) size_2d = 0;
  if (alloc_ts == 0) size_ts = 0;
  
  printf("%s: size_1d: %d, size_2d: %d, size_ts: %d, data_type: %d\n",
	 functionName.c_str(), size_1d, size_2d, size_ts, data_type);
  
  printf("%s: allocating data memory...\n", functionName.c_str());
  try {
    size_t array_size = 0;
    if (data_type == NDUInt16) {
      array_size = resizeArray(m_DataInt16_1D, size_1d, ADtED1DArraySizeParam);
      printf("%s: 1D Array Size: %ld\n", functionName.c_str(), array_size);
      array_size = resizeArray(m_DataInt16_2D, size_2d, NDArraySize);
      printf("%s: 2D Array Size: %ld\n", functionName.c_str(), array_size);
      array_size = resizeArray(m_DataInt16_TS, size_2d*size_ts, ADtEDTSArraySizeParam);
      printf("%s: TS Array Size: %ld\n", functionName.c_str(), array_size);
      resizeArray(m_DataInt32_1D, 0, 0);
      resizeArray(m_DataInt32_2D, 0, 0);
      resizeArray(m_DataInt32_TS, 0, 0);
      
    } else if (data_type == NDUInt32) {
      array_size = resizeArray(m_DataInt32_1D, size_1d, ADtED1DArraySizeParam);
      printf("%s: 1D Array Size: %ld\n", functionName.c_str(), array_size);
      array_size = resizeArray(m_DataInt32_2D, size_2d, NDArraySize);
      printf("%s: 2D Array Size: %ld\n", functionName.c_str(), array_size);
      array_size = resizeArray(m_DataInt32_TS, size_2d*size_ts, ADtEDTSArraySizeParam);
      printf("%s: TS Array Size: %ld\n", functionName.c_str(), array_size);
      resizeArray(m_DataInt16_1D, 0, 0);
      resizeArray(m_DataInt16_2D, 0, 0);
      resizeArray(m_DataInt16_TS, 0, 0);
    }
  } catch (std::exception &e) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s exception when allocating memory. %s\n",
	      functionName.c_str(), e.what());
    status = asynError;
  }

  if (status == asynSuccess) {
    m_dataAlloc = false;
    setIntegerParam(ADtEDAllocSpaceStatusParam, static_cast<epicsUInt32>(e_alloc_status::ok));
  }
    
  return status;
}

template <typename T> 
size_t ADtED::resizeArray(std::vector<T> &vec, int size, int asynParam)
{
   vec.resize(size, 0);
   vec.shrink_to_fit();
   if (asynParam > 0) {
     setIntegerParam(asynParam, vec.size()*sizeof(T));
   }
   return vec.size();
}

/**
 * Check the data arrays are correct sizes
 */
template <typename T>
asynStatus ADtED::checkArrays(const std::vector<T> &vec_1d, const std::vector<T> &vec_2d, const std::vector<T> &vec_ts)
{
  int size_1d = 0;
  int size_2d = 0;
  int size_ts = 0;
  int alloc_1d = 0;
  int alloc_2d = 0;
  int alloc_ts = 0;
  asynStatus status = asynSuccess;
  string functionName(s_className + "::" + __func__);
  
  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s", functionName.c_str());

  getIntegerParam(ADtED1DSizeParam, &size_1d);
  getIntegerParam(ADtED2DSizeParam, &size_2d);
  getIntegerParam(ADtEDTSSizeParam, &size_ts);
  getIntegerParam(ADtEDData1DAllocParam, &alloc_1d);
  getIntegerParam(ADtEDData2DAllocParam, &alloc_2d);
  getIntegerParam(ADtEDDataTSAllocParam, &alloc_ts);

  if (alloc_1d == 1) {
    if (vec_1d.size() != static_cast<epicsUInt32>(size_1d)) {
      status = asynError;
    }
  }
  if (alloc_2d == 1) {
    if (vec_2d.size() != static_cast<epicsUInt32>(size_2d)) {
      status = asynError;
    }
  }
  if (alloc_ts == 1) {
    if (vec_ts.size() != static_cast<epicsUInt32>(size_2d*size_ts)) {
      status = asynError;
    }
  }

  return status;
}


/**
 * For debug purposes, print pixel map array to stdout.
 */
void ADtED::printPixelMap()
{ 
  printf("ADtED::printPixelMap.\n");
  if ((m_pixelMapSize > 0) && (p_pixelMap)) {
    printf("m_pixelMapSize: %d\n", m_pixelMapSize);
    for (epicsUInt32 index=0; index<m_pixelMapSize; ++index) {
      printf("p_pixelMap[%d]: %d\n", index, (p_pixelMap)[index]);
    }
  } else {
    printf("No pixel mapping loaded.\n");
  }
}






/**
 * Check the newly loaded pixel map array. If any of the values are
 * outside the pre-defined range for that detector, then clear the array,
 * and return asynError.
 *
 * Modified on 1/23/19 to allow for a value of -1 to be able to reject
 * specific analysis pixel IDs using the mapping file logic (see the eventHandler).
 */
asynStatus ADtED::checkPixelMap()
{ 
  asynStatus status = asynSuccess;
  const char* functionName = "ADtED::checkPixelMap";

  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s\n", functionName);

  int detSizeValue = 0;
  getIntegerParam(ADtED2DSizeParam, &detSizeValue);

  if ((m_pixelMapSize > 0) && (p_pixelMap)) {
    for (epicsUInt32 index=0; index<m_pixelMapSize; ++index) {
      if ((p_pixelMap[index] > static_cast<epicsUInt32>(detSizeValue)) 
       && (p_pixelMap[index] != static_cast<epicsUInt32>(-1))) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
                  "%s. Pixel ID %d in mapping array was out of allowed range. Must be less than %d.\n", 
                  functionName, index, detSizeValue);
        memset(p_pixelMap, 0, m_pixelMapSize);
        m_pixelMapSize = 0;
        status = asynError;
      }
    }
  } else {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s No pixel mapping loaded.\n", functionName);
    status = asynError;
  }

  return status;
}

/**
 * Update the parameters (usually called from the event handler callbacks)
 * In the event handler function there is only one timer shared between channel 
 * callback threads. So any of them could reset the timer and be responsible for 
 * posting the param updates. This is why we post 
 * the updates for all the channels each time.
 */
void ADtED::updateEvents()
{
  epicsInt32 lastSeqCounter = 0;
  epicsInt32 numChan = 0;
  epicsUInt32 eventRate = 0;
  epicsUInt32 countRate = 0;
  epicsFloat64 seqRate = 0.0;
  epicsFloat64 acquireTime = 0.0;
  epicsFloat64 countTime = 0.0;
  string functionName(s_className + "::" + __func__);
  
  getIntegerParam(ADtEDNumChannelsParam, &numChan);
  numChan = std::max(1, std::min(numChan, static_cast<int32_t>(s_ADTED_MAX_CHANNELS)));

  // Channel params
  for (int chan=0; chan<numChan; ++chan) {
    getIntegerParam(chan, ADtEDSeqCounterParam, &lastSeqCounter);
    seqRate = (m_seqCounter[chan] - lastSeqCounter) / m_timeDiffSecs;
    setIntegerParam(chan, ADtEDSeqCounterParam, m_seqCounter[chan]);
    setDoubleParam(chan, ADtEDSeqRateParam, seqRate);
    setIntegerParam(chan, ADtEDSeqIDParam, m_seqID[chan]);
    callParamCallbacks(chan);
  }
  
  //Other params
  setIntegerParam(ADtEDPulseCounterParam, m_pulseCounter);
  eventRate = static_cast<epicsUInt32>(std::floor(m_eventsSinceLastUpdate/m_timeDiffSecs));
  countRate = static_cast<epicsUInt32>(std::floor(m_countsSinceLastUpdate/m_timeDiffSecs));
  setIntegerParam(ADtEDEventRateParam, eventRate);
  setIntegerParam(ADtEDCountRateParam, countRate);
  setInteger64Param(ADtEDEventTotalParam, m_totalEvents);
  setInteger64Param(ADtEDCountTotalParam, m_totalCounts);
  m_eventsSinceLastUpdate = 0;
  m_countsSinceLastUpdate = 0;

  setDoubleParam(ADtEDPChargeParam, m_pCharge);
  setDoubleParam(ADtEDPChargeIntParam, m_pChargeInt);
  
  acquireTime = m_nowTimeSecs - m_startTimeSecs;
  countTime = acquireTime - m_pauseTimeSecs;
  setDoubleParam(ADtEDAcquireTimerParam, acquireTime);
  setDoubleParam(ADtEDCountTimerParam, countTime);
  callParamCallbacks();
}


/**
 * Event handler callback for monitor. This reads the events (pixel ID and TOF) and 
 * performs the array integration. It also handles timestamp checks, proton charge 
 * integration, event totals and pausing integration. It periodically updates parameters
 * at a slower rate. 
 * 
 * If we are paused then some data is still read from the structure to ensure data integrity 
 * between calls to this function, such as checking the timestamp.
 *
 * This function is called by tEDMonitorRequester::monitorEvent. For multiple channels this
 * function may be called by multiple threads.
 * 
 * \param pv_struct A handle to the structure containing the data.
 * \param channelID The channel ID number.
 */
void ADtED::eventHandler(shared_ptr<epics::pvData::PVStructure> const &pv_struct, epicsUInt32 channelID)
{
  bool eventUpdate = false;
  bool newPulse = false;
  int eventDebug = 0;
  int paused = 0;
  int numMissingPackets = 0;
  int checkTimestamp = 0;
  epicsFloat64 updatePeriod = 0.0;
  epicsFloat64 checkTimeWin = 0.0;
  string functionName(s_className + "::" + __func__);

  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW,
	    "%s. channelID %d\n", functionName.c_str(), channelID);

  // Sanity check on channelID (0-based)
  if (channelID >= static_cast<epicsUInt32>(s_ADTED_MAX_CHANNELS)) { 
    if (eventUpdate) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
		"%s. invalid channelID %d.\n", functionName.c_str(), channelID);
    }
    return;
  }

  getIntegerParam(ADtEDPauseParam, &paused);
  getIntegerParam(ADtEDEventDebugParam, &eventDebug);
  
  // Determine the parameter update period
  lock();
  getDoubleParam(ADtEDEventUpdatePeriodParam, &updatePeriod);
  epicsTimeGetCurrent(&m_nowTime);
  m_nowTimeSecs = m_nowTime.secPastEpoch + (static_cast<epicsFloat64>(m_nowTime.nsec) / s_ADTED_NSEC_TO_SEC);
  if ((m_nowTimeSecs - m_lastUpdateSecs) < (updatePeriod / s_ADTED_MSEC_TO_SEC)) {
    eventUpdate = false;
  } else {
    eventUpdate = true;
    m_timeDiffSecs = m_nowTimeSecs - m_lastUpdateSecs;
    m_lastUpdateSecs = m_nowTimeSecs;
  }

  if (paused) {
    m_pauseTimeSecs += m_nowTimeSecs - m_lastTimeSecs;
  }
  m_lastTimeSecs = m_nowTimeSecs;

  // Compare timeStamp to last timeStamp to detect a new pulse.
  ++m_seqCounter[channelID];  
  try {
    if (!m_PVTimeStamp.attach(pv_struct->getSubField<epics::pvData::PVStructure>(ADTED_PV_TIMESTAMP))) {
      if (eventUpdate) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
		  "%s. failed to attach PVTimeStamp.\n", functionName.c_str());
      }
      unlock();
      return;
    }
    m_PVTimeStamp.get(m_TimeStamp[channelID]);
    
    // Optionally check timestamp window. We want to reject packets with a timestamp too far out (either in the past
    // or in the future). We do expect packets with some level of backwards timestamp due to packets being received out
    // of order from newer DSPs (eg, the previous frame, 16ms). 
    getIntegerParam(channelID, ADtEDCheckTimestampParam, &checkTimestamp);
    if ((checkTimestamp > 0) & (m_seqCounter[channelID] > 1)) {
      getDoubleParam(channelID, ADtEDCheckTimeWinParam, &checkTimeWin);
      if (checkTimeWin > 0) {
        // Get current wall clock time, and compare incoming timestamp to that.
        m_TimeStampLocal[channelID].getCurrent();
        double timeDiff =  epics::pvData::TimeStamp::diff(m_TimeStamp[channelID], m_TimeStampLocal[channelID]);
        if (fabs(timeDiff) > (checkTimeWin/s_ADTED_MSEC_TO_SEC)) {
          int badTimeStampState = 0;
          getIntegerParam(channelID, ADtEDBadTimeStampParam, &badTimeStampState);
          if (!badTimeStampState) {
            asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
		      "%s Initial bad timestamp detected on channel %d.\n", functionName.c_str(), channelID);
            asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
		      "%s    time difference = %f.\n", functionName.c_str(), timeDiff);
            asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
		      "%s    last good time (seconds since epoch) = %f.\n",
		      functionName.c_str(), m_TimeStampLast[channelID].toSeconds());
            asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
		      "%s Subsequent consecutive bad timestamps will only be printed at the PV update rate.\n", functionName.c_str());
          } else if (eventUpdate) {
            asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
		      "%s Bad timestamp detected on channel %d.\n", functionName.c_str(), channelID);
            asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
		      "%s    time difference = %f.\n", functionName.c_str(), timeDiff);
          }
          setIntegerParam(channelID, ADtEDBadTimeStampParam, 1);
          unlock();
          return;
        } else {
          setIntegerParam(channelID, ADtEDBadTimeStampParam, 0);
        }
      }
    } else {
      setIntegerParam(channelID, ADtEDBadTimeStampParam, 0);
    }
    // Only use channel ID 0 to integrate the proton charge (identified by the newPulse bool).
    if (channelID == 0) {
      if (m_TimeStamp[0] > m_TimeStampLast[0]) {
        newPulse = true;
        m_TimeStampLast[0].put(m_TimeStamp[0].getSecondsPastEpoch(), m_TimeStamp[0].getNanoseconds());
      }
    } else {
      m_TimeStampLast[channelID].put(m_TimeStamp[channelID].getSecondsPastEpoch(), m_TimeStamp[channelID].getNanoseconds());
    }

    m_seqID[channelID] = static_cast<epicsUInt32>(m_TimeStamp[channelID].getUserTag());
    // Detect missing packets
    if (static_cast<epicsInt32>(m_lastSeqID[channelID]) != -1) {
      if (m_seqID[channelID] != (m_lastSeqID[channelID]+1) % 0x7FFFFFFF) {
        setIntegerParam(channelID, ADtEDSeqIDMissingParam, m_lastSeqID[channelID]+1);
        getIntegerParam(channelID, ADtEDSeqIDNumMissingParam, &numMissingPackets);
        setIntegerParam(channelID, ADtEDSeqIDNumMissingParam, numMissingPackets+(m_seqID[channelID]-m_lastSeqID[channelID]-1));
        if (eventUpdate) {
          asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
		    "%s. missing seq ID numbers on channel %d.\n", functionName.c_str(), channelID);
        }
      }
    }
    m_lastSeqID[channelID] = m_seqID[channelID];
  } catch (std::exception &e)  {
    if (eventUpdate) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
                "%s. ERROR: failed to deal with time stamp objects. %s\n", 
                functionName.c_str(), e.what());
    }
    unlock();
    return;
  }
  unlock();
 
  // Get pCharge data
  epics::pvData::PVDoublePtr pChargePtr = pv_struct->getSubField<epics::pvData::PVDouble>(ADTED_PV_PCHARGE);
  if (!pChargePtr) {
    if (eventUpdate) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s. no valid pCharge found.\n", functionName.c_str());
    }
    return;
  }

  // Read the channel request type (see ADtED::setupChannelMonitor). If we are ignoring
  // pixel data then we just need to extract and integrate proton_charge. 
  int channelReqType = 0;
  getIntegerParam(channelID, ADtEDReqTypeParam, &channelReqType);
  
  epics::pvData::PVUIntArrayPtr pixelsPtr = pv_struct->getSubField<epics::pvData::PVUIntArray>(ADTED_PV_PIXELS);
  epics::pvData::PVUIntArrayPtr tofPtr = pv_struct->getSubField<epics::pvData::PVUIntArray>(ADTED_PV_TOF);

  lock();

  if (!paused) {
    
    epicsInt32 count = 0;
    epicsInt32 data_type = 0;
    getIntegerParam(ADtEDDataCountParam, &count);
    getIntegerParam(NDDataType, &data_type);
    
    if ((channelReqType == 0) && count) {
      
      epics::pvData::uint32 pixelsLength = pixelsPtr->getLength();
      epics::pvData::shared_vector<const epics::pvData::uint32> pixelsData = pixelsPtr->view();
      
      epics::pvData::uint32 tofLength = tofPtr->getLength();
      epics::pvData::shared_vector<const epics::pvData::uint32> tofData = tofPtr->view();
      
      if (pixelsLength != tofLength) {
	if (eventUpdate) {
	  asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s. pixelsLength != tofLength.\n", functionName.c_str());
	}
	return;
      }
   
      // Integrate events to calculate event rate.
      m_eventsSinceLastUpdate += pixelsLength;
      m_totalEvents += pixelsLength;

      if (data_type == NDUInt16) {
	integrateData(pixelsLength, pixelsData, tofData, m_DataInt16_1D, m_DataInt16_2D, m_DataInt16_TS);
      } else if (data_type == NDUInt32) {
	integrateData(pixelsLength, pixelsData, tofData, m_DataInt32_1D, m_DataInt32_2D, m_DataInt32_TS);
      }
      
      
    } // if (channelReqType == 0 && count)

    m_pCharge = pChargePtr->get();
    if (newPulse) {
      m_pChargeInt += m_pCharge;
      ++m_pulseCounter;
    }
    
  } // end of if (!paused)

  // Update parameters at slower rate.
  if (eventUpdate) {
    updateEvents();
  }
 
  unlock();
  
  if (eventDebug != 0) {
    cout << "channelID: " << channelID << endl;
    pv_struct->dumpValue(cout);
    cout << endl;
  }
  
}

template <typename T>
void ADtED::integrateData(epics::pvData::uint32 pixelsLength,
	      const epics::pvData::shared_vector<const epics::pvData::uint32> &pixelsData,
	      const epics::pvData::shared_vector<const epics::pvData::uint32> &tofData,
	      std::vector<T> &vec_1d, std::vector<T> &vec_2d, std::vector<T> &vec_ts)
{
  epicsInt32 pixelStart = 0;
  epicsInt32 pixelEnd = 0;
  epicsInt32 size_2d = 0;
  epicsInt32 ts_size = 0;
  epicsUInt32 tofInt = 0;
  epicsUInt32 ts_offset = 0;
  epicsUInt32 mappedPixelIndex = 0;
  epicsInt32 tofBins = 0;
  epicsInt32 alloc_1d = 0;
  epicsInt32 alloc_2d = 0;
  epicsInt32 alloc_ts = 0;
  epicsFloat64 tof = 0.0;
  epicsFloat64 tof_us = 0.0;
  epicsFloat64 offset_1d = 0.0;
  epicsFloat64 scale_1d = 0.0;
  epicsFloat64 ts_start = 0;
  epicsFloat64 ts_binsize = 0;
  epicsFloat64 timeRes = 0;
  string functionName(s_className + "::" + __func__);

  getIntegerParam(ADtEDPixelIDStartParam, &pixelStart);
  getIntegerParam(ADtEDPixelIDEndParam, &pixelEnd);
  getIntegerParam(ADtED2DSizeParam, &size_2d);
  getDoubleParam(ADtEDTSStartParam, &ts_start);
  getDoubleParam(ADtEDTSBinSizeParam, &ts_binsize);
  getIntegerParam(ADtEDTSSizeParam, &ts_size);
  getIntegerParam(ADtEDData1DAllocParam, &alloc_1d);
  getIntegerParam(ADtEDData2DAllocParam, &alloc_2d);
  getIntegerParam(ADtEDDataTSAllocParam, &alloc_ts);
  getDoubleParam(ADtED1DOffsetParam, &offset_1d);
  getDoubleParam(ADtED1DScaleParam, &scale_1d);
  
  getDoubleParam(ADtEDTimeResParam, &timeRes);
  ts_binsize = 1.0 / ts_binsize;

  // Sanity check arrays before adding data
  if (checkArrays(vec_1d, vec_2d, vec_ts) != asynSuccess) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s. invalid data arrays.\n", functionName.c_str());
    return;
  }
  
  // Main loop for reading events
  for (size_t i=0; i<pixelsLength; ++i) {
    
    // Determine if this pixel ID is in range.
    if ((pixelsData[i] >= static_cast<epicsUInt32>(pixelStart)) 
	&& (pixelsData[i] <= static_cast<epicsUInt32>(pixelEnd))) {
      
      // Offset pixel ID here so this detector pixel ID range starts at 0
      mappedPixelIndex = pixelsData[i] - pixelStart;
      // Perform pixel ID mapping if enabled. This will convert logical ID to display ID.
      if (m_pixelMappingEnabled) {
	if ((size_2d > 0) && (p_pixelMap)) {
	  mappedPixelIndex = p_pixelMap[mappedPixelIndex];
	}
      }
      
      // Ignore any pixel ID that was mapped out of range
      if (mappedPixelIndex >= 0) {
	
	++m_totalCounts;
	++m_countsSinceLastUpdate;
	
	// Get TOF and convert to microseconds
	tof = static_cast<epicsFloat64>(tofData[i]);
	tof_us = tof*timeRes;
	
	// 1D TOF data
	if (alloc_1d == 1) {
	  tofInt = static_cast<epicsUInt32>(std::floor((tof_us*scale_1d)+offset_1d));
	  if (tofInt < vec_1d.size()) {
	    vec_1d[tofInt]++;
	  }
	}
	
	if (mappedPixelIndex < static_cast<epicsUInt32>(size_2d)) {
	  
	  // 2D pixel data
	  if (alloc_2d == 1) {
	    vec_2d[mappedPixelIndex]++;
	  }
	  
	  // 2D pixel time-series data
	  if (alloc_ts == 1) {
	    ts_offset = static_cast<epicsUInt32>(std::floor((tof_us * ts_binsize) - ts_start));
	    if (ts_offset < static_cast<epicsUInt32>(ts_size)) {
	      vec_ts[(ts_offset*size_2d)+mappedPixelIndex]++;
	    }
	  }
	  
	}
	
      } // end of mappedPixelIndex >= 0
    } // end of pixel ID range check
  } // end of main event loop      
}

/**
 * Clear arrays. This will set the existing elements to zero.
 * 
 * \param clear1D true or false
 * \param clear2D true or false
 * \param clearTS true or false
 *
 * \return asynStatus
 */
asynStatus ADtED::clearArrays(bool clear1D, bool clear2D, bool clearTS)
{
  string functionName(s_className + "::" + __func__);

  try {
    if (clear1D) std::fill(m_DataInt16_1D.begin(), m_DataInt16_1D.end(), 0);
    if (clear2D) std::fill(m_DataInt16_2D.begin(), m_DataInt16_2D.end(), 0);
    if (clearTS) std::fill(m_DataInt16_TS.begin(), m_DataInt16_TS.end(), 0);
    if (clear1D) std::fill(m_DataInt32_1D.begin(), m_DataInt32_1D.end(), 0);
    if (clear2D) std::fill(m_DataInt32_2D.begin(), m_DataInt32_2D.end(), 0);
    if (clearTS) std::fill(m_DataInt32_TS.begin(), m_DataInt32_TS.end(), 0);
  } catch (std::exception &e) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
	      "%s: ERROR: exception caught zeroing arrays. %s\n", 
	      functionName.c_str(), e.what());
    return asynError;
  }
  return asynSuccess;
}

/**
 * Clear 1D array.
 *
 * \return asynStatus
 */
asynStatus ADtED::clear1DArray(void) {
  return clearArrays(true, false, false);
}

/**
 * Clear 2D array.
 *
 * \return asynStatus
 */
asynStatus ADtED::clear2DArray(void) {
  return clearArrays(false, true, false);
}

/**
 * Clear all array.
 *
 * \return asynStatus
 */
asynStatus ADtED::clearAllArrays(void) {
  return clearArrays(true, true, true);
}


/**
 * Clear parameters, arrays and data members on a acqusition start.
 */
asynStatus ADtED::clearData(void)
{
  bool status = true;
  string functionName(s_className + "::" + __func__);

  status = ((setIntegerParam(ADtEDPulseCounterParam, 0) == asynSuccess) && status);
  status = ((setDoubleParam(ADtEDPChargeParam, 0.0) == asynSuccess) && status);
  status = ((setDoubleParam(ADtEDPChargeIntParam, 0.0) == asynSuccess) && status);
  status = ((setDoubleParam(ADtEDAcquireTimerParam, 0.0) == asynSuccess) && status);

  m_pChargeInt = 0.0;
  m_pulseCounter = 0;
  m_eventsSinceLastUpdate = 0;
  m_countsSinceLastUpdate = 0;

  status = (clearAllArrays() == asynSuccess) && status;
  
  for (int chan=0; chan<s_ADTED_MAX_CHANNELS; ++chan) {
    status = ((setIntegerParam(chan, ADtEDSeqCounterParam, 0) == asynSuccess) && status);
    status = ((setDoubleParam(chan, ADtEDSeqRateParam, 0.0) == asynSuccess) && status);
    status = ((setIntegerParam(chan, ADtEDSeqIDParam, 0) == asynSuccess) && status);
    status = ((setIntegerParam(chan, ADtEDSeqIDMissingParam, 0) == asynSuccess) && status);
    status = ((setIntegerParam(chan, ADtEDSeqIDNumMissingParam, 0) == asynSuccess) && status);
    status = ((setIntegerParam(chan, ADtEDBadTimeStampParam, 0) == asynSuccess) && status);
    m_seqCounter[chan] = 0;
    m_seqID[chan] = 0;
    m_lastSeqID[chan] = -1;  
    m_TimeStamp[chan].put(0,0);
    m_TimeStampLast[chan].put(0,0);
    m_TimeStampLocal[chan].put(0,0);
    callParamCallbacks(chan);
  }

  m_totalEvents = 0.0;
  m_totalCounts = 0.0;
  setInteger64Param(ADtEDEventTotalParam, m_totalEvents);
  setInteger64Param(ADtEDCountTotalParam, m_totalCounts);
  callParamCallbacks();

  if (!status) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s: ERROR: failed to clear data.\n",
	      functionName.c_str());
    return asynError;
  }
  
  return asynSuccess;
}


/**
 * Event readout task.
 */
void ADtED::eventTask(void)
{
  epicsEventWaitStatus eventStatus;
  epicsFloat64 timeout = 0.001;
  bool acquire = 0;
  bool error = true;
  int numChannels = 0;
  char pvName[s_ADTED_MAX_CHANNELS][s_ADTED_MAX_STRING_SIZE] = {{0}};
  string functionName(s_className + "::" + __func__);
 
  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s started event thread.\n", functionName.c_str());

  setStringParam(ADStatusMessage, "Startup");

  while (1) {

    //Wait for a stop event, with a short timeout, to catch any that were done after last one.
    eventStatus = epicsEventWaitWithTimeout(m_stopEvent, timeout);          
    if (eventStatus == epicsEventWaitOK) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s got stop event before start event.\n", functionName.c_str());
    }

    lock();
    setIntegerParam(ADAcquire, 0);
    //    if (!error) {
    //setStringParam(ADStatusMessage, "Idle");
    //}
    callParamCallbacks();
    unlock();

    // Wait for a start event
    eventStatus = epicsEventWait(m_startEvent);          
    if (eventStatus == epicsEventWaitOK) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s got start event.\n", functionName.c_str());
      acquire = true;
      error = false;
      lock();

      // Get the number of required active PVAccess channels
      numChannels = 0;
      getIntegerParam(ADtEDNumChannelsParam, &numChannels);
      numChannels = std::max(1, std::min(numChannels, static_cast<int32_t>(s_ADTED_MAX_CHANNELS)));

      cout << "num channels: " << numChannels << endl;
      
      // Automatically allocate arrays
      if (allocArray() != asynSuccess) {
        setStringParam(ADStatusMessage, "allocArray Error");
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: ERROR: failed to allocate arrays.\n", functionName.c_str());
        acquire = false;
        error = true;
      } else {
        // Clear data from arrays at start of acquire every time
	clearAllArrays();

        // Get the start time
        epicsTimeGetCurrent(&m_startTime);
        m_startTimeSecs = m_startTime.secPastEpoch + (static_cast<epicsFloat64>(m_startTime.nsec) / s_ADTED_NSEC_TO_SEC);
	m_pauseTimeSecs = 0.0;

	// On a start need to set the m_lastUpdateSecs to the current time so that the next update
        // to the PVs is synchronous to the start.
        m_lastUpdateSecs = m_startTimeSecs;
      
        setIntegerParam(ADStatus, ADStatusAcquire);
        setStringParam(ADStatusMessage, "Acquiring Events");
        // Send a start frame event
        epicsEventSignal(this->m_startFrame);
        callParamCallbacks();

        // Read the channel PV names
        for (int chan=0; chan<numChannels; ++chan) {
          getStringParam(chan, ADtEDPVNameParam, sizeof(pvName[chan]), pvName[chan]);
        }

        //Connect channel here      
        if (!error) {
          try {
            for (int channel=0; channel<numChannels; ++channel) {
              if (pvName[channel][0] != '0' && pvName[channel][0] != 0) {
                if (setupChannelMonitor(pvName[channel], channel) != asynSuccess) {
                  throw std::runtime_error("Unknown error from setupChannelMonitor.");
                }
              } else {
		if (channel == 0) {
		  throw std::runtime_error("We need at least one PV name defined in channel 0.");
		}
	      }
            }
          } catch (std::exception &e)  {
            asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
                      "%s: ERROR: Problem creating monitor. Exception: %s\n", 
                      functionName.c_str(), e.what());
            setStringParam(ADStatusMessage, "Failed To Connect To PV.");
            setIntegerParam(ADStatus, ADStatusError);
            acquire = false;
            error = true;
          }
        }

	// Start the monitors
        if (!error) {
          for (int channel=0; channel<numChannels; ++channel) {
            if (p_Monitor[channel]) {
              p_Monitor[channel]->start();
            }
          }
        } else {
          epicsEventSignal(this->m_stopFrame);    
        }       
      }
    } // End of if (eventStatus == epicsEventWaitOK)
    
    //If we failed to connect or setup, notify error.
    if (error) {
      setIntegerParam(ADStatus, ADStatusError);    
      acquire = false;
    } 

    // Complete start callback
    callParamCallbacks();
    setIntegerParam(ADtEDStartParam, 0);
    callParamCallbacks();
    unlock();
    
    while ((acquire) && (!error)) {
      // Wait for a stop event, with a short timeout.
      eventStatus = epicsEventWaitWithTimeout(m_stopEvent, 0.1);      
      if (eventStatus == epicsEventWaitOK) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s. got stop event.\n", functionName.c_str());
        acquire = false;
      }

      if (!acquire) {
	// We are stopping
        lock();

	// Stop monitor here
	for (int channel=0; channel<numChannels; ++channel) {
	  if (p_Monitor[channel]) {
	    p_Monitor[channel]->stop();
	  }
	}

	setIntegerParam(ADStatus, ADStatusReadout);
	setStringParam(ADStatusMessage, "Generating Final Arrays");
        epicsEventSignal(this->m_stopFrame);

	// Zero the event rate params and channel packet rate
	setIntegerParam(ADtEDEventRateParam, 0);
	setIntegerParam(ADtEDCountRateParam, 0);
	m_eventsSinceLastUpdate = 0;
	m_countsSinceLastUpdate = 0;
	for (int chan=0; chan<=numChannels; chan++) {
	  setDoubleParam(chan, ADtEDSeqRateParam, 0.0);
	  callParamCallbacks(chan);
	}
	callParamCallbacks();
	unlock();
      } 
    }
  } // End of while(1)

  asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: ERROR: exiting main loop.\n", functionName.c_str());
}


//Global C utility functions to tie in with EPICS
static void ADtEDEventTaskC(void *drvPvt)
{
  ADtED *pPvt = (ADtED *)drvPvt;
  
  pPvt->eventTask();
}

/**
 * Set up a PVAccess channel and a associated monitor.
 * This function may throw an exception.
 *
 * The monitor request type can be modified via a parameter (ADtEDReqTypeParam).
 * 
 * @param pvName The PV name to use.
 * @param channel The PVAccess channel number, because we can support more than one channel monitor.
 * @return asynStatus If we complete normally, asynSuccess will be returned
 */
asynStatus ADtED::setupChannelMonitor(const char *pvName, int channel)
{
  bool connectStatus = false;
  int reqType = 0;
  string functionName(s_className + "::" + __func__);
  
  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW,
	    "%s. pvName: %s, channel: %d", functionName.c_str(), pvName, channel);
  
  getIntegerParam(channel, ADtEDReqTypeParam, &reqType);
  cout << functionName << ". pvName: " << pvName << "  channel: " << channel << "  req type: " << reqType << endl;

  if (channel >= s_ADTED_MAX_CHANNELS) {
    throw std::runtime_error("channel >= s_ADTED_MAX_CHANNELS.");
  }

  if ((!p_ChannelRequester) || (!p_MonitorRequester)) {
    throw std::runtime_error("No Channel or Monitor Requester.");
  }

  if (!p_ChannelProvider) {
    //NOTE: we do this to compile with V7
    #if EPICS_PVA_MAJOR_VERSION >= 6
      p_ChannelProvider = ChannelProviderRegistry::clients()->getProvider(ADTED_PV_PROVIDER);
    #else
      p_ChannelProvider = epics::pvAccess::getChannelProviderRegistry()->getProvider(ADTED_PV_PROVIDER);
    #endif
    if (!p_ChannelProvider) {
      throw std::runtime_error("No Channel Provider.");
    }
  }

  if (!p_Channel[channel]) {
    p_Channel[channel] = (shared_ptr<epics::pvAccess::Channel>)
      (p_ChannelProvider->createChannel(pvName, p_ChannelRequester, ADTED_PV_PRIORITY));
    connectStatus = p_ChannelRequester->waitUntilConnected(ADTED_PV_TIMEOUT);
  } else {
    std::string channelName(p_Channel[channel]->getChannelName());
    if (channelName != pvName) {
      p_Channel[channel]->destroy();
      p_Channel[channel] = (shared_ptr<epics::pvAccess::Channel>)
        (p_ChannelProvider->createChannel(pvName, p_ChannelRequester, ADTED_PV_PRIORITY));
      connectStatus = p_ChannelRequester->waitUntilConnected(ADTED_PV_TIMEOUT);
      m_newMonitor[channel] = true;
    }
    connectStatus = p_Channel[channel]->isConnected();
  }

  if (!connectStatus) {
    throw std::runtime_error("Timeout connecting to PV");
  }
  
  if ((!p_Monitor[channel]) || (m_newMonitor[channel])) {
    if (p_Monitor[channel]) {
      p_Monitor[channel]->destroy();
    }
    const char* request = NULL;
    if (reqType == 0) {
      request = ADTED_PV_REQUEST;
    } else {
      request = ADTED_PV_REQUEST_NODATA;
    }
    shared_ptr<epics::pvData::PVStructure> pvRequest = epics::pvData::CreateRequest::create()->createRequest(request);
    p_Monitor[channel] = p_Channel[channel]->createMonitor(p_MonitorRequester[channel], pvRequest);
    p_MonitorRequester[channel]->waitUntilConnected(ADTED_PV_TIMEOUT);
    m_newMonitor[channel] = false;
  }
  
  return asynSuccess;
}


/**
 * Frame readout task.
 */
void ADtED::frameTask(void)
{
  bool acquire = false;
  bool stopping = false;
  epicsInt32 arrayCounter = 0;
  epicsInt32 arrayCallbacks = 0;
  epicsInt32 count = 0;
  int data_type = 0;
  epicsFloat64 timeout = 0.001;
  epicsFloat64 updatePeriod = 0.0;
  epicsTimeStamp nowTime;
  epicsEventWaitStatus eventStatus;
  
  string functionName(s_className + "::" + __func__);  
  
  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s entry.\n", functionName.c_str());

  while (1) {

    //Wait for a stop event, with a short timeout, to catch any that were done during last read.
    eventStatus = epicsEventWaitWithTimeout(m_stopFrame, 0.01);          
    if (eventStatus == epicsEventWaitOK) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW,
		"%s stop frame event before start frame event.\n",
		functionName.c_str());
    }
    
    callParamCallbacks();

    
    
    eventStatus = epicsEventWait(m_startFrame);          
    if (eventStatus == epicsEventWaitOK) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s start frame event.\n", functionName.c_str());
      acquire = true;
      arrayCounter = 0;
      lock();
      setIntegerParam(NDArrayCounter, arrayCounter);
      callParamCallbacks();
      unlock();
    }

    while (acquire) {

      // Read the update period and adjust timeout if needed
      getDoubleParam(ADtEDFrameUpdatePeriodParam, &updatePeriod);
      timeout = updatePeriod / s_ADTED_MSEC_TO_SEC;
      
      // Wait for a stop event
      eventStatus = epicsEventWaitWithTimeout(m_stopFrame, timeout);
      if (eventStatus == epicsEventWaitOK) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s stop frame event.\n", functionName.c_str());
        acquire = false;
	stopping = true;
      }

      if (acquire || stopping) {
        getIntegerParam(NDArrayCallbacks, &arrayCallbacks);
        if (arrayCallbacks) {
	  ++arrayCounter;

	  epicsTimeGetCurrent(&nowTime);	  
	  getIntegerParam(ADtEDDataCountParam, &count);
	  getIntegerParam(NDDataType, &data_type);
	  
	  if (count) {
	     if (data_type == NDUInt16) {
	       generateNDArrays(NDUInt16, m_DataInt16_1D, m_DataInt16_2D, m_DataInt16_TS, arrayCounter, nowTime, stopping);
	     } else if (data_type == NDUInt32) {
	       generateNDArrays(NDUInt32, m_DataInt32_1D, m_DataInt32_2D, m_DataInt32_TS, arrayCounter, nowTime, stopping);
	     }
	  }
	    
	  lock();
	  setIntegerParam(NDArrayCounter, arrayCounter);          
	  setIntegerParam(ADtEDDataTSTriggerParam, 0);
	  callParamCallbacks();
	  unlock();
	  
	} // end of if (arrayCallbacks)
	stopping = false;
	
      } // end of if (acquire || stopping)
      
    } // end of while(acquire)

    // Complete stop callback
    lock();
    int adStatus = 0;
    getIntegerParam(ADStatus, &adStatus);
    if (adStatus != ADStatusError) { 
      epicsFloat64 stopDelay = 0;
      getDoubleParam(ADtEDStopDelayParam, &stopDelay);
      if (stopDelay > 0) {
	setStringParam(ADStatusMessage, "Stop Delay");
	callParamCallbacks();
	epicsThreadSleep(stopDelay/s_ADTED_MSEC_TO_SEC);
      }
      setStringParam(ADStatusMessage, "Idle");
      setIntegerParam(ADStatus, ADStatusIdle);
      callParamCallbacks();
    }
    setIntegerParam(ADtEDStopParam, 0);
    callParamCallbacks();
    unlock();
    
  } // end of while(1)

  asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: ERROR: exiting ADtEDFrameTask main loop.\n", functionName.c_str());
}

template <typename T>
void ADtED::generateNDArrays(NDDataType_t dataType, const std::vector<T> &vec_1d, const std::vector<T> &vec_2d,
			     const std::vector<T> &vec_ts, int arrayCounter, const epicsTimeStamp &nowTime, bool stopping)
{

  epicsInt32 alloc_1d = 0;
  epicsInt32 alloc_2d = 0;
  epicsInt32 alloc_ts = 0;
  epicsInt32 trigger_ts = 0;
  epicsInt32 select_t1 = 0;
  epicsInt32 size_x = 0;
  epicsInt32 size_y = 0;
  epicsInt32 size_2d = 0;
  
  getIntegerParam(ADtEDData1DAllocParam, &alloc_1d);
  getIntegerParam(ADtEDData2DAllocParam, &alloc_2d);
  getIntegerParam(ADtEDDataTSAllocParam, &alloc_ts);
  getIntegerParam(ADtEDDataTSTriggerParam, &trigger_ts);
  getIntegerParam(ADtEDDataT1SelectParam, &select_t1);
  getIntegerParam(ADSizeX, &size_x);
  getIntegerParam(ADSizeY, &size_y);
  getIntegerParam(ADtED2DSizeParam, &size_2d);

  // 1D TOF data (addr 0)
  if (alloc_1d) {
    generateNDArray(vec_1d.size(), 0, dataType, vec_1d, 0, arrayCounter, 0, nowTime);
  }
  // 2D image data (addr 1)
  if (alloc_2d) {
    generateNDArray(size_x, size_y, dataType, vec_2d, 0, arrayCounter, 1, nowTime);
  }
  // Time sliced 2D image data (addr 2)
  if (alloc_ts && (trigger_ts || stopping)) {
    // Loop over the time slices
    int size_ts = 0;
    getIntegerParam(ADtEDTSSizeParam, &size_ts);
    for (int ts=0; ts<size_ts; ++ts) {
      int offset = ts * size_2d;
      generateNDArray(size_x, size_y, dataType, vec_ts, offset, arrayCounter, 2, nowTime);
      //epicsThreadSleep(1); // TODO - this is to test slow output
    }
  }
  // Single time slice from the series of 2D image data (addr 3)
  if (alloc_ts) {
    int offset = size_2d * select_t1;
    generateNDArray(size_x, size_y, dataType, vec_ts, offset, arrayCounter, 3, nowTime); 
  }
  
}

/**
 * Generate an NDArray object using the input vector, datatype, size and time information.
 * This is a templated function to deal with vectors of different data types.
 * 
 * /param sizex The size of the array in the X dimension
 * /param sizey The size of the array in the Y dimension
 * /param dataType The data type of the NDArray (NDDataType_t)
 * /param arrayData A reference to the vector of type T containing the raw data
 * /param offset An offset to use into the arrayData
 * /param arrayCounter An index to use for the NDArray uniqueID
 * /param addr The Asyn address to use for the NDArray callback
 * /param nowTime A reference to the epicsTimeStamp (used to set the NDArray timestamp)
 */
template <typename T>
void ADtED::generateNDArray(int sizex, int sizey, NDDataType_t dataType, const std::vector<T> &arrayData,
			     int offset, int arrayCounter, int addr, const epicsTimeStamp &nowTime)
{
  NDArray *pNDArray = NULL;
  string functionName(s_className + "::" + __func__);  
  
  int ndims = 1;
  size_t dims[2] = {sizex, 0};
  int size = sizex;
  if (sizey > 0) {
    ndims = 2;
    dims[1] = sizey;
    size = sizex * sizey;
  }
  
  if ((pNDArray = this->pNDArrayPool->alloc(ndims, dims, dataType, 0, NULL)) == NULL) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s. ERROR: failed to create NDArray. dims[0]: %zu, dims[1]: %zu\n",
	      functionName.c_str(), dims[0], dims[1]);
  } else {
    pNDArray->uniqueId = arrayCounter;
    getAttributes(pNDArray->pAttributeList);
    lock();
    updateNDArrayTimestamp(pNDArray, nowTime);
    memcpy(pNDArray->pData, arrayData.data()+offset, size * sizeof(T));
    unlock();
    doCallbacksGenericPointer(pNDArray, NDArrayData, addr);
    pNDArray->release();
  }	 
}

/**
 * Set the NDArray timestamp information using the input epicsTimeStamp.
 *
 * /param pNDArray A pointer to the NDArray object
 * /param nowTime A reference to the epicsTimeStamp
 */			    
void ADtED::updateNDArrayTimestamp(NDArray *pNDArray, const epicsTimeStamp &nowTime)
{ 
  pNDArray->timeStamp = nowTime.secPastEpoch + (static_cast<epicsFloat64>(nowTime.nsec) / s_ADTED_NSEC_TO_SEC);
  pNDArray->pAttributeList->add("TIMESTAMP", "Host Timestamp", NDAttrFloat64, &(pNDArray->timeStamp));
  updateTimeStamp(&pNDArray->epicsTS);
  setDoubleParam(NDTimeStamp, pNDArray->timeStamp);
}


/**
 * Global C utility functions to tie in with EPICS
 */
static void ADtEDFrameTaskC(void *drvPvt)
{
  ADtED *pPvt = (ADtED *)drvPvt;
  
  pPvt->frameTask();
}





/*************************************************************************************/
/** The following functions have C linkage, and can be called directly or from iocsh */

extern "C" {

/**
 * Config function for IOC shell. It instantiates an instance of the driver.
 * \param portName The Asyn port name to use
 * \param maxSizeX The max size of the 2D array in the X direction
 * \param maxSizeY The max size of the 2D array in the Y direction
 * \param maxSize1D The max size of the 1D TOF array
 * \param maxSizeTS The max number of 2D time slice bins
 * \param maxBuffers Used by asynPortDriver (set to -1 for unlimited)
 * \param maxMemory Used by asynPortDriver (set to -1 for unlimited)
 */
  asynStatus ADtEDConfig(const char *portName, int maxSizeX, int maxSizeY, int maxSize1D, int maxSizeTS,
			 int maxBuffers, size_t maxMemory)
  {
    asynStatus status = asynSuccess;
    
    /*Instantiate class.*/
    try {
      new ADtED(portName, maxSizeX, maxSizeY, maxSize1D, maxSizeTS, maxBuffers, maxMemory);
    } catch (...) {
      cout << "Unknown exception caught when trying to construct ADtED." << endl;
      status = asynError;
    }
    
    return(status);
  }

/**
 * Config function for IOC shell. It instantiates a PVAccess client factory for this IOC.
 */
  asynStatus ADtEDCreateFactory()
  { 
    /*Instantiate factory.*/
    return ADtED::createFactory();
  }


   
  /* Code for iocsh registration */
  
  /* ADtEDConfig */
  static const iocshArg ADtEDConfigArg0 = {"Port name", iocshArgString};
  static const iocshArg ADtEDConfigArg1 = {"Max Size X", iocshArgInt};
  static const iocshArg ADtEDConfigArg2 = {"Max Size Y", iocshArgInt};
  static const iocshArg ADtEDConfigArg3 = {"Max Size 1D Bins", iocshArgInt};
  static const iocshArg ADtEDConfigArg4 = {"Max Size TS Bins", iocshArgInt};
  static const iocshArg ADtEDConfigArg5 = {"Max Buffers", iocshArgInt};
  static const iocshArg ADtEDConfigArg6 = {"Max Memory", iocshArgInt};
  static const iocshArg * const ADtEDConfigArgs[] =  {&ADtEDConfigArg0,
						      &ADtEDConfigArg1,
						      &ADtEDConfigArg2,
						      &ADtEDConfigArg3,
						      &ADtEDConfigArg4,
						      &ADtEDConfigArg5,
						      &ADtEDConfigArg6,
						      
  };
  
  static const iocshFuncDef configADtED = {"ADtEDConfig", 7, ADtEDConfigArgs};
  static void configADtEDCallFunc(const iocshArgBuf *args)
  {
    ADtEDConfig(args[0].sval, args[1].ival, args[2].ival, args[3].ival, args[4].ival, args[5].ival, args[6].ival);
  }

  static const iocshFuncDef configADtEDCreateFactory = {"ADtEDCreateFactory", 0, NULL};
  static void configADtEDCreateFactoryCallFunc(const iocshArgBuf *args)
  {
    ADtEDCreateFactory();
  }

  
  static void ADtEDRegister(void)
  {
    iocshRegister(&configADtED, configADtEDCallFunc);
    iocshRegister(&configADtEDCreateFactory, configADtEDCreateFactoryCallFunc);
  }
  
  epicsExportRegistrar(ADtEDRegister);

} // extern "C"


/****************************************************************************************/
