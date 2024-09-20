
/**
 * @brief areaDetector driver that is a V4 neutron data client for tED.
 *
 * @author Matt Pearson
 * @date Sept 2014
 */

#include <iostream>
#include <string>
#include <stdexcept>
#include "dirent.h"
#include <sys/types.h>
#include <syscall.h> 
#include <stdexcept>
#include <algorithm>

//Epics headers
#include <epicsTime.h>
#include <epicsThread.h>
#include <epicsExport.h>
#include <epicsString.h>
#include <iocsh.h>
#include <drvSup.h>
#include <registryFunction.h>

//ADtED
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
using std::hex;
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
 * \param maxSizeTOF The max size of the 1D TOF array
 * \param maxSizeTS The max number of 2D time slice bins
 * \param maxBuffers Used by asynPortDriver (set to -1 for unlimited)
 * \param maxMemory Used by asynPortDriver (set to -1 for unlimited)
 */
ADtED::ADtED(const char *portName, int maxSizeX, int maxSizeY, int maxSizeTOF, int maxSizeTS,
	     int maxBuffers, size_t maxMemory)
  : ADDriver(portName,
             s_ADTED_MAX_ADDR, /* maxAddr (each data array uses different asyn address for NDArray callbacks)*/ 
             0,
             maxBuffers,
             maxMemory,
             asynInt32Mask | asynInt32ArrayMask | asynFloat64Mask | asynFloat32ArrayMask | asynFloat64ArrayMask | asynDrvUserMask | asynOctetMask | asynGenericPointerMask, /* Interface mask */
             asynInt32Mask | asynInt32ArrayMask | asynFloat64Mask | asynFloat32ArrayMask | asynFloat64ArrayMask | asynOctetMask | asynGenericPointerMask,  /* Interrupt mask */
             ASYN_CANBLOCK | ASYN_MULTIDEVICE, /* asynFlags.*/
             1, /* Autoconnect */
             0, /* default priority */
             0), /* Default stack size*/
    m_maxSizeX(maxSizeX),
    m_maxSizeY(maxSizeY),
    m_maxSizeTOF(maxSizeTOF),
    m_maxSizeTS(maxSizeTS)
{
  int status = asynSuccess;
  const char *functionName = "ADtED::ADtED";

  //Create the epicsEvent for signaling the threads.
  //This will cause it to do a poll immediately, rather than wait for the poll time period.
  m_startEvent = epicsEventMustCreate(epicsEventEmpty);
  if (!m_startEvent) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s epicsEventCreate failure for start event.\n", functionName);
    return;
  }
  m_stopEvent = epicsEventMustCreate(epicsEventEmpty);
  if (!m_stopEvent) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s epicsEventCreate failure for stop event.\n", functionName);
    return;
  }
  m_startFrame = epicsEventMustCreate(epicsEventEmpty);
  if (!m_startFrame) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s epicsEventCreate failure for start frame.\n", functionName);
    return;
  }
  m_stopFrame = epicsEventMustCreate(epicsEventEmpty);
  if (!m_stopFrame) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s epicsEventCreate failure for stop frame.\n", functionName);
    return;
  }

  //Add the params to the paramLib 
  //createParam adds the parameters to all param lists automatically (using maxAddr).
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
  createParam(ADtEDEventTotalParamString,          asynParamFloat64,    &ADtEDEventTotalParam);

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
  createParam(ADtEDNumDetParamString,             asynParamInt32,    &ADtEDNumDetParam);
  createParam(ADtEDPixelNumStartParamString,   asynParamInt32,    &ADtEDPixelNumStartParam);
  createParam(ADtEDPixelNumEndParamString,     asynParamInt32,    &ADtEDPixelNumEndParam);
  createParam(ADtED2DSizeXParamString,    asynParamInt32,    &ADtED2DSizeXParam);
  createParam(ADtED2DSizeYParamString,    asynParamInt32,    &ADtED2DSizeYParam);
  createParam(ADtED2DSizeParamString,    asynParamInt32,    &ADtED2DSizeParam);
  createParam(ADtEDTSStartParamString,      asynParamInt32,    &ADtEDTSStartParam);
  createParam(ADtEDTSSizeParamString,      asynParamInt32,    &ADtEDTSSizeParam);
  createParam(ADtEDTSNumParamString,      asynParamInt32,    &ADtEDTSNumParam);
  createParam(ADtEDTOFNumBinsParamString,      asynParamInt32,    &ADtEDTOFNumBinsParam);
  
  createParam(ADtEDPixelOffsetParamString,       asynParamInt32,  &ADtEDPixelOffsetParam);
 
  createParam(ADtEDTOFTransOffsetParamString,  asynParamFloat64,  &ADtEDTOFTransOffsetParam);
  createParam(ADtEDTOFTransScaleParamString,   asynParamFloat64,  &ADtEDTOFTransScaleParam);

  createParam(ADtEDCheckTimestampParamString,     asynParamInt32,    &ADtEDCheckTimestampParam);
  createParam(ADtEDCheckTimeWinParamString,       asynParamFloat64,  &ADtEDCheckTimeWinParam);

 
  //
  createParam(ADtEDPixelMapFileParamString,    asynParamOctet,    &ADtEDPixelMapFileParam);
  createParam(ADtEDPixelMapPrintParamString,   asynParamInt32,    &ADtEDPixelMapPrintParam);
  createParam(ADtEDPixelMapEnableParamString,  asynParamInt32,    &ADtEDPixelMapEnableParam);
  //  createParam(ADtEDPixelSizeXParamString,      asynParamInt32,    &ADtEDPixelSizeXParam);
  //  createParam(ADtEDPixelROIEnableParamString,  asynParamInt32,    &ADtEDPixelROIEnableParam);
  createParam(ADtEDTOFMaxParamString,          asynParamInt32,    &ADtEDTOFMaxParam);
  createParam(ADtEDAllocSpaceParamString,         asynParamInt32,    &ADtEDAllocSpaceParam);
  createParam(ADtEDAllocSpaceStatusParamString,   asynParamInt32,    &ADtEDAllocSpaceStatusParam);

  createParam(ADtEDData1DAllocParamString,           asynParamInt32,  &ADtEDData1DAllocParam);
  createParam(ADtEDData2DAllocParamString,           asynParamInt32,  &ADtEDData2DAllocParam);
  createParam(ADtEDDataNDAllocParamString,           asynParamInt32,  &ADtEDDataNDAllocParam);
  createParam(ADtEDData1DCountParamString,           asynParamInt32,  &ADtEDData1DCountParam);
  createParam(ADtEDData2DCountParamString,           asynParamInt32,  &ADtEDData2DCountParam);
  createParam(ADtEDDataNDCountParamString,           asynParamInt32,  &ADtEDDataNDCountParam);
  createParam(ADtEDDataN1CountParamString,           asynParamInt32,  &ADtEDDataN1CountParam);
  createParam(ADtEDDataNDTriggerParamString,         asynParamInt32,  &ADtEDDataNDTriggerParam);
  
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
  m_lastTimeSecs = 0.0;
  
  m_dataAlloc = true;
  m_dataMaxSize = 0;
  m_bufferMaxSize = 0;
  /*  for (int chan=0; chan<s_ADTED_MAX_CHANNELS; ++chan) {
    m_TimeStamp[chan].put(0,0);
    m_TimeStampLast[chan].put(0,0);
    m_TimeStampLocal[chan].put(0,0);
  }

  for (int i=0; i<=s_ADTED_MAX_DETS; ++i) {
    p_PixelMap[i] = NULL;
    m_PixelMapSize[i] = 0;
    
    m_detStartValues[i] = 0;
    m_detEndValues[i] = 0;
    m_detSizeValues[i] = 0;
    m_NDArrayStartValues[i] = 0;
    m_NDArrayTOFStartValues[i] = 0;
    m_detTOFROIStartValues[i] = 0;
    m_detTOFROISizeValues[i] = 0;
    m_detTOFROIEnabled[i] = 0;
    m_detPixelMappingEnabled[i] = 0;
    for (epicsUInt32 axis=0; axis<s_ADTED_TRANS_AXES; ++axis) {
      m_detTransType[axis][i] = 0;
      m_detTransOffset[axis][i] = 0;
      m_detTransScale[axis][i] = 0;
    }
    m_detPixelROIStartX[i] = 0;
    m_detPixelROISizeX[i] = 0;
    m_detPixelROIStartY[i] = 0;
    m_detPixelROISizeY[i] = 0;
    m_detPixelSizeX[i] = 0;
    m_detPixelROIEnable[i] = 0;

    m_detTotalEvents[i] = 0.0;

    m_detTofMax[i] = 0;
    
    m_detEnabled[i] = 1;
    m_pixelOffset[i] = 0;
    m_plotType[i] = 0;
    m_plotDebug[i] = 0;
    }*/
  
  //Create the thread that reads the data 
  status = (epicsThreadCreate("ADtEDEventTask",
                            epicsThreadPriorityHigh,
                            epicsThreadGetStackSize(epicsThreadStackMedium),
                            (EPICSTHREADFUNC)ADtEDEventTaskC,
                            this) == NULL);
  if (status) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s epicsThreadCreate failure for ADtEDEventTask.\n", functionName);
    return;
  }

   //Create the thread that copies the frames for areaDetector plugins 
  status = (epicsThreadCreate("ADtEDFrameTask",
                            epicsThreadPriorityMedium,
                            epicsThreadGetStackSize(epicsThreadStackMedium),
                            (EPICSTHREADFUNC)ADtEDFrameTaskC,
                            this) == NULL);
  if (status) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s epicsThreadCreate failure for ADtEDFrameTask.\n", functionName);
    return;
  }

  std::string channelStr("ADtED Channel");
  std::string monitorStr("ADtED Monitor");
  p_ChannelRequester = (shared_ptr<tEDChannelRequester>)(new tEDChannelRequester(channelStr)); 
  if (!p_ChannelRequester) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s ERROR: Failed to create tEDChannelRequester.\n", functionName);
    return;
  }
  //Create a different monitor requestor for each PVAccess channel that we want to connect to. This is
  //so we can distinguish which channel caused a monitor, which is necessary in the eventHandler function.
  for (int channel=0; channel<s_ADTED_MAX_CHANNELS; ++channel) {
    p_MonitorRequester[channel] = (shared_ptr<tEDMonitorRequester>)(new tEDMonitorRequester(monitorStr, this, channel));  
    if (!p_MonitorRequester[channel]) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s ERROR: Failed to create tEDMonitorRequester. channel: %d\n", functionName, channel);
      return;
    }
  }

  bool paramStatus = true;
  //Initialise any paramLib parameters that need passing up to device support
  paramStatus = ((setIntegerParam(ADtEDResetParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDStartParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDStopParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDPauseParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDEventDebugParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDPulseCounterParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDEventRateParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDPChargeParam, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDPChargeIntParam, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDNumDetParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDNumChannelsParam, 0) == asynSuccess) && paramStatus);

  //Channel params (0-based)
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
  
  paramStatus = ((setIntegerParam(ADtEDPixelNumStartParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDPixelNumEndParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtED2DSizeXParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtED2DSizeYParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtED2DSizeParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDTSStartParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDTSSizeParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDTSNumParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDTOFNumBinsParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDTOFTransOffsetParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDTOFTransScaleParam, 1) == asynSuccess) && paramStatus);
  
  paramStatus = ((setStringParam(ADtEDPixelMapFileParam, " ") == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDPixelMapEnableParam, 0) == asynSuccess) && paramStatus);

  paramStatus = ((setIntegerParam(ADtEDData1DAllocParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDData2DAllocParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDDataNDAllocParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDData1DCountParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDData2DCountParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDDataNDCountParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDDataN1CountParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDDataNDTriggerParam, 0) == asynSuccess) && paramStatus);
  
  paramStatus = ((setIntegerParam(ADtEDAllocSpaceParam, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDAllocSpaceStatusParam, static_cast<epicsUInt32>(e_alloc_status::ok)) == asynSuccess) && paramStatus);
  paramStatus = ((setStringParam (ADManufacturer, "SNS") == asynSuccess) && paramStatus);
  paramStatus = ((setStringParam (ADModel, "tED areaDetector") == asynSuccess) && paramStatus);

  callParamCallbacks();

  if (!paramStatus) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s Unable To Set Driver Parameters In Constructor.\n", functionName);
  }

  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s End Of Constructor.\n", functionName);

}

/**
 * Destructor. Should never get here.
 */
ADtED::~ADtED() 
{
  asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "ADtED::~ADtED Called.\n");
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
    //On a reset need to set the m_lastTimeSecs to the current time so that the next update
    //to the PVs is synchronous to the reset.
    epicsTimeGetCurrent(&currentTime);
    currentTimeSecs = currentTime.secPastEpoch + (currentTime.nsec / 1.e9);
    m_lastTimeSecs = currentTimeSecs;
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
        epicsEventSignal(this->m_startEvent);
      } else {
        //If we have tried to Start while still acquiring, or some other state, we need
        //to clear the busy record anyway. Print an error so we know about it.
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
                  "%s: tried to Start from an invalid state (ADStatus=%d).\n", functionName.c_str(), adStatus);
        //Note: this does not work. I need to clear the busy from outside this function.
        setIntegerParam(ADtEDStartParam, 0);
        callParamCallbacks();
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
        //If we have tried to Stop while not acquiring, or some other state, we need
        //to clear the busy record anyway. Print an error so we know about it.
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
                  "%s: Tried to Stop from an invalid state (ADStatus=%d).\n", functionName.c_str(), adStatus);
        //Note: this does not work. I need to clear the busy from outside this function.
        setIntegerParam(ADtEDStopParam, 0);
        callParamCallbacks();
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
  } else if (function == ADtEDPixelNumStartParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      m_dataAlloc = true;
    } else {
      return asynError;
    }
  } else if (function == ADtEDPixelNumEndParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      m_dataAlloc = true;
    } else {
      return asynError;
    }
  } else if (function == ADtED2DSizeXParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      m_dataAlloc = true;
      value = std::max(1, std::min(value, static_cast<int32_t>(m_maxSizeX)));
      int sizeY = 0;
      getIntegerParam(ADtED2DSizeYParam, &sizeY);
      calculate2DSize(value, sizeY);
    } else {
      return asynError;
    }
  } else if (function == ADtED2DSizeYParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      m_dataAlloc = true;
      value = std::max(1, std::min(value, static_cast<int32_t>(m_maxSizeY)));
      int sizeX = 0;
      getIntegerParam(ADtED2DSizeXParam, &sizeX);
      calculate2DSize(sizeX, value);
    } else {
      return asynError;
    }
  } else if (function == ADtEDTOFMaxParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      m_dataAlloc = true;
      value = std::max(1, std::min(value, static_cast<int32_t>(m_maxSizeTOF)));
    } else {
      return asynError;
    }
  } else if (function == ADtEDTSNumParam) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      m_dataAlloc = true;
      value = std::max(1, std::min(value, static_cast<int32_t>(m_maxSizeTS)));
    } else {
      return asynError;
    }
  } else if (function == ADtEDPixelOffsetParam) {
    if (rejectDuringAcquire(function, adStatus) != asynSuccess) {
      return asynError;
    }
  } else if (function == ADtEDAllocSpaceParam) {
    if (rejectDuringAcquire(function, adStatus) != asynSuccess) {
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
    if (rejectDuringAcquire(function, adStatus) != asynSuccess) {
      value = std::max(1, std::min(value, static_cast<int32_t>(s_ADTED_MAX_CHANNELS)));
    } else {
      return asynError;
    }
  } else if (function == ADtEDPixelMapPrintParam) {
    //printPixelMap(addr);
  } else if (function == ADtEDTOFArrayResetParam) {
    //Clear the TOF Array for this detector
    //resetTOFArray(addr);
  } else if (function == ADtED2DArrayResetParam) {
    //Clear the 2D Array for this detector
    //reset2DArray(addr);
  } else if (function == ADtEDCheckTimestampParam) {
    if (value == 0) {
      setIntegerParam(addr, ADtEDBadTimeStampParam, 0);
    }
  } else if (function == ADtEDDataNDTriggerParam) {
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
  int size = sizeY * sizeY;
  setIntegerParam(ADtED2DSizeParam, size);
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

  //Add parameter handling logic here if needed
  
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
    
    if (p_PixelMap) {
      free(p_PixelMap);
      p_PixelMap = NULL;
      m_PixelMapSize = 0;
    }
    
    try {
      ADtEDFile file = ADtEDFile(value);
      if (file.getSize() != 0) {
        m_PixelMapSize = file.getSize();
        if (p_PixelMap == NULL) {
          p_PixelMap = static_cast<epicsUInt32 *>(calloc(m_PixelMapSize, sizeof(epicsUInt32)));
        }
        file.readDataIntoIntArray(&p_PixelMap);
        
	if ((status = checkPixelMap()) == asynError) {
	  free(p_PixelMap);
	  p_PixelMap = NULL;
	}
        
      }
    } catch (std::exception &e) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
                "%s error parsing pixel mapping file. addr: %d. %s\n", functionName.c_str(), addr, e.what());
      free(p_PixelMap);
      p_PixelMap = NULL;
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
 * m_DataInt1D - Array for 1D TOF spectrum (single 1D array)
 * m_DataInt2D - Array for fully integrated 2D image (single 1D array large enough to hold the 2D image)
 * m_DataIntND - Array for N 2D images according to the time-slice scheme (single 1D array large enough 
 *               to hold the entire series of 2D images)
 */
asynStatus ADtED::allocArray(void) 
{
  asynStatus status = asynSuccess;
  string functionName(s_className + "::" + __func__);
  
  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s", functionName.c_str());
 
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
  int alloc_nd = 0;
  getIntegerParam(ADtEDTOFNumBinsParam, &size_1d);
  getIntegerParam(ADtED2DSizeParam, &size_2d);
  getIntegerParam(ADtEDTSNumParam, &size_ts);
  getIntegerParam(ADtEDData1DAllocParam, &alloc_1d);
  getIntegerParam(ADtEDData2DAllocParam, &alloc_2d);
  getIntegerParam(ADtEDDataNDAllocParam, &alloc_nd);
  
  // enforce limits
  size_1d = std::max(1, std::min(size_1d, static_cast<int32_t>(m_maxSizeTOF)));
  size_2d = std::max(1, std::min(size_2d, static_cast<int32_t>(m_maxSizeX*m_maxSizeY)));
  size_ts = std::max(1, std::min(size_ts, static_cast<int32_t>(m_maxSizeTS)));

  if (alloc_1d) size_1d = 0;
  if (alloc_2d) size_2d = 0;
  if (alloc_nd) size_ts = 0;
  
  printf("%s: size_1d: %d, size_2d: %d, size_ts: %d\n", functionName.c_str(), size_1d, size_2d, size_ts);
  
  printf("%s: Allocating data memory...\n", functionName.c_str());
  try {
  m_DataInt1D.resize(size_1d, 0);
  m_DataInt1D.shrink_to_fit();
  printf("%s: m_DataInt1D.size(): %ld\n", functionName.c_str(), m_DataInt1D.size());
  m_DataInt2D.resize(size_2d, 0);
  m_DataInt2D.shrink_to_fit();
  printf("%s: m_DataInt2D.size(): %ld\n", functionName.c_str(), m_DataInt2D.size());
  m_DataIntND.resize(size_2d*size_ts, 0);
  m_DataIntND.shrink_to_fit();
  printf("%s: m_DataIntND.size(): %ld\n", functionName.c_str(), m_DataIntND.size());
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

/**
 * Check the data arrays are non-zero sizes
 */
asynStatus ADtED::checkArrays(void)
{
  asynStatus status = asynSuccess;
  string functionName(s_className + "::" + __func__);
  
  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s", functionName.c_str());
  
  if (m_DataInt1D.empty()) {
    status = asynError;
  }
  if (m_DataInt2D.empty()) {
    status = asynError;
  }
  if (m_DataIntND.empty()) {
    status = asynError;
  }

  return status;
}

/**
 * For debug purposes, print pixel map array to stdout.
 */
void ADtED::printPixelMap()
{ 
  printf("ADtED::printPixelMap.\n");
  if ((m_PixelMapSize > 0) && (p_PixelMap)) {
    printf("m_PixelMapSize: %d\n", m_PixelMapSize);
    for (epicsUInt32 index=0; index<m_PixelMapSize; ++index) {
      printf("p_PixelMap[%d]: %d\n", index, (p_PixelMap)[index]);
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

  if ((m_PixelMapSize > 0) && (p_PixelMap)) {
    for (epicsUInt32 index=0; index<m_PixelMapSize; ++index) {
      if ((p_PixelMap[index] > static_cast<epicsUInt32>(detSizeValue)) 
       && (p_PixelMap[index] != static_cast<epicsUInt32>(-1))) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
                  "%s. Pixel ID %d in mapping array was out of allowed range. Must be less than %d.\n", 
                  functionName, index, detSizeValue);
        memset(p_PixelMap, 0, m_PixelMapSize);
        m_PixelMapSize = 0;
        status = asynError;
      }
    }
  } else {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s No pixel mapping loaded.\n", functionName);
    status = asynError;
  }

  return status;
}

void ADtED::updateEvents(){
  epicsUInt32 eventRate = 0;
  int seqRate = 0;
  //int numChanOrDet = 0;
  //double timeDiffSecs = 0.0;
  double acquireTime = 0.0;
  //timeDiffSecs = m_nowTimeSecs - m_lastTimeSecs;
  epicsInt32 lastSeqCounter;
  int numChan = 0;
  getIntegerParam(ADtEDNumChannelsParam, &numChan);
  if (numChan > s_ADTED_MAX_CHANNELS) {
    numChan = s_ADTED_MAX_CHANNELS;
  }

  //int numDet = 0;
  //getIntegerParam(ADtEDNumDetParam, &numDet);
  //if (numDet > s_ADTED_MAX_DETS) {
  //  numDet = s_ADTED_MAX_DETS;
  // }

 //Channel params
      for (int chan=0; chan<numChan; ++chan) {
        getIntegerParam(chan, ADtEDSeqCounterParam, &lastSeqCounter);
        seqRate = (m_seqCounter[chan] - lastSeqCounter) / timeDiffSecs;
	setIntegerParam(chan, ADtEDSeqCounterParam, m_seqCounter[chan]);
        setDoubleParam(chan, ADtEDSeqRateParam, seqRate);
	setIntegerParam(chan, ADtEDSeqIDParam, m_seqID[chan]);
      }
      //Other params
      setIntegerParam(ADtEDPulseCounterParam, m_pulseCounter);
      eventRate = static_cast<epicsUInt32>(floor(m_eventsSinceLastUpdate/timeDiffSecs));
      setIntegerParam(ADtEDEventRateParam, eventRate);
      setDoubleParam(ADtEDEventTotalParam, (double) m_totalEvents);
      m_eventsSinceLastUpdate = 0;
      
     
      setDoubleParam(ADtEDPChargeParam, m_pCharge);
      setDoubleParam(ADtEDPChargeIntParam, m_pChargeInt);
      acquireTime = m_nowTimeSecs - m_startTimeSecs;
      setDoubleParam(ADtEDAcquireTimerParam, acquireTime);
      //Callbacks for channel and det related parameters (so start at 0 rather than 1)
      //numChanOrDet = std::max(numChan, numDet);
      //for (int det=0; det<=numChanOrDet; det++) {
      //  callParamCallbacks(det);
      //}
      callParamCallbacks();
}


/**
 * Event handler callback for monitor
 */
void ADtED::eventHandler(shared_ptr<epics::pvData::PVStructure> const &pv_struct, epicsUInt32 channelID)
{
  int eventDebug = 0;
  bool eventUpdate = false;
  bool newPulse = false;
  epicsFloat64 updatePeriod = 0.0;
  int numMissingPackets = 0;
  // epicsUInt32 eventRate = 0;
  //  int numChanOrDet = 0;
  // double acquireTime = 0.0;
  int checkTimestamp = 0;
  double checkTimeWin = 0.0;
  //int lastSeqCounter = 0;
  //int seqRate = 0;
  const char* functionName = "ADtED::eventHandler";

  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s Event Handler. Channel ID %d\n", functionName, channelID);

  /* If we are paused, still do timestamp and seq number checks, 
     otherwise we will see missing packets.*/
  int paused = 0;
  getIntegerParam(ADtEDPauseParam, &paused);

  /* Get the time and decide if we update the PVs.*/
  lock();
  getDoubleParam(ADtEDEventUpdatePeriodParam, &updatePeriod);

  epicsTimeGetCurrent(&m_nowTime);
  m_nowTimeSecs = m_nowTime.secPastEpoch + (m_nowTime.nsec / 1.e9);
  if ((m_nowTimeSecs - m_lastTimeSecs) < (updatePeriod / 1000.0)) {
    eventUpdate = false;
  } else {
    eventUpdate = true;
    timeDiffSecs = m_nowTimeSecs - m_lastTimeSecs;
    m_lastTimeSecs = m_nowTimeSecs;
  }
  unlock();

  //Sanity check on channelID
  if (channelID >= static_cast<epicsUInt32>(s_ADTED_MAX_CHANNELS)) { //0 based
    if (eventUpdate) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s Invalid channel ID %d.\n", functionName, channelID);
    }
    return;
  }

  int numChan = 0;
  getIntegerParam(ADtEDNumChannelsParam, &numChan);
  if (numChan > s_ADTED_MAX_CHANNELS) {
    numChan = s_ADTED_MAX_CHANNELS;
  }
  getIntegerParam(ADtEDEventDebugParam, &eventDebug);
/*  for (int det=1; det<=numDet; det++) {
    getIntegerParam(det, ADtEDPixelNumStartParam, &m_detStartValues[det]);
    getIntegerParam(det, ADtEDPixelNumEndParam, &m_detEndValues[det]);
    getIntegerParam(det, ADtEDPixelNumSizeParam, &m_detSizeValues[det]);
    getIntegerParam(det, ADtEDNDArrayStartParam, &m_NDArrayStartValues[det]);
    getIntegerParam(det, ADtEDNDArrayTOFStartParam, &m_NDArrayTOFStartValues[det]);
    //These two params are used to filter events based on a TOF ROI
    getIntegerParam(det, ADtEDTOFROIStartParam, &m_detTOFROIStartValues[det]);
    getIntegerParam(det, ADtEDTOFROISizeParam, &m_detTOFROISizeValues[det]);
    getIntegerParam(det, ADtEDTOFROIEnableParam, &m_detTOFROIEnabled[det]);
    //Pixel ID mapping
    getIntegerParam(det, ADtEDPixelMapEnableParam, &m_detPixelMappingEnabled[det]);
    //TOF Transformation
    getIntegerParam(det, ADtEDTOFTransTypeParam, &m_detTransType[s_ADTED_TRANS_AXIS0][det]);
    getDoubleParam(det, ADtEDTOFTransOffsetParam, &m_detTransOffset[s_ADTED_TRANS_AXIS0][det]);
    getDoubleParam(det, ADtEDTOFTransScaleParam, &m_detTransScale[s_ADTED_TRANS_AXIS0][det]);
    //Read type of 2-D plot
    getIntegerParam(det, ADtED2DTypeParam, &m_plotType[det]);
    getIntegerParam(det, ADtED2DDebugParam, &m_plotDebug[det]);
    //2-D Param1 Transformation
    getIntegerParam(det, ADtED2DP1TransTypeParam, &m_detTransType[s_ADTED_TRANS_AXIS1][det]);
    getDoubleParam(det, ADtED2DP1TransOffsetParam, &m_detTransOffset[s_ADTED_TRANS_AXIS1][det]);
    getDoubleParam(det, ADtED2DP1TransScaleParam, &m_detTransScale[s_ADTED_TRANS_AXIS1][det]);
    //2-D Param2 Transformation
    getIntegerParam(det, ADtED2DP2TransTypeParam, &m_detTransType[s_ADTED_TRANS_AXIS2][det]);
    getDoubleParam(det, ADtED2DP2TransOffsetParam, &m_detTransOffset[s_ADTED_TRANS_AXIS2][det]);
    getDoubleParam(det, ADtED2DP2TransScaleParam, &m_detTransScale[s_ADTED_TRANS_AXIS2][det]);
    //Pixel ID XY filter
    getIntegerParam(det, ADtEDPixelROIStartXParam, &m_detPixelROIStartX[det]);
    getIntegerParam(det, ADtEDPixelROIStartYParam, &m_detPixelROIStartY[det]);
    getIntegerParam(det, ADtEDPixelROISizeXParam, &m_detPixelROISizeX[det]);
    getIntegerParam(det, ADtEDPixelROISizeYParam, &m_detPixelROISizeY[det]);
    getIntegerParam(det, ADtEDPixelSizeXParam, &m_detPixelSizeX[det]);
    getIntegerParam(det, ADtEDPixelROIEnableParam, &m_detPixelROIEnable[det]);
    //Read the detector enabled state
    m_detEnabled[det] = 1;
    getIntegerParam(det, ADtEDEnabledParam, &m_detEnabled[det]);
    //Pixel offset (This is for cherry picking part of a mapping file. Not used for most systems.)
    getIntegerParam(det, ADtEDPixelOffsetParam, &m_pixelOffset[det]);

    if (m_detPixelROISizeX[det] <= 0) {
      if (eventUpdate) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s Invalid Pixel ROI Size X.\n", functionName);
      }
      return;
    } 
    }*/

  //Compare timeStamp to last timeStamp to detect a new pulse.
  lock();
  ++m_seqCounter[channelID];  
  try {
    if (!m_PVTimeStamp.attach(pv_struct->getSubField<epics::pvData::PVStructure>(ADTED_PV_TIMESTAMP))) {
      if (eventUpdate) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s Failed to attach PVTimeStamp.\n", functionName);
      }
      unlock();
      return;
    }
    m_PVTimeStamp.get(m_TimeStamp[channelID]);
    
    //Optionally check timestamp window. We want to reject packets with a timestamp too far out (either in the past
    //or in the future). We do expect packets with some level of backwards timestamp due to packets being received out
    //of order from newer DSPs (eg, the previous frame, 16ms). 
    getIntegerParam(channelID, ADtEDCheckTimestampParam, &checkTimestamp);
    if ((checkTimestamp > 0) & (m_seqCounter[channelID] > 1)) {
      getDoubleParam(channelID, ADtEDCheckTimeWinParam, &checkTimeWin);
      if (checkTimeWin > 0) {
        //Get current wall clock time, and compare incoming timestamp to that.
        m_TimeStampLocal[channelID].getCurrent();
        double timeDiff =  epics::pvData::TimeStamp::diff(m_TimeStamp[channelID], m_TimeStampLocal[channelID]);
        if (fabs(timeDiff) > (checkTimeWin/1000.0)) {
          int badTimeStampState = 0;
          getIntegerParam(channelID, ADtEDBadTimeStampParam, &badTimeStampState);
          if (!badTimeStampState) {
            asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s Initial bad timestamp detected on channel %d.\n", functionName, channelID);
            asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s    time difference = %f.\n", functionName, timeDiff);
            asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s    last good time (seconds since epoch) = %f.\n", 
                                                             functionName, m_TimeStampLast[channelID].toSeconds());
            asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s Subsequent consecutive bad timestamps will only be printed at the PV update rate.\n", functionName);
          } else if (eventUpdate) {
            asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s Bad timestamp detected on channel %d.\n", functionName, channelID);
            asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s    time difference = %f.\n", functionName, timeDiff);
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

    //Only use channel ID 0 to integrate the proton charge
    if (channelID == 0) {
      if (m_TimeStamp[0] > m_TimeStampLast[0]) {
        newPulse = true;
        m_TimeStampLast[0].put(m_TimeStamp[0].getSecondsPastEpoch(), m_TimeStamp[0].getNanoseconds());
      }
    } else {
      m_TimeStampLast[channelID].put(m_TimeStamp[channelID].getSecondsPastEpoch(), m_TimeStamp[channelID].getNanoseconds());
    }

    m_seqID[channelID] = static_cast<epicsUInt32>(m_TimeStamp[channelID].getUserTag());
    //Detect missing packets
    if (static_cast<epicsInt32>(m_lastSeqID[channelID]) != -1) {
      if (m_seqID[channelID] != (m_lastSeqID[channelID]+1) % 0x7FFFFFFF) {
        setIntegerParam(channelID, ADtEDSeqIDMissingParam, m_lastSeqID[channelID]+1);
        getIntegerParam(channelID, ADtEDSeqIDNumMissingParam, &numMissingPackets);
        setIntegerParam(channelID, ADtEDSeqIDNumMissingParam, numMissingPackets+(m_seqID[channelID]-m_lastSeqID[channelID]-1));
        if (eventUpdate) {
          asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: Missing seq ID numbers on channel %d.\n", functionName, channelID);
        }
      }
    }
    m_lastSeqID[channelID] = m_seqID[channelID];
  } catch (std::exception &e)  {
    if (eventUpdate) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
                "%s: Failed to deal with time stamp objects. Exception: %s\n", 
                functionName, e.what());
    }
    unlock();
    return;
  }
  unlock();

  // Get pCharge data
  epics::pvData::PVDoublePtr pChargePtr = pv_struct->getSubField<epics::pvData::PVDouble>(ADTED_PV_PCHARGE);
  if (!pChargePtr) {
    if (eventUpdate) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s No valid pCharge found.\n", functionName);
    }
    return;
  }

  // Sanity check arrays before adding data
  if (checkArrays() != asynSuccess) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s Invalid data arrays.\n", functionName);
    return;
  }

  //Update 1/11/19 - read the channel request type (see ADtED::setupChannelMonitor). If we are ignoring
  //                 pixel data then we just need to extract and integrate proton_charge. 
  int channelReqType = 0;
  getIntegerParam(channelID, ADtEDReqTypeParam, &channelReqType);
  
  epics::pvData::PVUIntArrayPtr pixelsPtr = pv_struct->getSubField<epics::pvData::PVUIntArray>(ADTED_PV_PIXELS);
  epics::pvData::PVUIntArrayPtr tofPtr = pv_struct->getSubField<epics::pvData::PVUIntArray>(ADTED_PV_TOF);


  lock();

  if (!paused) {
    /*
    if (channelReqType == 0) {
      
      epics::pvData::uint32 pixelsLength = pixelsPtr->getLength();
      epics::pvData::shared_vector<const epics::pvData::uint32> pixelsData = pixelsPtr->view();
      
      epics::pvData::uint32 tofLength = tofPtr->getLength();
      epics::pvData::shared_vector<const epics::pvData::uint32> tofData = tofPtr->view();
      
      if (pixelsLength != tofLength) {
	if (eventUpdate) {
	  asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s pixelsLength != tofLength.\n", functionName);
	}
	return;
      }
   
      //Count events to calculate event rate.
      m_eventsSinceLastUpdate += pixelsLength;
      m_totalEvents += pixelsLength;
      
      if (m_detEnabled[det] != 0 && starting_state) {
       
        //Dtermine if this pixel ID is in this DET range.
        if ((pixelsData[i] >= static_cast<epicsUInt32>(m_detStartValues[det])) 
            && (pixelsData[i] <= static_cast<epicsUInt32>(m_detEndValues[det]))) {
          //Offset pixel ID here so this detector pixel ID range starts at 0
          //Update 8/28/18 - also optionally add a manual offset. This allows us to cherrypick from a subset of
          //                 a larger mapping file. For most systems the pixel offset should be 0.
          mappedPixelIndex = pixelsData[i] - m_detStartValues[det] + m_pixelOffset[det];
          epicsFloat64 tof = static_cast<epicsFloat64>(tofData[i]);
          //If enabled, do TOF tranformation (to d-space for example).
          if (m_detTransType[s_ADTED_TRANS_AXIS0][det] != 0) {
            tof = p_Transform[s_ADTED_TRANS_AXIS0][det]->calculate(m_detTransType[s_ADTED_TRANS_AXIS0][det], mappedPixelIndex, tofData[i]);
          }
          //Apply scale and offset. This is used to either:
          //  1) rebin the calculated quantity into the available 1-D array.
          //  2) apply a correction to the TOF spectrum (distance correction).
          //  3) move a whole frame around (into the first frame for example).
          tof = (tof * m_detTransScale[s_ADTED_TRANS_AXIS0][det]) + m_detTransOffset[s_ADTED_TRANS_AXIS0][det];
          
          //If enabled, calculate the parameters for 2-D param1/param2 plot
          //Need to do this before converting mappedPixelIndex to display pixel ID
          if (static_cast<epicsUInt32>(m_plotType[det]) == s_ADTED_2D_PLOT_PARAM1PARAM2) {
            //int ce = p_Transform[s_ADTED_TRANS_AXIS1][det]->checkInput(2, mappedPixelIndex, tofData[i]);
            if(ce[det] == -1) ce[det] = p_Transform[s_ADTED_TRANS_AXIS1][det]->checkInput(2, mappedPixelIndex, tofData[i]);
            //int ce = 1;
            if (m_detTransType[s_ADTED_TRANS_AXIS1][det] != 0) {
              int m_int1;
              param1 = ce[det]; param2 = ce[det];
              //param1 = ce; param2 = ce;
              if (ce[det]!=ADTED_TRANSFORM_ERROR){
                qx = transform_px[det][mappedPixelIndex];
                qy = transform_py[det][mappedPixelIndex];
                qz = transform_pz[det][mappedPixelIndex];
                param1 = calc_instrument_pole_x_parameterized(mappedPixelIndex, tofData[i], 0, qx, qy, qz, transform_m_intParam[det], omega_cos[det], omega_sin[det], phi_cos[det], phi_sin[det], &param2, &m_int1);
              }
              //Apply scale and offset to param1.
              if (param1 != ADTED_TRANSFORM_ERROR) {
                param1Raw = param1;
                param1 = (param1 * m_detTransScale[s_ADTED_TRANS_AXIS1][det]) + m_detTransOffset[s_ADTED_TRANS_AXIS1][det];
              }
            }
            if (m_detTransType[s_ADTED_TRANS_AXIS2][det] != 0) {
              //Apply scale and offset to param2.
              if (param2 != ADTED_TRANSFORM_ERROR) {
                param2Raw = param2;
                param2 = (param2 * m_detTransScale[s_ADTED_TRANS_AXIS2][det]) + m_detTransOffset[s_ADTED_TRANS_AXIS2][det];
              }
            }
          }
          //Do pixel ID mapping if enabled. This will convert logical ID to display ID.
          if (m_detPixelMappingEnabled[det]) {
            if ((m_PixelMapSize[det] > 0) && (p_PixelMap[det])) {
              mappedPixelIndex = (p_PixelMap[det])[pixelsData[i] - m_detStartValues[det]];
            }
          }

          //Check for rejected pixels (ie. that have been mapped to <0). This is a way of removing
          //sections of pixels, for example if we want to remove a specific bank that's contained
          //in a pixel ID range.
          if (mappedPixelIndex != -1) { 

          if (static_cast<epicsUInt32>(m_plotType[det]) == s_ADTED_2D_PLOT_PARAM1PARAM2) {
            //Printout ADTED_DEBUG lines if enabled
            //Format should be: ADTED_DEBUGpixelID,displayID,tof,param1,param2,param1Scaled,param2Scaled
            if (m_plotDebug[det] != 0) {
              printf("ADTED_DEBUG%d,%d,%d,%f,%f,%f,%f\n", pixelsData[i], mappedPixelIndex, tofData[i], param1Raw, param2Raw, param1, param2);
            }
          }

	        tofInt = static_cast<epicsUInt32>(floor(tof));

          //Integrate Pixel ID Data, optionally filtering on TOF (or calculated 1-D parameter) ROI filter.
          //NOTE: the 1-D TOF values used for this have already been frame corrected or transformed into 
          //d-space (or another parameter), and possibly re-binned into a smaller array, but this is fine 
          //because the ROI values will take that into account via database logic.
          //Choose which 2-D plot to produce.
          if (static_cast<epicsUInt32>(m_plotType[det]) == s_ADTED_2D_PLOT_XY) { //Standard X/Y plot
            //Optionally filter on TOF
            int h_index = m_NDArrayStartValues[det]+mappedPixelIndex;
            if (m_detTOFROIEnabled[det]) {
              if ((tof >= static_cast<epicsFloat64>(m_detTOFROIStartValues[det])) 
                  && (tof < static_cast<epicsFloat64>(m_detTOFROIStartValues[det] + m_detTOFROISizeValues[det]))) {
                p_Data[h_index]++;
              }
            } else {
                p_Data[h_index]++;
            }
          } else { 
            //TODO: We can remove the TOFNumBins use and use 2DP1NumBins in its place (since they should be the same).
            //getIntegerParam(det, ADtEDTOFNumBinsParam, &tofBins);
            //tofBins = 1;
            tofBins = tofBins_arr[det];
            //tofBins = std::max(tofBins, 1);
            tofBins = std::min(static_cast<epicsUInt32>(tofBins), m_detTofMax[det]);
            if ((tof <= m_detTofMax[det]) && (tof >= 0)) {
              if (static_cast<epicsUInt32>(m_plotType[det]) == s_ADTED_2D_PLOT_XTOF) {
                // X/TOF plot
                x_pos = mappedPixelIndex % m_detPixelSizeX[det]; 
                xyIndex = (x_pos * tofBins) + (int)(floor(tof / (m_detTofMax[det] / tofBins))); 
              } else if (static_cast<epicsUInt32>(m_plotType[det]) == s_ADTED_2D_PLOT_YTOF) {
                // Y/TOF plot
                y_pos = (int)(floor(mappedPixelIndex / m_detPixelSizeX[det]));
                xyIndex = (y_pos * tofBins) + (int)(floor(tof / (m_detTofMax[det] / tofBins)));
              } else if (static_cast<epicsUInt32>(m_plotType[det]) == s_ADTED_2D_PLOT_PIXELIDTOF) {
                // PixelID/TOF plot
                xyIndex = (mappedPixelIndex * tofBins) + (int)(floor(tof / (m_detTofMax[det] / tofBins)));
              } else if (static_cast<epicsUInt32>(m_plotType[det]) == s_ADTED_2D_PLOT_PARAM1PARAM2) {
                // Param1/Param2 plot. Param1 is X axis, and Param2 is Y axis.
                // These two parameters have already had their scale and offset applied to fit into 
                // the available number of bins. So here we just find the nearest bin.
                // In theory we could even do the X/TOF and Y/TOF type plots this way too, if the 
                // transform library supported 'calculating' the X or Y position. However, leave it like this
                // for now since it would require re-arranging a lot of this code.
                if ((param1 != ADTED_TRANSFORM_ERROR) && (param2 != ADTED_TRANSFORM_ERROR)) { 
                  if ((param1 >= 0) && (param1 < param1Bins) && (param2 >= 0) && (param2 < param2Bins)) {
                    xyIndex = (int)(floor(param1)) + ((int)(floor(param2)) * param1Bins);
                    if (xyIndex >= (param1Bins*param2Bins)) {
                      xyIndex = -1; //Reject this one as out of range
                    }
                  } else {
                    xyIndex = -1; //Reject this one as out of range
                  }
                } else {
                  xyIndex = -1; //Reject this one as invalid
                }
              }

              if ((xyIndex >= 0) && (xyIndex < (m_detSizeValues[det] - 1))) {
                //Optionally filter on TOF
                int h_index = m_NDArrayStartValues[det] + xyIndex;
                if (m_detTOFROIEnabled[det]) {
                  if ((tof >= static_cast<epicsFloat64>(m_detTOFROIStartValues[det])) 
                      && (tof < static_cast<epicsFloat64>(m_detTOFROIStartValues[det] + m_detTOFROISizeValues[det]))) {
                    p_Data[h_index]++;
                  }
                } else {
                    p_Data[h_index]++;
                }
              }
            }
          }
          //Integrate TOF/D-Space, optionally filtering on Pixel ID X/Y ROI
          if ((tof <= m_detTofMax[det]) && (tof >= 0)) {
            int h_index = m_NDArrayTOFStartValues[det]+tofInt;
            if (m_detPixelROIEnable[det]) {
              //If pixel mapping is not enabled, this is meaningless, so just integrate as normal.
              if (!m_detPixelMappingEnabled[det]) { 
                p_Data[h_index]++;
              } else {
                //Only integrate TOF if we are inside pixel ID XY ROI.
                //ROI is assumed to start from 0,0 (not from whatever is the pixel ID range). 
                //So we need to offset, but this has already been done by the pixel mapping above.
		if (m_detPixelSizeX[det] > 0) {
		  if (((mappedPixelIndex % m_detPixelSizeX[det]) >= m_detPixelROIStartX[det]) && 
		      ((mappedPixelIndex % m_detPixelSizeX[det]) < (m_detPixelROIStartX[det] + m_detPixelROISizeX[det]))) {
		    if ((mappedPixelIndex >= (m_detPixelROIStartY[det] * m_detPixelSizeX[det])) &&
			((mappedPixelIndex < ((m_detPixelROIStartY[det] + m_detPixelROISizeY[det]) * m_detPixelSizeX[det])))) {
		                  p_Data[h_index]++;
		    }
		  }
		}
              }
            } else {
              p_Data[h_index]++;
            }
          }
          //Count events to calculate event rate
          det_events_update++;

          //Count total events
          total_det_events++;

          } // end of if (mappedPixelIndex != -1)
          
        
        }

        } // end of if (m_detEnabled[det] != 0)

      } // end of pixel loop
      m_detEventsSinceLastUpdate[det] += det_events_update;
      m_detTotalEvents[det] += total_det_events;

    } // end of detector loop
  
    } // if (channelReqType == 0)
    */
    m_pCharge = pChargePtr->get();
    if (newPulse) {
      m_pChargeInt += m_pCharge;
      ++m_pulseCounter;
    }

    } // end of if (!paused)
    else{
        //printf("stop count condition... %d\n", stop_counting);
    }

    //Update params at slower rate.
    //There is only one timer shared between channel threads. So any of them could reset
    //the timer and be responsible for posting the param updates. This is why we post 
    //the updates for all the channels and detectors each time.
    if (eventUpdate) {
      updateEvents();
    }

    //printf("stop mode %d, time %f, threshold %f\n", stop_mode, acquireTime, threshold);
    

    unlock();

  if (eventDebug != 0) {
    cout << "channelID: " << channelID << endl;
    pv_struct->dumpValue(cout);
    cout << endl;
  }
  
}

/**
 * Clear arrays.
 */
asynStatus ADtED::clearArrays(void)
{
  string functionName(s_className + "::" + __func__);

  try {
    std::fill(m_DataInt1D.begin(), m_DataInt1D.end(), 0);
    std::fill(m_DataInt2D.begin(), m_DataInt2D.end(), 0);
    std::fill(m_DataIntND.begin(), m_DataIntND.end(), 0);
  } catch (std::exception &e) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
	      "%s: ERROR: exception caught zeroing arrays. %s\n", 
	      functionName.c_str(), e.what());
    return asynError;
  }
  return asynSuccess;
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

  status = (clearArrays() == asynSuccess) && status;
  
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
  setDoubleParam(ADtEDEventTotalParam, m_totalEvents);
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
  epicsFloat64 stopDelay = 0;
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
    if (!error) {
      setStringParam(ADStatusMessage, "Idle");
    }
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

      // Automatically allocate arrays
      if (allocArray() != asynSuccess) {
        setStringParam(ADStatusMessage, "allocArray Error");
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: ERROR: failed to allocate arrays.\n", functionName.c_str());
        acquire = false;
        error = true;
      } else {
        // Clear data from arrays at start of acquire every time
	clearArrays();

        // Get the start time
        epicsTimeGetCurrent(&m_startTime);
        m_startTimeSecs = m_startTime.secPastEpoch + (m_startTime.nsec / 1.e9);

	// On a start need to set the m_lastTimeSecs to the current time so that the next update
        // to the PVs is synchronous to the start.
        m_lastTimeSecs = m_startTimeSecs;
      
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
    
    while (acquire) {
      // Wait for a stop event, with a short timeout.
      eventStatus = epicsEventWaitWithTimeout(m_stopEvent, 0.1);      
      if (eventStatus == epicsEventWaitOK) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s. got stop event.\n", functionName.c_str());
        acquire = false;
      }

      if (!acquire) {
        lock();
        setIntegerParam(ADStatus, ADStatusIdle);
        epicsEventSignal(this->m_stopFrame);
      } 
    }

    // Stop monitor here
    for (int channel=0; channel<numChannels; ++channel) {
      if (p_Monitor[channel]) {
        p_Monitor[channel]->stop();
      }
    }


    //for (int det=0; det<=numDet; det++) {
    //  setIntegerParam(det, ADtEDEventsSinceLastUpdate, m_detEventsSinceLastUpdate[det]);
    //  setIntegerParam(det, ADtEDTotalEvents, m_detTotalEvents[det]);
    //}

    // Zero the event rate params and channel packet rate
    int numDet = 0;
    getIntegerParam(ADtEDNumDetParam, &numDet);
    setIntegerParam(ADtEDEventRateParam, 0);
    m_eventsSinceLastUpdate = 0;
    for (int chan=0; chan<=numChannels; chan++) {
      setDoubleParam(chan, ADtEDSeqRateParam, 0.0);
      callParamCallbacks(chan);
    }

    // Complete stop callback
    callParamCallbacks();
    getDoubleParam(ADtEDStopDelayParam, &stopDelay);
    if (stopDelay > 0) {
      setStringParam(ADStatusMessage, "Stop Delay");
      epicsThreadSleep(stopDelay/1000.0);
    }
    setIntegerParam(ADtEDStopParam, 0);
    callParamCallbacks();
    unlock();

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
 * Updated function on 1/11/19 to be able to monitor only the timeStamp and proton_charge fields via
 * a new monitor request string. The default is as before, but can be changed via a parameter (ADtEDReqTypeParam).
 * 
 * @param pvName The PV name to use.
 * @param channel The PVAccess channel number, because we can support more than one channel monitor.
 * @return asynStatus If we complete normally, asynSuccess will be returned
 */
asynStatus ADtED::setupChannelMonitor(const char *pvName, int channel)
{
  bool connectStatus = false;
  int reqType = 0;
  const char* functionName = "ADtED::setupChannelMonitor";
  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s. PV Name: %s, Channel: %d", functionName, pvName, channel);
  
  getIntegerParam(channel, ADtEDReqTypeParam, &reqType);
  cout << "PV Name: " << pvName << "  Channel: " << channel << "  Req Type: " << reqType << endl;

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
  epicsEventWaitStatus eventStatus;
  epicsFloat64 timeout = 0.001;
  bool acquire = false;
  int arrayCounter = 0;
  int arrayCallbacks = 0;
  int count = 0;
  int trigger = 0;
  epicsFloat64 updatePeriod = 0.0;
  epicsTimeStamp nowTime;
  NDArray *pNDArray = NULL;
  int detArrayReset = 0;
  int addr = 0;
  int ndims = 0;
  size_t dims[2] = {0};
  int sizeX = 0;
  int sizeY = 0;
  int size_2d = 0;
  int offset_ts = 0;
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
      //setIntegerParam(ADtEDFrameStatus, ADStatusAcquire);
      //setStringParam(ADtEDFrameStatusMessage, "Acquiring Frames");
      callParamCallbacks();
      unlock();
    }

    while (acquire) {

      //Get the update period.
      getDoubleParam(ADtEDFrameUpdatePeriodParam, &updatePeriod);
      timeout = updatePeriod / 1000.0;
      
      //Wait for a stop event
      eventStatus = epicsEventWaitWithTimeout(m_stopFrame, timeout);
      if (eventStatus == epicsEventWaitOK) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s stop frame event.\n", functionName.c_str());
        acquire = false;
      }

      if (acquire) {
        getIntegerParam(NDArrayCallbacks, &arrayCallbacks);
        if (arrayCallbacks) {
          ++arrayCounter;

	  epicsTimeGetCurrent(&nowTime);

          this->getAttributes(pNDArray->pAttributeList);
	  
	  //1D TOF data (addr 0)
	  getIntegerParam(ADtEDData1DCountParam, &count);
	  if (count) {
	    addr = 0;
	    ndims = 1;
	    dims[0] = m_DataInt1D.size();
	    dims[1] = 0;
	    if ((pNDArray = this->pNDArrayPool->alloc(ndims, dims, NDUInt32, 0, NULL)) == NULL) {
	      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: ERROR: pNDArrayPool->alloc failed.\n", functionName.c_str());
	    } else {

	      pNDArray->uniqueId = arrayCounter;
	      pNDArray->timeStamp = nowTime.secPastEpoch + nowTime.nsec / 1.e9;
	      pNDArray->pAttributeList->add("TIMESTAMP", "Host Timestamp", NDAttrFloat64, &(pNDArray->timeStamp));
	      updateTimeStamp(&pNDArray->epicsTS);
	      setDoubleParam(NDTimeStamp, pNDArray->timeStamp);
	      
	      lock();
	      memcpy(pNDArray->pData, m_DataInt1D.data(), m_DataInt1D.size() * sizeof(epicsUInt32));
	      unlock();
	      asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s calling NDArray callback\n", functionName.c_str());
	      doCallbacksGenericPointer(pNDArray, NDArrayData, 0);
	      pNDArray->release();
	    }
	  }
	  //2D image data (addr 1)
	  getIntegerParam(ADtEDData2DCountParam, &count);
	  if (count) {
	    addr = 1;
	    ndims = 2;
	    getIntegerParam(ADtED2DSizeXParam, &sizeX);
	    getIntegerParam(ADtED2DSizeYParam, &sizeY);
	    dims[0] = sizeX;
	    dims[1] = sizeY;
	    if ((pNDArray = this->pNDArrayPool->alloc(ndims, dims, NDUInt32, 0, NULL)) == NULL) {
	      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: ERROR: pNDArrayPool->alloc failed.\n", functionName.c_str());
	    } else {

	      pNDArray->uniqueId = arrayCounter;
	      pNDArray->timeStamp = nowTime.secPastEpoch + nowTime.nsec / 1.e9;
	      pNDArray->pAttributeList->add("TIMESTAMP", "Host Timestamp", NDAttrFloat64, &(pNDArray->timeStamp));
	      updateTimeStamp(&pNDArray->epicsTS);
	      setDoubleParam(NDTimeStamp, pNDArray->timeStamp);
	      
	      lock();
	      memcpy(pNDArray->pData, m_DataInt2D.data(), m_DataInt2D.size() * sizeof(epicsUInt32));
	      unlock();
	      asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW,
			"%s calling NDArray callback addr %d\n",
			functionName.c_str(), addr);
	      doCallbacksGenericPointer(pNDArray, NDArrayData, addr);
	      pNDArray->release();
	    }
	    
	    lock();
	    setIntegerParam(NDArrayCounter, arrayCounter);          
	    callParamCallbacks();
	    unlock();
	  }
	  //Time slices image data (addr 2)
	  getIntegerParam(ADtEDDataNDCountParam, &count);
	  getIntegerParam(ADtEDDataNDTriggerParam, &trigger);
	  if (count) {
	    addr = 2;
	    ndims = 2;
	    getIntegerParam(ADtED2DSizeXParam, &sizeX);
	    getIntegerParam(ADtED2DSizeYParam, &sizeY);
	    getIntegerParam(ADtED2DSizeParam, &size_2d);
	    dims[0] = sizeX;
	    dims[1] = sizeY;
	    
	    // Loop over the time slices
	    int size_ts = 0;
	    getIntegerParam(ADtEDTSNumParam, &size_ts);
	    for (int ts=0; ts<size_ts; ++ts) {
	      offset_ts = ts * size_2d;
	      if ((pNDArray = this->pNDArrayPool->alloc(ndims, dims, NDUInt32, 0, NULL)) == NULL) {
		asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: ERROR: pNDArrayPool->alloc failed.\n", functionName.c_str());
	      } else {	
		pNDArray->uniqueId = arrayCounter;
		pNDArray->pAttributeList->add("TIMESLICE", "Time Slice", NDAttrInt32, &ts);
		pNDArray->pAttributeList->add("NUMTIMESLICE", "Num Time Slice", NDAttrInt32, &size_ts);
		pNDArray->timeStamp = nowTime.secPastEpoch + nowTime.nsec / 1.e9;
		pNDArray->pAttributeList->add("TIMESTAMP", "Host Timestamp", NDAttrFloat64, &(pNDArray->timeStamp));
		updateTimeStamp(&pNDArray->epicsTS);
		setDoubleParam(NDTimeStamp, pNDArray->timeStamp);
		
		lock();
		memcpy(pNDArray->pData, m_DataIntND.data()+offset_ts, size_2d * sizeof(epicsUInt32));
		unlock();
		asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW,
			  "%s calling NDArray callback addr %d\n",
			  functionName.c_str(), addr);
		doCallbacksGenericPointer(pNDArray, NDArrayData, addr);
		pNDArray->release();
	      }
	    }
	    
	    lock();
	    setIntegerParam(NDArrayCounter, arrayCounter);          
	    callParamCallbacks();
	    unlock();
	  }
        }

      }
      
    } // End of while(acquire)


  } // End of while(1)

  asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: ERROR: exiting ADtEDFrameTask main loop.\n", functionName.c_str());

}


//Global C utility functions to tie in with EPICS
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
 * \param maxSizeTOF The max size of the 1D TOF array
 * \param maxSizeTS The max number of 2D time slice bins
 * \param maxBuffers Used by asynPortDriver (set to -1 for unlimited)
 * \param maxMemory Used by asynPortDriver (set to -1 for unlimited)
 */
  asynStatus ADtEDConfig(const char *portName, int maxSizeX, int maxSizeY, int maxSizeTOF, int maxSizeTS,
			 int maxBuffers, size_t maxMemory)
  {
    asynStatus status = asynSuccess;
    
    /*Instantiate class.*/
    try {
      new ADtED(portName, maxSizeX, maxSizeY, maxSizeTOF, maxSizeTS, maxBuffers, maxMemory);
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
  static const iocshArg ADtEDConfigArg3 = {"Max Size TOF Bins", iocshArgInt};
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
