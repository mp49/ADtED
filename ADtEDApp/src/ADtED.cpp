/**
 * /brief areaDetector driver that is a PVAccess client for tED.
 * 
 * This driver can integrate neutron events into a time-of-flight (TOF)
 * spectrum, a 2D image array and a user-defined series of 2D images that 
 * are time-sliced using TOF. The 1D and 2D arrays are integrated 
 * over time. Each time-sliced 2D image corresponds to a narrow TOF range
 * that is usually defined in terms of microseconds. The series of 
 * time-sliced images will have a start and end point defined in 
 * microseconds that cover a total narrow range of the whole TOF spectrum.
 * However there may be several thousand time-sliced images and these can 
 * use serveral GB of memory and eventually a few GB of disk space.
 * 
 * The driver uses multiple Asyn addresses to output NDArray objects 
 * for the different array types, corresponding to the following scheme:
 * 
 * e_asyn_addr::addr_1d = 0 (the 1D TOF spectrum)
 * e_asyn_addr::addr_2d = 1 (the fully integrated 2D image)
 * e_asyn_addr::addr_ts = 2 (the series of time-sliced 2D images)
 * e_asyn_addr::addr_t1 = 3 (any single time-sliced image)
 * e_asyn_addr::addr_2d_save = 4 (save the fully integrated 2D image)
 * e_asyn_addr::addr_ts_save = 5 (save the series of time-sliced 2D images)
 *
 * e_asyn_addr::addr_1d/2d/t1 are periodically output during acquisition
 * for the purpose of 1D and 2D visualization. The user can select which 
 * single time-slice array is output for the addr_t1 address.
 *
 * e_asyn_addr::addr_ts is used to output the entire series of time-sliced 
 * 2D images for the purpose of time-series data analysis. This can be 
 * manually triggered during acquisition and is automatic at the end of 
 * acquisition.
 *
 * e_asyn_addr::addr_2d_save is used to output the fully integrated 
 * 2D image for the purpose of file saving. This is optionally automatic 
 * at the end of acquisition.
 *
 * e_asyn_addr::addr_ts_save is used to output the entire series of 
 * time-sliced 2D images for the purpose of file saving. This is 
 * optionally automatic at the end of acquisition.
 * 
 * Seperate addresses are used for e_asyn_addr::addr_ts and
 * e_asyn_addr::addr_ts_save to make it easy to setup the areaDetector
 * plugins for time-series analysis and file saving, and to be able 
 * to disable one or the other, and to be able to block on one or the 
 * other plugin chain.
 * 
 * The driver can support UInt16 or UInt32 data types for the time 
 * series 2D image data. 16-bit data will be prefered for higher 
 * performance (less memory to copy and write to disk, and less 
 * disk space used).
 * 
 * On a start acquisition all integrated data are reset to zero, and 
 * memory allocation is performed if necessary.  
 *
 * When stopping acquisition the 'stop' callback is only performed 
 * after the NDArray objects are produced. The plugin chains can then
 * optionally block via their own blocking callback parameters.
 *
 * /author Matt Pearson
 * /date Sept-Nov 2024
 *
 * Revisions:
 * 
 * 12/12/2024: Correctly handle 2D time-series array sizes larger than 4GB.
 * 
 * 05/02/2025: Added improved checks when setting 2D time-slice parameters.
 *             Ensure time-slice bin size is not smaller than the time 
 *             resolution, and round to the nearest time bin.
 *  
 * 05/05/2025: The driver now supports an internal stop mechanism, to 
 *             automatically stop acquisition and output data once a 
 *             certain critera has been met, such as time, integrated 
 *             proton charge, total counts, etc. The resolution of the 
 *             internal stop mechanism depends on the incoming data packet 
 *             rate. Normal external stops are also still supported the 
 *             same as before.
 * 
 */

#include <iostream>
#include <string>
#include <stdexcept>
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
#include <registryFunction.h>

// ADtED & PVAccess
#include "ADtED.h"
#include "tEDChannel.h"
#include "ADtEDFile.h"
#include <pv/pvData.h>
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

#if EPICS_PVA_MAJOR_VERSION >=6
using epics::pvAccess::ChannelProviderRegistry;
#endif

using std::tr1::shared_ptr;
using tEDChannel::tEDChannelRequester;
using tEDChannel::tEDMonitorRequester;

// Definitions of static class data members
const epicsInt32 ADtED::s_ADTED_MAX_STRING_SIZE = ADTED_MAX_STRING_SIZE;
const epicsInt32 ADtED::s_ADTED_MAX_ADDR = ADTED_MAX_ADDR;
const epicsInt32 ADtED::s_ADTED_MAX_CHANNELS = ADTED_MAX_CHANNELS;
const epicsInt32 ADtED::s_ADTED_TS_IDX_2D = ADTED_TS_IDX_2D;
const epicsInt32 ADtED::s_ADTED_TS_IDX_TS = ADTED_TS_IDX_TS;
const epicsUInt32 ADtED::s_ADTED_NSEC_TO_SEC = ADTED_NSEC_TO_SEC;
const epicsUInt32 ADtED::s_ADTED_MSEC_TO_SEC = ADTED_MSEC_TO_SEC;
const epicsFloat64 ADtED::s_ADTED_DEFAULT_UPDATE_PERIOD = ADTED_DEFAULT_UPDATE_PERIOD;
const epicsFloat64 ADtED::s_ADTED_MIN_DOUBLE = ADTED_MIN_DOUBLE;
const string ADtED::s_className = "ADtED";

// C Function prototypes to tie in with EPICS
static void ADtEDEventTaskC(void *drvPvt);
static void ADtEDFrameTaskC(void *drvPvt);

/**
 * Constructor. This must be called in the EPICS IOC startup file.
 *
 * \param portName The Asyn port name to use
 * \param maxSizeX The max size of the 2D array in the X direction
 * \param maxSizeY The max size of the 2D array in the Y direction
 * \param maxSize1D The max size of the 1D TOF array
 * \param maxSizeTS The max number of 2D time slice bins
 * \param maxBuffers Used by asynPortDriver (set to -1 for unlimited)
 * \param maxMemory Used by asynPortDriver (set to -1 for unlimited)
 *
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
  // Main start, stop, reset parameters
  createParam(ADtEDResetString,             asynParamInt32,    &ADtEDReset);
  createParam(ADtEDStartString,             asynParamInt32,    &ADtEDStart);
  createParam(ADtEDStopString,              asynParamInt32,    &ADtEDStop);
  createParam(ADtEDStopDelayString,         asynParamFloat64,  &ADtEDStopDelay);
  createParam(ADtEDPauseString,             asynParamInt32,    &ADtEDPause);
  createParam(ADtEDEventDebugString,        asynParamInt32,    &ADtEDEventDebug);
  createParam(ADtEDStopMechString,          asynParamInt32,    &ADtEDStopMech);
  createParam(ADtEDStopValString,           asynParamFloat64,  &ADtEDStopVal);
  // Status parameters, totals, rates, status flags, timers, etc
  createParam(ADtEDSeqCounterString,        asynParamInt32,    &ADtEDSeqCounter);
  createParam(ADtEDSeqRateString,           asynParamFloat64,  &ADtEDSeqRate);
  createParam(ADtEDPulseCounterString,      asynParamInt32,    &ADtEDPulseCounter);
  createParam(ADtEDEventRateString,         asynParamInt32,    &ADtEDEventRate);
  createParam(ADtEDCountRateString,         asynParamInt32,    &ADtEDCountRate);
  createParam(ADtEDEventTotalString,        asynParamInt64,    &ADtEDEventTotal);
  createParam(ADtEDCountTotalString,        asynParamInt64,    &ADtEDCountTotal);
  createParam(ADtEDSeqIDString,             asynParamInt32,    &ADtEDSeqID);
  createParam(ADtEDSeqIDMissingString,      asynParamInt32,    &ADtEDSeqIDMissing);
  createParam(ADtEDSeqIDNumMissingString,   asynParamInt32,    &ADtEDSeqIDNumMissing);
  createParam(ADtEDBadTimeStampString,      asynParamInt32,    &ADtEDBadTimeStamp);
  createParam(ADtEDPChargeString,           asynParamFloat64,  &ADtEDPCharge);
  createParam(ADtEDPChargeIntString,        asynParamFloat64,  &ADtEDPChargeInt);
  createParam(ADtEDAcquireTimerString,      asynParamFloat64,  &ADtEDAcquireTimer);
  createParam(ADtEDNotPausedTimerString,    asynParamFloat64,  &ADtEDNotPausedTimer);
  // Configuration parameters
  createParam(ADtEDNumChannelsString,       asynParamInt32,    &ADtEDNumChannels);
  createParam(ADtEDPVNameString,            asynParamOctet,    &ADtEDPVName);
  createParam(ADtEDReqTypeString,           asynParamInt32,    &ADtEDReqType);
  createParam(ADtEDPixelIDStartString,      asynParamInt32,    &ADtEDPixelIDStart);
  createParam(ADtEDPixelIDEndString,        asynParamInt32,    &ADtEDPixelIDEnd);
  createParam(ADtED1DSizeString,            asynParamInt32,    &ADtED1DSize);
  createParam(ADtED2DSizeString,            asynParamInt32,    &ADtED2DSize);
  createParam(ADtED1DArraySizeString,       asynParamInt32,    &ADtED1DArraySize);
  createParam(ADtEDTSArraySizeString,       asynParamInt64,    &ADtEDTSArraySize);
  createParam(ADtEDTSStartString,           asynParamFloat64,  &ADtEDTSStart);
  createParam(ADtEDTSBinSizeString,         asynParamFloat64,  &ADtEDTSBinSize);
  createParam(ADtEDTSSizeString,            asynParamInt32,    &ADtEDTSSize);
  createParam(ADtEDTSIdxString,             asynParamInt32,    &ADtEDTSIdx);
  createParam(ADtED1DMaxSizeString,         asynParamInt32,    &ADtED1DMaxSize);
  createParam(ADtEDTSMaxSizeString,         asynParamInt32,    &ADtEDTSMaxSize);
  createParam(ADtED1DOffsetString,          asynParamFloat64,  &ADtED1DOffset);
  createParam(ADtED1DScaleString,           asynParamFloat64,  &ADtED1DScale);
  createParam(ADtED1DSOCtrlString,          asynParamInt32  ,  &ADtED1DSOCtrl);
  createParam(ADtEDTimeResString,           asynParamFloat64,  &ADtEDTimeRes);
  createParam(ADtEDCheckTimestampString,    asynParamInt32,    &ADtEDCheckTimestamp);
  createParam(ADtEDCheckTimeWinString,      asynParamFloat64,  &ADtEDCheckTimeWin);
  // Pixel mapping parameters
  createParam(ADtEDPixelMapFileString,      asynParamOctet,    &ADtEDPixelMapFile);
  createParam(ADtEDPixelMapPrintString,     asynParamInt32,    &ADtEDPixelMapPrint);
  createParam(ADtEDPixelMapCtrlString,      asynParamInt32,    &ADtEDPixelMapCtrl);
  // Data integration, memory allocation and NDArray callbacks
  createParam(ADtEDData1DAllocString,       asynParamInt32,    &ADtEDData1DAlloc);
  createParam(ADtEDData2DAllocString,       asynParamInt32,    &ADtEDData2DAlloc);
  createParam(ADtEDDataTSAllocString,       asynParamInt32,    &ADtEDDataTSAlloc);
  createParam(ADtEDAllocSpaceString,        asynParamInt32,    &ADtEDAllocSpace);
  createParam(ADtEDAllocSpaceStatusString,  asynParamInt32,    &ADtEDAllocSpaceStatus);  
  createParam(ADtEDEventUpdatePeriodString, asynParamFloat64,  &ADtEDEventUpdatePeriod);
  createParam(ADtEDFrameUpdatePeriodString, asynParamFloat64,  &ADtEDFrameUpdatePeriod);
  createParam(ADtEDDataCountString,         asynParamInt32,    &ADtEDDataCount);
  createParam(ADtEDDataTSTriggerString,     asynParamInt32,    &ADtEDDataTSTrigger);
  createParam(ADtEDDataT1SelectString,      asynParamInt32,    &ADtEDDataT1Select);  
  createParam(ADtED1DArrayResetString,      asynParamInt32,    &ADtED1DArrayReset);
  createParam(ADtED2DArrayResetString,      asynParamInt32,    &ADtED2DArrayReset);
  createParam(ADtEDDataTSStopCtrlString,    asynParamInt32,    &ADtEDDataTSStopCtrl);
  createParam(ADtEDData2DSaveString,        asynParamInt32,    &ADtEDData2DSave);
  createParam(ADtEDDataTSSaveString,        asynParamInt32,    &ADtEDDataTSSave);
  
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
  m_timeDiffSecs = 0.0;

  m_dataAlloc = true;
  for (int chan=0; chan<s_ADTED_MAX_CHANNELS; ++chan) {
    m_TimeStamp[chan].put(0,0);
    m_TimeStampLast[chan].put(0,0);
    m_TimeStampLocal[chan].put(0,0);
  }

  m_eventsSinceLastUpdate = 0;
  m_countsSinceLastUpdate = 0;
  m_totalEvents = 0;
  m_totalCounts = 0;
  m_manualStop = false;
  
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
  // Base class params
  paramStatus = ((setIntegerParam(ADAcquire, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADStatus, ADStatusIdle) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADMaxSizeX, m_maxSizeX) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADMaxSizeY, m_maxSizeY) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADSizeX, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADSizeY, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(NDArraySize, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setStringParam (ADManufacturer, "SNS") == asynSuccess) && paramStatus);
  paramStatus = ((setStringParam (ADModel, "ADtED") == asynSuccess) && paramStatus);
  // AdtED params
  paramStatus = ((setIntegerParam(ADtEDReset, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDStart, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDStop, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDStopDelay, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDPause, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDEventDebug, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDStopMech, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDStopVal, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDPulseCounter, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDEventRate, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDCountRate, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setInteger64Param(ADtEDEventTotal, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setInteger64Param(ADtEDCountTotal, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDPCharge, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDPChargeInt, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDNumChannels, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDAcquireTimer, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDNotPausedTimer, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDPixelIDStart, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDPixelIDEnd, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtED1DSize, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtED2DSize, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtED1DArraySize, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setInteger64Param(ADtEDTSArraySize, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDTSStart, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDTSBinSize, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDTSSize, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDTSIdx, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtED1DMaxSize, m_maxSize1D) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDTSMaxSize, m_maxSizeTS) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtED1DOffset, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtED1DScale, 1) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtED1DSOCtrl, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDTimeRes, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setStringParam(ADtEDPixelMapFile, " ") == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDPixelMapCtrl, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDData1DAlloc, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDData2DAlloc, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDDataTSAlloc, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDAllocSpace, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDAllocSpaceStatus, static_cast<epicsUInt32>(e_alloc_status::required)) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDEventUpdatePeriod, s_ADTED_DEFAULT_UPDATE_PERIOD) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADtEDFrameUpdatePeriod, s_ADTED_DEFAULT_UPDATE_PERIOD) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDDataCount, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDDataTSTrigger, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDDataT1Select, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDDataTSStopCtrl, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDData2DSave, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADtEDDataTSSave, 0) == asynSuccess) && paramStatus);
  // Channel params (0-based)
  for (int chan=0; chan<s_ADTED_MAX_CHANNELS; chan++) {
    paramStatus = ((setIntegerParam(chan, ADtEDSeqCounter, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setDoubleParam(chan, ADtEDSeqRate, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setIntegerParam(chan, ADtEDSeqID, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setStringParam(chan, ADtEDPVName, " ") == asynSuccess) && paramStatus);
    paramStatus = ((setIntegerParam(chan, ADtEDSeqIDMissing, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setIntegerParam(chan, ADtEDSeqIDNumMissing, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setIntegerParam(chan, ADtEDCheckTimestamp, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setDoubleParam(chan, ADtEDCheckTimeWin, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setIntegerParam(chan, ADtEDBadTimeStamp, 0) == asynSuccess) && paramStatus);
    paramStatus = ((setIntegerParam(chan, ADtEDReqType, 0) == asynSuccess) && paramStatus);
    callParamCallbacks(chan);
  }
  callParamCallbacks();

  if (!paramStatus) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s. unable to initialize driver parameters.\n", functionName.c_str());
  } else {
    cout << "Successful Initialization" << endl;
    cout << " Max 1D Array: " << m_maxSize1D << endl;
    cout << " Max 2D X Array: " << m_maxSizeX << endl;
    cout << " Max 2D Y Array: " << m_maxSizeY << endl;
    cout << " Max TS Array: " << m_maxSizeTS << endl;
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
 * 
 * \return asynStatus
 */
asynStatus ADtED::createFactory()
{
  try {
    cout << "Starting ClientFactory::start()" << endl;
    epics::pvAccess::ClientFactory::start();
  } catch (std::exception &e)  {
    cerr << "ERROR: exception for ClientFactory::start(). " << e.what() << endl;
    return asynError;
  }

  epicsThreadSleep(1);

  return asynSuccess;
}


/** 
 * Implementation of the standard report function.
 * This prints the driver configuration.
 * 
 * \param[in] fp File pointer that defines where the output is written to.
 * \param[in] details Controls the level of detail in the report. 
 */
void ADtED::report(FILE *fp, int details)
{ 
  string functionName(s_className + "::" + __func__);
  fprintf(fp, "%s. portName: %s\n", functionName.c_str(), this->portName);
  
  if (details > 0) { 
    fprintf(fp, " Internal Data:\n");
    fprintf(fp, "  m_maxSize1D: %d\n", m_maxSize1D);
    fprintf(fp, "  m_maxSizeX: %d\n", m_maxSizeX);
    fprintf(fp, "  m_maxSizeY: %d\n", m_maxSizeY);
    fprintf(fp, "  m_maxSizeTS: %d\n", m_maxSizeTS);
    fprintf(fp, "  m_acquiring: %d\n", m_acquiring);
    fprintf(fp, "  m_pulseCounter: %d\n", m_pulseCounter);
    fprintf(fp, "  m_pCharge: %g\n", m_pCharge);
    fprintf(fp, "  m_pChargeInt: %g\n", m_pChargeInt);
    fprintf(fp, "  m_nowTimeSecs: %g\n", m_nowTimeSecs);
    fprintf(fp, "  m_startTimeSecs: %g\n", m_startTimeSecs);
    fprintf(fp, "  m_lastUpdateSecs: %g\n", m_lastUpdateSecs);
    fprintf(fp, "  m_lastTimeSecs: %g\n", m_lastTimeSecs);
    fprintf(fp, "  m_pauseTimeSecs: %g\n", m_pauseTimeSecs);
    fprintf(fp, "  m_timeDiffSecs: %g\n", m_timeDiffSecs);
    fprintf(fp, "  m_dataAlloc: %d\n", m_dataAlloc);
    fprintf(fp, "  m_eventsSinceLastUpdate: %d\n", m_eventsSinceLastUpdate);
    fprintf(fp, "  m_countsSinceLastUpdate: %d\n", m_countsSinceLastUpdate);
    fprintf(fp, "  m_totalEvents: %lld\n", m_totalEvents);
    fprintf(fp, "  m_totalCounts: %lld\n", m_totalCounts);
    fprintf(fp, "  m_DataInt32_1D.size(): %ld\n", m_DataInt32_1D.size());
    fprintf(fp, "  m_DataInt32_2D.size(): %ld\n", m_DataInt32_2D.size());
    fprintf(fp, "  m_DataInt32_TS.size(): %ld\n", m_DataInt32_TS.size());
    fprintf(fp, "  m_DataInt16_TS.size(): %ld\n", m_DataInt16_TS.size());
    fprintf(fp, "  m_pixelMap.size(): %ld\n", m_pixelMap.size());
    // print the first few pixel map entries
    if (m_pixelMap.size() > 10) {
      fprintf(fp, "  print the first few pixel map entries: \n");
      for (int i=0; i<10; i++) {
        fprintf(fp, "  m_pixelMap[%d]: %d\n", i, m_pixelMap[i]);
      }
    }
  }
  fprintf(fp, "%s report finished.\n", functionName.c_str());
  
  // Call the base class method
  // This will print the parameter library, using addr=0
  ADDriver::report(fp, details);

}

/**
 * Reimplementing this function from ADDriver to deal with integer values.
 * 
 * \param pasynUser Pointer to the asynUser structure
 * \param value The value to write
 * 
 * \return asynStatus
 */ 
asynStatus ADtED::writeInt32(asynUser *pasynUser, epicsInt32 value)
{
  asynStatus status = asynSuccess;
  int function = pasynUser->reason;
  int addr = 0;
  int adStatus = 0;
  int count = 0;
  int alloc_ts = 0;
  int size_x = 0;
  int size_y = 0;
  int size_2d = 0;
  int arrayCounter = 0;
  int data_type = 0;
  epicsTimeStamp currentTime;
  double currentTimeSecs = 0.0;
  string functionName(s_className + "::" + __func__);
  
  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s entry.\n", functionName.c_str());

  // Read address
  status = getAddress(pasynUser, &addr); 
  if (status!=asynSuccess) {
    return(status);
  }

  getIntegerParam(ADStatus, &adStatus);
  
  if (function == ADtEDReset) {
    printf("%s. Reset.\n", functionName.c_str());
    // Set m_lastUpdateSecs to current time so that the next update
    // to the PVs is synchronous to the reset.
    epicsTimeGetCurrent(&currentTime);
    currentTimeSecs = currentTime.secPastEpoch + (static_cast<epicsFloat64>(currentTime.nsec) / s_ADTED_NSEC_TO_SEC);
    m_lastUpdateSecs = currentTimeSecs;
    if (clearData() != asynSuccess) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: ERROR: failed to run clearData on reset.\n", functionName.c_str());
    }
  } else if (function == ADtEDPause) {
    int paused = 0;
    getIntegerParam(ADtEDPause, &paused);
    if ((value > 0) && !paused) {
        printf("%s. Pause.\n", functionName.c_str());
    } else if ((value == 0) && paused) {
        printf("%s. Unpause.\n", functionName.c_str());
    }
  } else if (function == ADtEDDataCount) {
    int counting = 0;
    getIntegerParam(ADtEDDataCount, &counting);
    if ((value > 0) && !counting) {
      printf("%s. Enable counting.\n", functionName.c_str());
    }  else if ((value == 0) && counting) {
      printf("%s. Disable counting.\n", functionName.c_str());
    }
  } else if (function == ADtEDStart) {
    if (value) {
      if ((adStatus == ADStatusIdle) || (adStatus == ADStatusError) || (adStatus == ADStatusAborted)) {
	printf("%s. Start acqusition & clear data.\n", functionName.c_str());
        if (clearData() != asynSuccess) {
          asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: ERROR: failed to run clearData on start.\n", functionName.c_str());
        }
	asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s start reading events.\n", functionName.c_str());
        setIntegerParam(ADtEDPause, 0);
	setIntegerParam(ADtEDDataTSTrigger, 0);
        m_manualStop = false;
        epicsEventSignal(this->m_startEvent);
      } else {
        // If we have tried to Start while still acquiring, we need
        // to clear the busy record. Print an error so we know about it.
	// This should be prevented by correct use of the database logic.
	// Cannot clear the busy record from this thread.
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
                  "%s: tried to Start from an invalid state (ADStatus=%d).\n", functionName.c_str(), adStatus);
        return asynError;
      }
    } 
  } else if (function == ADtEDStop) {
    if (value) {
      if (adStatus == ADStatusAcquire) {
        printf("%s. Stop acqusition.\n", functionName.c_str());
        setIntegerParam(ADtEDPause, 0);
        m_manualStop = true;
        epicsEventSignal(this->m_stopEvent);
      } else {
        // If we have tried to Stop while not acquiring, or some other state,
	// we need to clear the busy record. Print an error so we know about it.
	// This should be prevented by correct use of the database logic.
	// Cannot clear the busy record from this thread.
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
                  "%s: Tried to Stop from an invalid state (ADStatus=%d).\n", functionName.c_str(), adStatus);
        return asynError;
      }
    }
  } else if (function == ADtEDReqType) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      if (value == 0) { 
        printf("%s. Setting monitor request type to Default for channel %d\n", functionName.c_str(), addr);
      } else {
	printf("%s. Setting monitor request type to No Data Events for channel %d\n", functionName.c_str(), addr);
      }
      m_newMonitor[addr] = true;
    } else {
      return asynError;
    }
  } else if (function == ADtED1DSize) {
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
  } else if (function == ADtEDTSSize) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      m_dataAlloc = true;
      value = std::max(1, std::min(value, static_cast<int32_t>(m_maxSizeTS)));
    } else {
      return asynError;
    } 
  } else if (function == ADtEDDataT1Select) {
    int size_ts = 0;
    getIntegerParam(ADtEDTSSize, &size_ts);
    value = std::max(0, std::min(value, static_cast<int32_t>(size_ts-1)));
    if (adStatus != ADStatusAcquire) {
      getIntegerParam(ADtEDDataCount, &count);
      getIntegerParam(ADtEDDataTSAlloc, &alloc_ts);
      getIntegerParam(ADSizeX, &size_x);
      getIntegerParam(ADSizeY, &size_y);
      getIntegerParam(NDArrayCounter, &arrayCounter);
      getIntegerParam(NDDataType, &data_type);
      epicsTimeGetCurrent(&currentTime);
      if (count && alloc_ts) {
	int offset = size_x * size_y * value;
        setIntegerParam(ADtEDTSIdx, s_ADTED_TS_IDX_2D); 
	if ((data_type == NDUInt16) && (checkArrays(m_DataInt32_1D, m_DataInt32_2D, m_DataInt16_TS) == asynSuccess)) {
	  generateNDArray(size_x, size_y, NDUInt16, m_DataInt16_TS, offset, arrayCounter, e_asyn_addr::addr_t1, currentTime);
	} else if ((data_type == NDUInt32) && (checkArrays(m_DataInt32_1D, m_DataInt32_2D, m_DataInt32_TS) == asynSuccess)) {
	  generateNDArray(size_x, size_y, NDUInt32, m_DataInt32_TS, offset, arrayCounter, e_asyn_addr::addr_t1, currentTime);
	}
      }
    }
  } else if ((function == ADtEDPixelIDStart) ||
	     (function == ADtEDPixelIDEnd) ||
	     (function == ADtEDData1DAlloc) ||
	     (function == ADtEDData2DAlloc) ||
	     (function == ADtEDDataTSAlloc) ||
	     (function == NDDataType)) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      m_dataAlloc = true;
    } else {
      return asynError;
    }
  } else if (function == ADtEDAllocSpace) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      if (allocArray() != asynSuccess) {
        setStringParam(ADStatusMessage, "allocArray Error");
        setIntegerParam(ADStatus, ADStatusError);
        callParamCallbacks();
        return asynError;
      }
    } else {
	return asynError;
    }
  } else if (function == ADtEDNumChannels) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      value = std::max(1, std::min(value, static_cast<int32_t>(s_ADTED_MAX_CHANNELS)));
    } else {
      return asynError;
    }
  } else if (function == ADtEDPixelMapPrint) {
    printPixelMap();
  } else if (function == ADtED1DArrayReset) {
    printf("%s. Reset 1D Array.\n", functionName.c_str());
    clear1DArray();
  } else if (function == ADtED2DArrayReset) {
    printf("%s. Reset 2D Array.\n", functionName.c_str());
    clear2DArray();
  } else if (function == ADtEDCheckTimestamp) {
    if (value == 0) {
      setIntegerParam(addr, ADtEDBadTimeStamp, 0);
    }
  } else if (function == ADtEDDataTSTrigger) {
    if (adStatus == ADStatusAcquire) {
      printf("%s. Time slice arrays output while acquiring. Output on next frame update.\n", functionName.c_str());
    } else {
      getIntegerParam(ADtEDDataCount, &count);
      getIntegerParam(ADtEDDataTSAlloc, &alloc_ts);
      getIntegerParam(ADSizeX, &size_x);
      getIntegerParam(ADSizeY, &size_y);
      getIntegerParam(ADtED2DSize, &size_2d);
      getIntegerParam(NDArrayCounter, &arrayCounter);
      getIntegerParam(NDDataType, &data_type);
      epicsTimeGetCurrent(&currentTime);
      if (count && alloc_ts) {
	string msg("Time slice arrays output while not acquiring");
	printf("%s. %s. Starting...\n", functionName.c_str(), msg.c_str());
	// Loop over the time slices
	int size_ts = 0;
	getIntegerParam(ADtEDTSSize, &size_ts);
	for (int ts=0; ts<size_ts; ++ts) {
	  int offset = ts * size_2d;
          setIntegerParam(ADtEDTSIdx, s_ADTED_TS_IDX_TS+ts); 
	  if ((data_type == NDUInt16) && (checkArrays(m_DataInt32_1D, m_DataInt32_2D, m_DataInt16_TS) == asynSuccess)) {
	    generateNDArray(size_x, size_y, NDUInt16, m_DataInt16_TS, offset, arrayCounter, e_asyn_addr::addr_ts, currentTime);
	  } else if ((data_type == NDUInt32) && (checkArrays(m_DataInt32_1D, m_DataInt32_2D, m_DataInt32_TS) == asynSuccess)) {
	    generateNDArray(size_x, size_y, NDUInt32, m_DataInt32_TS, offset, arrayCounter, e_asyn_addr::addr_ts, currentTime);
	  }
	  //epicsThreadSleep(1);
	}
	printf("%s. %s. Done.\n", functionName.c_str(), msg.c_str());
      }
    }
  } else {
    // Call base class in case we are setting a base class parameter
    status = ADDriver::writeInt32(pasynUser, value);
  }
  
  if (m_dataAlloc) {
    setIntegerParam(ADtEDAllocSpaceStatus, static_cast<epicsUInt32>(e_alloc_status::required));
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

  // Do callbacks so higher layers see any changes 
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
  setIntegerParam(ADtED2DSize, sizeX*sizeY);
}

/**
 * Reject setting a parameter (by returning asynError) if we are
 * acquiring data. This is used when attempting to set parameters
 * that affect the array sizes.
 *
 * \param paramIndex The parameter index
 * \param acquireStatus The acquisition status
 *
 * \return asynStatus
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
 *
 * \param pasynUser Pointer to the asynUser structure
 * \param value The value to write
 * 
 * \return asynStatus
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

  // Read address
  status = getAddress(pasynUser, &addr); 
  if (status!=asynSuccess) {
    return(status);
  }

  getIntegerParam(ADStatus, &adStatus);

  if (function == ADtEDTimeRes) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      // Time resolution cannot be zero
      value = std::max(s_ADTED_MIN_DOUBLE, value);
    } else {
      return asynError;
    }
  } else if (function == ADtEDTSStart) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      // Time series start must be positive
      value = std::max(0.0, value);
    } else {
      return asynError;
    }
  } else if (function == ADtEDTSBinSize) {
    if (rejectDuringAcquire(function, adStatus) == asynSuccess) {
      epicsFloat64 timeRes = 0.0;
      getDoubleParam(ADtEDTimeRes, &timeRes);
      if (timeRes > s_ADTED_MIN_DOUBLE) {
        // Time series bin size cannot be smaller than time resolution
        value = std::max(timeRes, value);
        // Round the time series bin size to nearest time resolution
        epicsFloat64 scale = 1.0 / timeRes;
        value = std::round(value * scale) / scale;
      }
    } else {
      return asynError;
    }
  }
  
  if (status != asynSuccess) {
    callParamCallbacks(addr);
    return asynError;
  }

  status = (asynStatus) setDoubleParam(addr, function, value);
  if (status!=asynSuccess) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
              "%s Error Setting Parameter. Asyn addr: %d, asynUser->reason: %d, value: %f\n", 
              functionName.c_str(), addr, function, value);
    return(status);
  }
  
  // Do callbacks so higher layers see any changes 
  callParamCallbacks(addr);
  
  return status;
}



/**
 * Reimplementing this function from asynNDArrayDriver to deal with strings.
 *
 * \param pasynUser Pointer to the asynUser structure
 * \param value Pointer to the character array to write
 * \param nChars The number of characters to write
 * \param nActual (return value) Number of characters written
 * 
 * \return asynStatus
 */
asynStatus ADtED::writeOctet(asynUser *pasynUser, const char *value, 
                                    size_t nChars, size_t *nActual)
{
  int function = pasynUser->reason;
  int addr = 0;
  asynStatus status = asynSuccess;
  string functionName(s_className + "::" + __func__);

  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s entry.\n", functionName.c_str());
   
  // Read address
  status = getAddress(pasynUser, &addr); 
  if (status!=asynSuccess) {
    return(status);
  }
    
  if (function == ADtEDPixelMapFile) {
    const string filename(value);
    asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, 
              "%s. Pixel map file: %s.\n", functionName.c_str(), filename.c_str());
       
    try {
      ADtEDFile file(filename);
      if (file.getSize() != 0) {
        resizeArray(m_pixelMap, 0, 0);  
        file.readDataIntoArray(m_pixelMap);
        if (m_pixelMap.size() != file.getSize()) {
          asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
                    "%s. Pixel map size mismatch. file.getSize(): %d, m_pixelMap.size(): %ld\n.",
                    functionName.c_str(), file.getSize(), m_pixelMap.size());
          status = asynError;
        } else { 
          status = checkPixelMap();
        }
      }
    } catch (std::exception &e) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
                "%s. Error parsing pixel mapping file. %s\n",
                functionName.c_str(), e.what());
      status = asynError;
      }
  } else {
    status = ADDriver::writeOctet(pasynUser, value, nChars, nActual);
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
              "%s. Error setting parameter. asynUser->reason: %d\n", 
              functionName.c_str(), function);
  }
  
  *nActual = nChars;
  return status;
}

/**
 * Allocate storage for event handler. This is only done when any of the detector
 * sizes, time-slicing or TOF range has changed. The function allocates several arrays 
 * according to this scheme:
 *
 * m_DataInt[16|32]_1D - Array for 1D TOF spectrum (single 1D array)
 * m_DataInt[16|32]_2D - Array for fully integrated 2D image (single 1D array large enough to hold the 2D image)
 * m_DataInt[16|32]_TS - Array for N 2D images according to the time-slice scheme (single 1D array large enough 
 *                       to hold the entire series of 2D images)
 * 
 * \return asynStatus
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
  uint64_t size_2d_for_ts = 0;
  uint64_t size_ts_full = 0;
  getIntegerParam(ADtED1DSize, &size_1d);
  getIntegerParam(ADtED2DSize, &size_2d);
  getIntegerParam(ADtEDTSSize, &size_ts);
  getIntegerParam(ADtEDData1DAlloc, &alloc_1d);
  getIntegerParam(ADtEDData2DAlloc, &alloc_2d);
  getIntegerParam(ADtEDDataTSAlloc, &alloc_ts);
  getIntegerParam(NDDataType, &data_type);
  
  // enforce limits
  size_1d = std::max(1, std::min(size_1d, static_cast<int32_t>(m_maxSize1D)));
  size_2d = std::max(1, std::min(size_2d, static_cast<int32_t>(m_maxSizeX*m_maxSizeY)));
  size_ts = std::max(1, std::min(size_ts, static_cast<int32_t>(m_maxSizeTS)));
  size_2d_for_ts = size_2d;

  if (alloc_1d == 0) size_1d = 0;
  if (alloc_2d == 0) size_2d = 0;
  if (alloc_ts == 0) size_ts = 0;
  
  printf("%s: size_1d: %d, size_2d: %d, size_ts: %d, data_type: %d\n",
	 functionName.c_str(), size_1d, size_2d, size_ts, data_type);
  
  printf("%s: allocating data memory...\n", functionName.c_str());
  try {
    size_t array_size = 0;
    array_size = resizeArray(m_DataInt32_1D, size_1d, ADtED1DArraySize);
    printf("%s: 1D Array Size: %ld\n", functionName.c_str(), array_size);
    array_size = resizeArray(m_DataInt32_2D, size_2d, NDArraySize);
    printf("%s: 2D Array Size: %ld\n", functionName.c_str(), array_size);
    size_ts_full = size_2d_for_ts * static_cast<uint64_t>(size_ts);
    if (data_type == NDUInt16) {
      array_size = resizeArray(m_DataInt16_TS, size_ts_full, ADtEDTSArraySize);
      printf("%s: TS Array Size: %ld\n", functionName.c_str(), array_size);
      resizeArray(m_DataInt32_TS, 0, 0);
    } else if (data_type == NDUInt32) {
      array_size = resizeArray(m_DataInt32_TS, size_ts_full, ADtEDTSArraySize);
      printf("%s: TS Array Size: %ld\n", functionName.c_str(), array_size);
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
    setIntegerParam(ADtEDAllocSpaceStatus, static_cast<epicsUInt32>(e_alloc_status::ok));
  } else {
    setIntegerParam(ADtEDAllocSpaceStatus, static_cast<epicsUInt32>(e_alloc_status::failed));
  }
    
  return status;
}

/**
 * Templated function to deal with resizing a vector.
 * 
 * \param vec A reference to the vector that will be resized
 * \param size The desired vector size
 * \param asynParam The Asyn parameter index to write the byte array size 
 *                  (assume integer parameter)
 * 
 * \return The vector size after resizing 
 */
template <typename T> 
size_t ADtED::resizeArray(std::vector<T> &vec, uint64_t size, int asynParam)
{
  string functionName(s_className + "::" + __func__);
  
  vec.resize(size, 0);
  vec.shrink_to_fit();
  if (asynParam > 0) {
    asynParamType type = asynParamNotDefined;
    getParamType(asynParam, &type);
    if (type == asynParamInt32) {
      setIntegerParam(asynParam, vec.size()*sizeof(T));
    } else if (type == asynParamInt64) {
      setInteger64Param(asynParam, vec.size()*sizeof(T));
    } else {
       asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s. Unsupported parameter data type for array size.\n",
	      functionName.c_str());
    }
  }
  if (vec.size() != size) {
    throw std::length_error("Failed to allocate memory");
  }
  return vec.size();
}

/**
 * Templated function to check the data arrays are correct sizes.
 * 
 * \param vec_1d The 1D vector (data type T)
 * \param vec_2d The 2D vector (data type T)
 * \param vec_ts The TS (time slice) vector (data type E)
 * 
 * \return asynStatus 
 */
template <typename T, typename E>
asynStatus ADtED::checkArrays(const std::vector<T> &vec_1d, const std::vector<T> &vec_2d, const std::vector<E> &vec_ts)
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

  getIntegerParam(ADtED1DSize, &size_1d);
  getIntegerParam(ADtED2DSize, &size_2d);
  getIntegerParam(ADtEDTSSize, &size_ts);
  getIntegerParam(ADtEDData1DAlloc, &alloc_1d);
  getIntegerParam(ADtEDData2DAlloc, &alloc_2d);
  getIntegerParam(ADtEDDataTSAlloc, &alloc_ts);

  if (alloc_1d == 1) {
    if (vec_1d.size() != static_cast<std::size_t>(size_1d)) {
      status = asynError;
    }
  }
  if (alloc_2d == 1) {
    if (vec_2d.size() != static_cast<std::size_t>(size_2d)) {
      status = asynError;
    }
  }
  if (alloc_ts == 1) {
    if (vec_ts.size() != static_cast<std::size_t>(size_2d)*static_cast<std::size_t>(size_ts)) {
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
  string functionName(s_className + "::" + __func__);
  cout << functionName << endl;
  if (m_pixelMap.size() > 0) {
    cout << "m_pixelMap.size(): " << m_pixelMap.size() << endl;
    for (epicsUInt32 i=0; i<m_pixelMap.size(); ++i) {
      cout << "m_pixelMap[" << i << "]: " << m_pixelMap[i] << endl;
    }
  } else {
    cout << "No pixel mapping loaded." << endl;
  }
}

/**
 * Check the newly loaded pixel map array. If any of the values are
 * outside the pre-defined range for that detector, then clear the array,
 * and return asynError.
 *
 * A value of -1 is permitted to be able to reject specific analysis 
 * pixel IDs using the mapping file logic (see the eventHandler).
 * 
 * \return asynStatus
 */
asynStatus ADtED::checkPixelMap()
{ 
  asynStatus status = asynSuccess;
  string functionName(s_className + "::" + __func__);

  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s\n", functionName.c_str());

  epicsInt32 size_2d = 0;
  getIntegerParam(ADtED2DSize, &size_2d);

  if (m_pixelMap.size() > 0) {
    for (epicsUInt32 i=0; i<m_pixelMap.size(); ++i) {
      if ((m_pixelMap[i] > size_2d) && (m_pixelMap[i] != -1)) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, 
                  "%s. Pixel ID %d in mapping array was out of allowed range. Must be less than %d.\n", 
                  functionName.c_str(), i, size_2d);
        resizeArray(m_pixelMap, 0, 0);
        status = asynError;
      }
    }
  } else {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s. No pixel mapping loaded.\n", functionName.c_str());
    status = asynError;
  }

  return status;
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
  epicsInt32 eventDebug = 0;
  epicsInt32 paused = 0;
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

  getIntegerParam(ADtEDPause, &paused);
  getIntegerParam(ADtEDEventDebug, &eventDebug);
  
  // Update timestamps and perform timestamp checks
  lock();
  eventUpdate = updateTimestamps(paused);
  if (timestampHandler(pv_struct, channelID, eventUpdate, newPulse) != asynSuccess) {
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
  getIntegerParam(channelID, ADtEDReqType, &channelReqType);
  
  epics::pvData::PVUIntArrayPtr pixelsPtr = pv_struct->getSubField<epics::pvData::PVUIntArray>(ADTED_PV_PIXELS);
  epics::pvData::PVUIntArrayPtr tofPtr = pv_struct->getSubField<epics::pvData::PVUIntArray>(ADTED_PV_TOF);

  lock();

  if (!paused) {
    
    epicsInt32 count = 0;
    epicsInt32 data_type = 0;
    getIntegerParam(ADtEDDataCount, &count);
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
	unlock();
	return;
      }
   
      // Integrate events to calculate event rate.
      m_eventsSinceLastUpdate += pixelsLength;
      m_totalEvents += pixelsLength;

      if (data_type == NDUInt16) {
	integrateData(pixelsLength, pixelsData, tofData, m_DataInt32_1D, m_DataInt32_2D, m_DataInt16_TS);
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

  // Check for internal stop
  checkForInternalStop(eventUpdate);
  
  // Update parameters at slower rate.
  if (eventUpdate) {
    updateParameters();
  }
 
  unlock();
  
  if (eventDebug != 0) {
    cout << "channelID: " << channelID << endl;
    pv_struct->dumpValue(cout);
    cout << endl;
  }
  
}

/**
 * This function should be called from the eventHandler callback function.
 * It updates the various internal timestamps and returns a flag to indicate
 * if we should update the parameter library. The mutex lock needs to be active
 * when calling this function.
 * 
 * \param paused This should be non-zero if we are in paused state
 *
 * \return bool A flag to indiate if the parameter library should be updated. 
 */
bool ADtED::updateTimestamps(int paused)
{
  bool eventUpdate = false;
  epicsFloat64 updatePeriod = 0.0;
  
  getDoubleParam(ADtEDEventUpdatePeriod, &updatePeriod);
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

  return eventUpdate;
}

/**
 * This function should be called from the eventHandler callback function.
 * It extracts the timestamp from the PVStructure, optionally checks the
 * validity of the timestamp, performs new pulse detection and detects missing 
 * packets by examining the packet ID. The mutex lock needs to be active
 * when calling this function.
 * 
 * \param pv_struct The PVStructure that contains the timestamp
 * \param channelID The channelID that identifes the channel callback
 * \param eventUpdate A flag that indicates if we should print error messages
 * \param newPulse (return value) This will be set if we identify a new pulse
 *
 * \return asynStatus 
 */
asynStatus ADtED::timestampHandler(shared_ptr<epics::pvData::PVStructure> const &pv_struct,
				   epicsUInt32 channelID, bool eventUpdate, bool &newPulse)
{
  epicsInt32 numMissingPackets = 0;
  epicsInt32 checkTimestamp = 0;
  epicsFloat64 checkTimeWin = 0.0;
  string functionName(s_className + "::" + __func__);  

  if (channelID >= static_cast<epicsUInt32>(s_ADTED_MAX_CHANNELS)) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
		  "%s. channelID out of range.\n", functionName.c_str());
    return asynError;
  }
  
  // Compare timeStamp to last timeStamp to detect a new pulse.
  ++m_seqCounter[channelID];  
  try {
    if (!m_PVTimeStamp.attach(pv_struct->getSubField<epics::pvData::PVStructure>(ADTED_PV_TIMESTAMP))) {
      if (eventUpdate) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
		  "%s. failed to attach PVTimeStamp.\n", functionName.c_str());
      }
      return asynError;
    }
    m_PVTimeStamp.get(m_TimeStamp[channelID]);
    
    // Optionally check timestamp window. We want to reject packets with a timestamp too far out (either in the past
    // or in the future). We do expect packets with some level of backwards timestamp due to packets being received out
    // of order from newer DSPs (eg, the previous frame, 16ms). 
    getIntegerParam(channelID, ADtEDCheckTimestamp, &checkTimestamp);
    if ((checkTimestamp > 0) & (m_seqCounter[channelID] > 1)) {
      getDoubleParam(channelID, ADtEDCheckTimeWin, &checkTimeWin);
      if (checkTimeWin > 0) {
        // Get current wall clock time, and compare incoming timestamp to that.
        m_TimeStampLocal[channelID].getCurrent();
        double timeDiff =  epics::pvData::TimeStamp::diff(m_TimeStamp[channelID], m_TimeStampLocal[channelID]);
        if (fabs(timeDiff) > (checkTimeWin/s_ADTED_MSEC_TO_SEC)) {
          int badTimeStampState = 0;
          getIntegerParam(channelID, ADtEDBadTimeStamp, &badTimeStampState);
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
          setIntegerParam(channelID, ADtEDBadTimeStamp, 1);
          return asynError;
        } else {
          setIntegerParam(channelID, ADtEDBadTimeStamp, 0);
        }
      }
    } else {
      setIntegerParam(channelID, ADtEDBadTimeStamp, 0);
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
        setIntegerParam(channelID, ADtEDSeqIDMissing, m_lastSeqID[channelID]+1);
        getIntegerParam(channelID, ADtEDSeqIDNumMissing, &numMissingPackets);
        setIntegerParam(channelID, ADtEDSeqIDNumMissing, numMissingPackets+(m_seqID[channelID]-m_lastSeqID[channelID]-1));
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
    return asynError;
  }
  return asynSuccess;
}

/**
 * This function should be called from the eventHandler callback function.
 * It loops over the events in the input epics::pvData::shared_vector 
 * and performs integration into the input std::vectors of type T. 
 * The mutex lock needs to be active when calling this function.
 * 
 * \param pixelsLength The length of pixelsData and tofData (which should match)
 * \param pixelsData The vector of pixelID values.
 * \param tofData The vector of TOF values.
 * \param vecv_1d The vector to use to integrate 1D data (date type T)
 * \param vecv_2d The vector to use to integrate 2D data (date type T)
 * \param vecv_ts The vector to use to integrate 2D time slice data (date type E)
 */
template <typename T, typename E>
void ADtED::integrateData(epics::pvData::uint32 pixelsLength,
	      const epics::pvData::shared_vector<const epics::pvData::uint32> &pixelsData,
	      const epics::pvData::shared_vector<const epics::pvData::uint32> &tofData,
	      std::vector<T> &vec_1d, std::vector<T> &vec_2d, std::vector<E> &vec_ts)
{
  epicsInt32 pixelStart = 0;
  epicsInt32 pixelEnd = 0;
  epicsInt32 size_2d = 0;
  epicsInt32 ts_size = 0;
  epicsInt32 alloc_1d = 0;
  epicsInt32 alloc_2d = 0;
  epicsInt32 alloc_ts = 0;
  epicsInt32 soctrl_1d = 0;
  epicsInt32 pixelMapCtrl = 0;
  epicsUInt32 tofInt = 0;
  epicsUInt32 mappedPixelIndex = 0;
  epicsUInt64 ts_offset = 0;
  epicsUInt64 ts_offset_full = 0;
  epicsFloat64 tof = 0.0;
  epicsFloat64 offset_1d = 0.0;
  epicsFloat64 scale_1d = 0.0;
  epicsFloat64 ts_start = 0;
  epicsFloat64 ts_binsize = 0;
  epicsFloat64 timeRes = 0;
  epicsFloat64 ts_scale = 0.0;
  epicsFloat64 ts_startoffset = 0.0;
  string functionName(s_className + "::" + __func__);

  getIntegerParam(ADtEDPixelIDStart, &pixelStart);
  getIntegerParam(ADtEDPixelIDEnd, &pixelEnd);
  getIntegerParam(ADtED2DSize, &size_2d);
  getDoubleParam(ADtEDTSStart, &ts_start);
  getDoubleParam(ADtEDTSBinSize, &ts_binsize);
  getIntegerParam(ADtEDTSSize, &ts_size);
  getIntegerParam(ADtEDData1DAlloc, &alloc_1d);
  getIntegerParam(ADtEDData2DAlloc, &alloc_2d);
  getIntegerParam(ADtEDDataTSAlloc, &alloc_ts);
  getDoubleParam(ADtED1DOffset, &offset_1d);
  getDoubleParam(ADtED1DScale, &scale_1d);
  getIntegerParam(ADtED1DSOCtrl, &soctrl_1d);
  getIntegerParam(ADtEDPixelMapCtrl, &pixelMapCtrl);
  getDoubleParam(ADtEDTimeRes, &timeRes);
  ts_startoffset = ts_start / ts_binsize;
  ts_scale = 1.0 / ts_binsize;
  

  // Sanity check arrays before adding data
  if (checkArrays(vec_1d, vec_2d, vec_ts) != asynSuccess) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s. invalid data arrays.\n", functionName.c_str());
    return;
  }

  epicsUInt32 vec_size_1d = vec_1d.size();
  epicsUInt32 pixelMapSize = m_pixelMap.size();
  
  // Main loop for reading events
  for (size_t i=0; i<pixelsLength; ++i) {
    
    // Determine if this pixel ID is in range.
    if ((pixelsData[i] >= static_cast<epicsUInt32>(pixelStart)) 
	&& (pixelsData[i] <= static_cast<epicsUInt32>(pixelEnd))) {
      
      // Offset pixel ID here so this detector pixel ID range starts at 0
      mappedPixelIndex = pixelsData[i] - pixelStart;
      // Perform pixel ID mapping if enabled. This will convert logical ID to display ID.
      if ((pixelMapCtrl > 0) && (mappedPixelIndex < pixelMapSize)) {
	  mappedPixelIndex = m_pixelMap[mappedPixelIndex];
      }
      
      // Ignore any pixel ID that was mapped out of range
      if (mappedPixelIndex >= 0) {
	
	++m_totalCounts;
	++m_countsSinceLastUpdate;
	
	// Get TOF and convert to microseconds
	tof = static_cast<epicsFloat64>(tofData[i])*timeRes;
	
	// 1D TOF data
	if (alloc_1d == 1) {
	  if (soctrl_1d == 1) {
	    tofInt = static_cast<epicsUInt32>(std::floor((tof*scale_1d)+offset_1d));
	  } else {
	    tofInt = static_cast<epicsUInt32>(std::floor(tof));
	  }
	  if (tofInt < vec_size_1d) {
	    ++vec_1d[tofInt];
	  }
	}
	
	if (mappedPixelIndex < static_cast<epicsUInt32>(size_2d)) {
	  // 2D pixel data
	  if (alloc_2d == 1) {
	    ++vec_2d[mappedPixelIndex];
	  }
	  // 2D pixel time-series data
	  if (alloc_ts == 1) {
	    ts_offset = static_cast<epicsUInt64>(std::floor((tof * ts_scale) - ts_startoffset));
	    if (ts_offset < static_cast<epicsUInt64>(ts_size)) {
              ts_offset_full = ts_offset * static_cast<epicsUInt64>(size_2d);
	      ++vec_ts[ts_offset_full + mappedPixelIndex];
	    }
	  } 
	}
	
      } // end of mappedPixelIndex >= 0
    } // end of pixel ID range check
  } // end of main event loop      
}

/**
 * This function is called in the main event handler routine
 * to check if we need to perform an internal stop based on
 * time, pCharge or some other parameter. 
 *
 * @param eventUpdate An internal flag used in ADtED::eventHandler 
 */
void ADtED::checkForInternalStop(bool &eventUpdate)
{
  bool stopping = false;
  epicsInt32 stopMech = 0;
  epicsFloat64 stopVal = 0.0;
  epicsFloat64 acquireTime = 0.0;
  epicsFloat64 notPausedTime = 0.0;
  string functionName(s_className + "::" + __func__);

  getIntegerParam(ADtEDStopMech, &stopMech);
  getDoubleParam(ADtEDStopVal, &stopVal);
  
  if (stopMech == static_cast<epicsInt32>(e_stop_mech::internal_time)) {
    acquireTime = m_nowTimeSecs - m_startTimeSecs;
    notPausedTime = acquireTime - m_pauseTimeSecs;
    if (stopVal <= notPausedTime) {
      printf("%s. Internal Stop - Time. %g <= %g.\n", functionName.c_str(), stopVal, notPausedTime);
      stopping = true;
    }
  } else if (stopMech == static_cast<epicsInt32>(e_stop_mech::internal_pcharge)) {
    if (stopVal <= m_pChargeInt) {
      printf("%s. Internal Stop - pCharge. %g <= %g.\n", functionName.c_str(), stopVal, m_pChargeInt);
      stopping = true;
    }  
  } else if (stopMech == static_cast<epicsInt32>(e_stop_mech::internal_counts)) {
    if (stopVal <= m_totalCounts) {
      printf("%s. Internal Stop - Counts. %g <= %lld.\n", functionName.c_str(), stopVal, m_totalCounts);
      stopping = true;
    }
  }

  if (stopping) {
    setIntegerParam(ADtEDPause, 0);
    epicsEventSignal(this->m_stopEvent);
    eventUpdate = true;
  }
}


/**
 * This function should be called from the eventHandler callback function.
 * It updates the parameter library.
 * 
 * Note: In the event handler function there is only one timer shared 
 * between channel callback threads. So any of them could reset the 
 * timer and be responsible for posting the parameter updates. This 
 * is why we post the updates for all the channels each time.
 */
void ADtED::updateParameters()
{
  epicsInt32 lastSeqCounter = 0;
  epicsInt32 numChan = 0;
  epicsUInt32 eventRate = 0;
  epicsUInt32 countRate = 0;
  epicsFloat64 seqRate = 0.0;
  epicsFloat64 acquireTime = 0.0;
  epicsFloat64 notPausedTime = 0.0;
  string functionName(s_className + "::" + __func__);
  
  getIntegerParam(ADtEDNumChannels, &numChan);
  numChan = std::max(1, std::min(numChan, static_cast<int32_t>(s_ADTED_MAX_CHANNELS)));

  // Channel params
  for (int chan=0; chan<numChan; ++chan) {
    getIntegerParam(chan, ADtEDSeqCounter, &lastSeqCounter);
    seqRate = (m_seqCounter[chan] - lastSeqCounter) / m_timeDiffSecs;
    setIntegerParam(chan, ADtEDSeqCounter, m_seqCounter[chan]);
    setDoubleParam(chan, ADtEDSeqRate, seqRate);
    setIntegerParam(chan, ADtEDSeqID, m_seqID[chan]);
    callParamCallbacks(chan);
  }
  
  // Other params
  setIntegerParam(ADtEDPulseCounter, m_pulseCounter);
  eventRate = static_cast<epicsUInt32>(std::floor(m_eventsSinceLastUpdate/m_timeDiffSecs));
  countRate = static_cast<epicsUInt32>(std::floor(m_countsSinceLastUpdate/m_timeDiffSecs));
  setIntegerParam(ADtEDEventRate, eventRate);
  setIntegerParam(ADtEDCountRate, countRate);
  setInteger64Param(ADtEDEventTotal, m_totalEvents);
  setInteger64Param(ADtEDCountTotal, m_totalCounts);
  m_eventsSinceLastUpdate = 0;
  m_countsSinceLastUpdate = 0;

  setDoubleParam(ADtEDPCharge, m_pCharge);
  setDoubleParam(ADtEDPChargeInt, m_pChargeInt);
  
  acquireTime = m_nowTimeSecs - m_startTimeSecs;
  notPausedTime = acquireTime - m_pauseTimeSecs;
  setDoubleParam(ADtEDAcquireTimer, acquireTime);
  setDoubleParam(ADtEDNotPausedTimer, notPausedTime);
  callParamCallbacks();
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
    if (clear1D) std::fill(m_DataInt32_1D.begin(), m_DataInt32_1D.end(), 0);
    if (clear2D) std::fill(m_DataInt32_2D.begin(), m_DataInt32_2D.end(), 0);
    if (clearTS) std::fill(m_DataInt32_TS.begin(), m_DataInt32_TS.end(), 0);
    if (clearTS) std::fill(m_DataInt16_TS.begin(), m_DataInt16_TS.end(), 0);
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

  status = ((setIntegerParam(ADtEDPulseCounter, 0) == asynSuccess) && status);
  status = ((setDoubleParam(ADtEDPCharge, 0.0) == asynSuccess) && status);
  status = ((setDoubleParam(ADtEDPChargeInt, 0.0) == asynSuccess) && status);
  status = ((setDoubleParam(ADtEDAcquireTimer, 0.0) == asynSuccess) && status);

  m_pChargeInt = 0.0;
  m_pulseCounter = 0;
  m_eventsSinceLastUpdate = 0;
  m_countsSinceLastUpdate = 0;

  status = (clearAllArrays() == asynSuccess) && status;
  
  for (int chan=0; chan<s_ADTED_MAX_CHANNELS; ++chan) {
    status = ((setIntegerParam(chan, ADtEDSeqCounter, 0) == asynSuccess) && status);
    status = ((setDoubleParam(chan, ADtEDSeqRate, 0.0) == asynSuccess) && status);
    status = ((setIntegerParam(chan, ADtEDSeqID, 0) == asynSuccess) && status);
    status = ((setIntegerParam(chan, ADtEDSeqIDMissing, 0) == asynSuccess) && status);
    status = ((setIntegerParam(chan, ADtEDSeqIDNumMissing, 0) == asynSuccess) && status);
    status = ((setIntegerParam(chan, ADtEDBadTimeStamp, 0) == asynSuccess) && status);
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
  setInteger64Param(ADtEDEventTotal, m_totalEvents);
  setInteger64Param(ADtEDCountTotal, m_totalCounts);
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
  bool acquire = false;
  bool error = true;
  epicsInt32 numChannels = 0;
  epicsInt32 stopMech = 0;
  epicsFloat64 timeout = 0.001;
  epicsEventWaitStatus eventStatus;
  char pvName[s_ADTED_MAX_CHANNELS][s_ADTED_MAX_STRING_SIZE] = {{0}};
  string functionName(s_className + "::" + __func__);
 
  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s started event thread.\n", functionName.c_str());

  setStringParam(ADStatusMessage, "Startup");

  while (1) {

    // Wait for a stop event, with a short timeout, to catch any that were done after last one.
    eventStatus = epicsEventWaitWithTimeout(m_stopEvent, timeout);          
    if (eventStatus == epicsEventWaitOK) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s got stop event before start event.\n", functionName.c_str());
    }

    lock();
    setIntegerParam(ADAcquire, 0);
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
      getIntegerParam(ADtEDNumChannels, &numChannels);
      numChannels = std::max(1, std::min(numChannels, static_cast<int32_t>(s_ADTED_MAX_CHANNELS)));
      
      // Automatically allocate arrays
      if (allocArray() != asynSuccess) {
        setStringParam(ADStatusMessage, "allocArray Error");
        acquire = false;
        error = true;
      } else {
        // Clear data from arrays at start of acquire every time
	clearAllArrays();

        // Get the start time
        epicsTimeGetCurrent(&m_startTime);
        m_startTimeSecs = m_startTime.secPastEpoch + (static_cast<epicsFloat64>(m_startTime.nsec) / s_ADTED_NSEC_TO_SEC);
	m_pauseTimeSecs = 0.0;

	// Set m_lastUpdateSecs to current time so that the next update
	// to the PVs is synchronous to the reset.
        m_lastUpdateSecs = m_startTimeSecs;
      
        setIntegerParam(ADStatus, ADStatusAcquire);
        setStringParam(ADStatusMessage, "Acquiring Events");
        callParamCallbacks();

        // Read the channel PV names
        for (int chan=0; chan<numChannels; ++chan) {
          getStringParam(chan, ADtEDPVName, sizeof(pvName[chan]), pvName[chan]);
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
          // Send a start frame event
          epicsEventSignal(this->m_startFrame);
        }
      }
    } // End of if (eventStatus == epicsEventWaitOK)
    
    //If we failed to connect or setup, notify error.
    if (error) {
      setIntegerParam(ADStatus, ADStatusError);    
      acquire = false;
    } else {
      m_acquiring = 1;
    }
    

    // Complete start callback (depending on the stop mechanism)
    callParamCallbacks();
    getIntegerParam(ADtEDStopMech, &stopMech);
    if (stopMech == static_cast<epicsInt32>(e_stop_mech::external)) {
      setIntegerParam(ADtEDStart, 0);
      callParamCallbacks();
    }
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

	// Update parameters one last time, then zero the event
        // rate params and channel packet rate
        updateParameters();
	setIntegerParam(ADtEDEventRate, 0);
	setIntegerParam(ADtEDCountRate, 0);
	m_eventsSinceLastUpdate = 0;
	m_countsSinceLastUpdate = 0;
	for (int chan=0; chan<=numChannels; chan++) {
	  setDoubleParam(chan, ADtEDSeqRate, 0.0);
	  callParamCallbacks(chan);
	}
	callParamCallbacks();
	unlock();
      } 
    }
  } // End of while(1)

  asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: ERROR: exiting main loop.\n", functionName.c_str());
}


// Global C utility functions to tie in with EPICS
static void ADtEDEventTaskC(void *drvPvt)
{
  ADtED *pPvt = (ADtED *)drvPvt;
  
  pPvt->eventTask();
}

/**
 * Set up a PVAccess channel and a associated monitor.
 * This function may throw an exception.
 *
 * The monitor request type can be modified via a parameter (ADtEDReqType).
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
  
  getIntegerParam(channel, ADtEDReqType, &reqType);
  cout << functionName << ". pvName: " << pvName << "  channel: " << channel << "  req type: " << reqType << endl;

  if (channel >= s_ADTED_MAX_CHANNELS) {
    throw std::runtime_error("channel >= s_ADTED_MAX_CHANNELS.");
  }

  if ((!p_ChannelRequester) || (!p_MonitorRequester)) {
    throw std::runtime_error("No Channel or Monitor Requester.");
  }

  if (!p_ChannelProvider) {
    // NOTE: we do this to compile with V7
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
  epicsInt32 data_type = 0;
  epicsFloat64 timeout = 0.001;
  epicsFloat64 updatePeriod = 0.0;
  epicsTimeStamp nowTime;
  epicsEventWaitStatus eventStatus;
  
  string functionName(s_className + "::" + __func__);  
  
  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s entry.\n", functionName.c_str());

  while (1) {

    // Wait for a stop event, with a short timeout, to catch any that were done during last read.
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
      getDoubleParam(ADtEDFrameUpdatePeriod, &updatePeriod);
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
	  getIntegerParam(ADtEDDataCount, &count);
	  getIntegerParam(NDDataType, &data_type);
	  
	  if (count) {
	     if (data_type == NDUInt16) {
	       generateNDArrays(NDUInt16, m_DataInt32_1D, m_DataInt32_2D, m_DataInt16_TS, arrayCounter, nowTime, stopping);
	     } else if (data_type == NDUInt32) {
	       generateNDArrays(NDUInt32, m_DataInt32_1D, m_DataInt32_2D, m_DataInt32_TS, arrayCounter, nowTime, stopping);
	     }
	  }
	    
	  lock();
	  setIntegerParam(NDArrayCounter, arrayCounter);          
	  setIntegerParam(ADtEDDataTSTrigger, 0);
	  callParamCallbacks();
	  unlock();
	  
	} // end of if (arrayCallbacks)
	stopping = false;
	
      } // end of if (acquire || stopping)
      
    } // end of while(acquire)

    // Complete stop callback (and start callback in case using internal stop mechanism)
    lock();
    int adStatus = 0;
    getIntegerParam(ADStatus, &adStatus);
    if (adStatus != ADStatusError) { 
      epicsFloat64 stopDelay = 0;
      getDoubleParam(ADtEDStopDelay, &stopDelay);
      if (stopDelay > 0) {
	setStringParam(ADStatusMessage, "Stop Delay");
	callParamCallbacks();
	epicsThreadSleep(stopDelay/s_ADTED_MSEC_TO_SEC);
      }
      setStringParam(ADStatusMessage, "Idle");
      setIntegerParam(ADStatus, ADStatusIdle);
      callParamCallbacks();
    }
    m_acquiring = 0;
    setIntegerParam(ADtEDStart, 0);
    setIntegerParam(ADtEDStop, 0);
    callParamCallbacks();
    unlock();
    
  } // end of while(1)

  asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: ERROR: exiting ADtEDFrameTask main loop.\n", functionName.c_str());
}

/**
 * This function should be called from the frameTask thread to output the NDArray objects.
 * The mutex lock does not have to be held when calling this function. 
 * 
 * \param dataType The data type (16bit or 32bit) of the time series vector 
 *                 (needed for NDArray callback function). 
 * \param vec_1d The 1D array (data type T)
 * \param vec_2d The 2D array (data type T)
 * \param vec_ts The 2D time sliced array (data type E)
 * \param arrayCounter The counter index to use for the NDArray
 * \param nowTime The time to use for the NDArray
 * \param stopping A flag to indicate if we are stopping acquisition 
 *                 (this triggers time-sliced array output & file saving)
 * \
 */
template <typename T, typename E>
void ADtED::generateNDArrays(NDDataType_t dataType, const std::vector<T> &vec_1d, const std::vector<T> &vec_2d,
			     const std::vector<E> &vec_ts, int arrayCounter, const epicsTimeStamp &nowTime, bool stopping)
{
  epicsInt32 alloc_1d = 0;
  epicsInt32 alloc_2d = 0;
  epicsInt32 alloc_ts = 0;
  epicsInt32 trigger_ts = 0;
  epicsInt32 select_t1 = 0;
  epicsInt32 size_x = 0;
  epicsInt32 size_y = 0;
  epicsInt32 size_2d = 0;
  epicsInt32 size_ts = 0;
  epicsInt32 stopctrl_ts = 0;
  epicsInt32 save_2d = 0;
  epicsInt32 save_ts = 0;
  epicsInt32 stop_mech = 0;
  string functionName(s_className + "::" + __func__);  
  
  getIntegerParam(ADtEDData1DAlloc, &alloc_1d);
  getIntegerParam(ADtEDData2DAlloc, &alloc_2d);
  getIntegerParam(ADtEDDataTSAlloc, &alloc_ts);
  getIntegerParam(ADtEDDataTSTrigger, &trigger_ts);
  getIntegerParam(ADtEDDataT1Select, &select_t1);
  getIntegerParam(ADSizeX, &size_x);
  getIntegerParam(ADSizeY, &size_y);
  getIntegerParam(ADtED2DSize, &size_2d);
  getIntegerParam(ADtEDTSSize, &size_ts);
  getIntegerParam(ADtEDDataTSStopCtrl, &stopctrl_ts);
  getIntegerParam(ADtEDData2DSave, &save_2d);
  getIntegerParam(ADtEDDataTSSave, &save_ts);
  getIntegerParam(ADtEDStopMech, &stop_mech);
    
  if (alloc_1d) {
    generateNDArray(vec_1d.size(), 0, NDUInt32, vec_1d, 0, arrayCounter, e_asyn_addr::addr_1d, nowTime);
  }
  if (alloc_2d) {
    generateNDArray(size_x, size_y, NDUInt32, vec_2d, 0, arrayCounter, e_asyn_addr::addr_2d, nowTime);
  }
  if (alloc_ts && (trigger_ts || (stopping && stopctrl_ts && m_manualStop))) {
    cout << functionName << ". Generating time sliced 2D arrays..." << endl;
    for (int ts=0; ts<size_ts; ++ts) {
      epicsUInt64 offset = static_cast<epicsUInt64>(ts) * static_cast<epicsUInt64>(size_2d);
      generateNDArray(size_x, size_y, dataType, vec_ts, offset, arrayCounter, e_asyn_addr::addr_ts, nowTime);
    }
    cout << functionName << ". Finished generating time sliced 2D arrays." << endl;
  }
  if (alloc_ts) {
    epicsUInt64 offset = static_cast<epicsUInt64>(size_2d) * static_cast<epicsUInt64>(select_t1);
    generateNDArray(size_x, size_y, dataType, vec_ts, offset, arrayCounter, e_asyn_addr::addr_t1, nowTime); 
  }
  if (alloc_2d && stopping && save_2d) {
    cout << functionName << ". Saving fully integrated 2D array..." << endl;
    setIntegerParam(ADtEDTSIdx, s_ADTED_TS_IDX_2D);
    generateNDArray(size_x, size_y, NDUInt32, vec_2d, 0, arrayCounter, e_asyn_addr::addr_2d_save, nowTime);
    cout << functionName << ". Saved fully integrated 2D array." << endl;
  }
  if (alloc_ts && stopping && save_ts) {
    cout << functionName << ". Saving time sliced 2D arrays..." << endl;
    for (int ts=0; ts<size_ts; ++ts) {
      epicsUInt64 offset = static_cast<epicsUInt64>(ts) * static_cast<epicsUInt64>(size_2d);
      setIntegerParam(ADtEDTSIdx, s_ADTED_TS_IDX_TS+ts);
      generateNDArray(size_x, size_y, dataType, vec_ts, offset, arrayCounter, e_asyn_addr::addr_ts_save, nowTime);
    }
    cout << functionName << ". Saved time sliced 2D arrays." << endl;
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
void ADtED::generateNDArray(size_t sizex, size_t sizey, NDDataType_t dataType, const std::vector<T> &arrayData,
			     epicsUInt64 offset, int arrayCounter, e_asyn_addr addr, const epicsTimeStamp &nowTime)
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
    lock();
    getAttributes(pNDArray->pAttributeList);
    updateNDArrayTimestamp(pNDArray, nowTime);
    memcpy(pNDArray->pData, arrayData.data()+offset, size * sizeof(T));
    unlock();
    doCallbacksGenericPointer(pNDArray, NDArrayData, static_cast<int>(addr));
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
  pNDArray->pAttributeList->add("Timestamp", "Host Timestamp", NDAttrFloat64, &(pNDArray->timeStamp));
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
