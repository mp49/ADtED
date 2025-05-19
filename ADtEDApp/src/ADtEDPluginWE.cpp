/**
 * /brief areaDetector plugin to calculate a wavelength or energy spectrum.
 *
 * This plugin is deisgned to read a time-of-flight (TOF) spectrum 
 * from an incoming NDArray object and calculate the resulting neutron
 * wavelength or energy spectrum. It can also just output the same TOF
 * data but as a sub-array or re-binned data. The plugin will export the 
 * calculated histogram as an NDArray object 
 * 
 * /author Matt Pearson
 * /date May 2025
 * 
 */

#include <iostream>
#include <string>
#include <stdexcept>
#include <cmath>

#include <iocsh.h>
#include <epicsExport.h>
#include <registryFunction.h>

#include <ADtEDPluginWE.h>

using std::cout;
using std::cerr;
using std::endl;
using std::string;

const string ADtEDPluginWE::s_className = "ADtEDPluginWE";
const epicsFloat64 ADtEDPluginWE::s_ADTED_MSEC_TO_SEC = ADTED_MSEC_TO_SEC;
const epicsFloat64 ADtEDPluginWE::s_ADTED_WAVELENGTH_FACTOR = ADTED_WAVELENGTH_FACTOR;
const epicsFloat64 ADtEDPluginWE::s_ADTED_ENERGY_FACTOR = ADTED_ENERGY_FACTOR;
const epicsFloat64 ADtEDPluginWE::s_ADTED_MIN_DOUBLE = ADTED_MIN_DOUBLE;

/**
 * Constructor for ADtEDPluginWE.
 *
 * \param[in] portName The name of the asyn port driver to be created.
 * \param[in] queueSize The number of NDArrays that the input queue for this plugin can hold when
 *            NDPluginDriverBlockingCallbacks=0.  Larger queues can decrease the number of dropped arrays,
 *            at the expense of more NDArray buffers being allocated from the underlying driver's NDArrayPool.
 * \param[in] blockingCallbacks Initial setting for the NDPluginDriverBlockingCallbacks flag.
 *            0=callbacks are queued and executed by the callback thread; 1 callbacks execute in the thread
 *            of the driver doing the callbacks.
 * \param[in] NDArrayPort Name of asyn port driver for initial source of NDArray callbacks.
 * \param[in] NDArrayAddr asyn port driver address for initial source of NDArray callbacks.
 * \param[in] maxBuffers The maximum number of NDArray buffers that the NDArrayPool for this driver is
 *            allowed to allocate. Set this to -1 to allow an unlimited number of buffers.
 * \param[in] maxMemory The maximum amount of memory that the NDArrayPool for this driver is
 *            allowed to allocate. Set this to -1 to allow an unlimited amount of memory.
 * \param[in] priority The thread priority for the asyn port driver thread if ASYN_CANBLOCK is set in asynFlags.
 * \param[in] stackSize The stack size for the asyn port driver thread if ASYN_CANBLOCK is set in asynFlags.
 * \param[in] maxThread The maximum number of threads this driver is allowed to use. If 0 then 1 will be used.
 *
 */
ADtEDPluginWE::ADtEDPluginWE(const char *portName, int queueSize, int blockingCallbacks,
                             const char *NDArrayPort, int NDArrayAddr,
                             int maxBuffers, size_t maxMemory,
                             int priority, int stackSize, int maxThreads)
    : NDPluginDriver(portName, queueSize, blockingCallbacks,
             NDArrayPort, NDArrayAddr, 0, maxBuffers, maxMemory,
             asynInt32Mask | asynFloat64Mask | asynFloat64ArrayMask | asynGenericPointerMask,
             asynInt32Mask | asynFloat64Mask | asynFloat64ArrayMask | asynGenericPointerMask,
             ASYN_MULTIDEVICE, 1, priority, stackSize, maxThreads)
{

  string functionName(s_className + "::" + __func__);

  cout << "Initializing " << functionName << endl;
  
  // Create parameters
  // Calculation setup and status
  createParam(ADTEDPluginWECalcTypeString, asynParamInt32,   &ADTEDPluginWECalcType);
  createParam(ADTEDPluginWECalcStatString, asynParamInt32,   &ADTEDPluginWECalcStat);
  createParam(ADTEDPluginWECalcDistString, asynParamFloat64, &ADTEDPluginWECalcDist);
  
  // Input TOF data parameters
  createParam(ADTEDPluginWETOFStartString,   asynParamFloat64, &ADTEDPluginWETOFStart);
  createParam(ADTEDPluginWETOFEndString,     asynParamFloat64, &ADTEDPluginWETOFEnd);
  createParam(ADTEDPluginWETOFBinSizeString, asynParamFloat64, &ADTEDPluginWETOFBinSize);

  // Define the output data range
  createParam(ADTEDPluginWEStartString,     asynParamFloat64,      &ADTEDPluginWEStart);
  createParam(ADTEDPluginWEEndString,       asynParamFloat64,      &ADTEDPluginWEEnd);
  createParam(ADTEDPluginWEEndActualString, asynParamFloat64,      &ADTEDPluginWEEndActual);
  createParam(ADTEDPluginWENumBinsString,   asynParamInt32,        &ADTEDPluginWENumBins);

  // Calculated results
  createParam(ADTEDPluginWEBinSizeString, asynParamFloat64,      &ADTEDPluginWEBinSize);
  createParam(ADTEDPluginWEScaleString,   asynParamFloat64Array, &ADTEDPluginWEScale);
  createParam(ADTEDPluginWEIndexString,   asynParamInt32,        &ADTEDPluginWEIndex);

  // Set default parameters
  bool paramStatus = true; 
  paramStatus = ((setStringParam(NDPluginDriverPluginType, s_className.c_str()) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADTEDPluginWECalcType, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADTEDPluginWECalcStat, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADTEDPluginWECalcDist, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADTEDPluginWETOFStart, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADTEDPluginWETOFEnd, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADTEDPluginWETOFBinSize, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADTEDPluginWEStart, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADTEDPluginWEEnd, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADTEDPluginWEEndActual, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADTEDPluginWENumBins, 0) == asynSuccess) && paramStatus);
  paramStatus = ((setDoubleParam(ADTEDPluginWEBinSize, 0.0) == asynSuccess) && paramStatus);
  paramStatus = ((setIntegerParam(ADTEDPluginWEIndex, 0) == asynSuccess) && paramStatus);

  if (!paramStatus) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s. unable to initialize driver parameters.\n", functionName.c_str());
    return;
  }

  m_OutputBins = 0;
  m_Start = 0.0;
  m_End = 0.0;
  m_BinSize = 0.0;
  
  connectToArrayPort();
  callParamCallbacks();
  
  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s end of constructor.\n", functionName.c_str());
}



/**
 * Callback function that is called by the NDArray driver with new NDArray data.
 * 
 * \param[in] pArray The NDArray from the callback.
 */
void ADtEDPluginWE::processCallbacks(NDArray *pArray)
{
  // This function is called with the mutex already held, so it 
  // will unlock when performing time consuming operations.

  size_t inputNumBins = 0;
  epicsInt32 calcType = 0;
  epicsInt32 outputNumBins = 0.0;
  epicsFloat64 tofStart = 0.0;
  epicsFloat64 tofEnd = 0.0;
  epicsFloat64 tofBinSize = 0.0;   
  epicsFloat64 outputStart = 0.0;
  epicsFloat64 outputEnd = 0.0;
  epicsFloat64 outputBinSize = 0.0;
  asynStatus status = asynSuccess;
  NDArrayInfo_t arrayInfo = {0};

  string functionName(s_className + "::" + __func__);
  
  // Call base class method
  NDPluginDriver::beginProcessCallbacks(pArray);

  // Get necessary info from the input array and fail if anything is not compatible
  if (pArray != NULL) {
    // This plugin only works for 1-D data
    if (pArray->ndims == 1) { 
      if (pArray->getInfo(&arrayInfo) != ND_SUCCESS) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
                  "%s. falied to read input NDArray info.\n", functionName.c_str());
        status = asynError;
      } else {
        inputNumBins = arrayInfo.nElements;
        if (inputNumBins == 0) {
          asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
                    "%s. NDArray inputNumBins is zero.\n", functionName.c_str());
          status = asynError;   
        }
      }
    } else {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
                    "%s. plugin only valid for 1D data.\n", functionName.c_str());
      status = asynError;
    }
  } else {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
              "%s. falied to read input NDArray.\n", functionName.c_str());
    status = asynError;
  }

  // Figure out if we need to resize our output data array
  getIntegerParam(ADTEDPluginWENumBins, &outputNumBins);
  if (outputNumBins != m_OutputBins) {
    try {
      m_Data.resize(outputNumBins, 0);
      m_Scale.resize(outputNumBins, 0);
      m_Data.shrink_to_fit();
      m_Scale.shrink_to_fit();
    } catch (std::exception &e) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
                "%s. failed to allocate output arrays. %s\n", functionName.c_str(), e.what());
      status = asynError;
    }
    if (outputNumBins != static_cast<epicsInt32>(m_Data.size())) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
                "%s. incorrect size output data array.\n", functionName.c_str());
      status = asynError;
    } else {
      m_OutputBins = m_Data.size();
      cout << functionName << ". Resized output data array to " << m_OutputBins << " elements." << endl;
    }
  }

  try {
    std::fill(m_Data.begin(), m_Data.end(), 0);
  } catch (std::exception &e) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
                "%s. failed to clear output data array. %s\n", functionName.c_str(), e.what());
    status = asynError;
  }

  if (outputNumBins == 0) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
              "%s. output data array size is zero.\n", functionName.c_str());
    status = asynError;
  }
  
  if (status == asynSuccess) {

    // Read input data
    getIntegerParam(ADTEDPluginWECalcType, &calcType);
    getDoubleParam(ADTEDPluginWETOFStart, &tofStart);
    getDoubleParam(ADTEDPluginWETOFEnd, &tofEnd);
    getDoubleParam(ADTEDPluginWEStart, &outputStart);
    getDoubleParam(ADTEDPluginWEEnd, &outputEnd);
    
    tofBinSize = (tofEnd - tofStart) / inputNumBins;
    outputBinSize = (outputEnd - outputStart) / outputNumBins;

    // Correct the bin size (if possible) & re-calculate the output end.
    try {
      epicsFloat64 correctedBinSize = 0.0;
      correctBinSize(calcType, tofBinSize, outputBinSize, correctedBinSize);
      outputBinSize = correctedBinSize;
    } catch (std::exception &e) {
      asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
                "%s. failed to correct bin size. %s.\n", functionName.c_str(), e.what());
      status = asynError;
    }
    outputEnd = outputStart + (outputNumBins * outputBinSize);
    setDoubleParam(ADTEDPluginWETOFBinSize, tofBinSize);
    setDoubleParam(ADTEDPluginWEBinSize, outputBinSize);
    setDoubleParam(ADTEDPluginWEEndActual, outputEnd);

    // Re-calculate the scale array
    calculateScale(outputStart, outputEnd, outputBinSize);

    if (status == asynSuccess) {
    
      epicsInt32 outputBin = 0;
      epicsFloat64 tof = 0.0;
      epicsFloat64 output = 0.0;
      epicsFloat64 tofBinHalf = tofBinSize/2.0;
      
      for (size_t i=0; i<inputNumBins; ++i) {
        // Take the middle TOF value for each bin to use for the calculation
        tof = (tofStart + (i*tofBinSize) + tofBinHalf) / s_ADTED_MSEC_TO_SEC;
        if (calcType == static_cast<epicsInt32>(e_calc_type::tof)) {
          output = tof * s_ADTED_MSEC_TO_SEC;
        } else if (calcType == static_cast<epicsInt32>(e_calc_type::wavelength)) {
          calcWavelength(tof, output);
        } else if (calcType == static_cast<epicsInt32>(e_calc_type::energy)) {
          calcEnergy(tof, output);
        } else {
          asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
                    "%s. unknown calculation type.\n", functionName.c_str());
          status = asynError;
          break;
        }
        // Get corresponding bin for the output array & copy the integrated data
        if ((output >= outputStart) && (output < outputEnd)) {
          outputBin = std::floor((output/outputBinSize) - (outputStart/outputBinSize));
          if (outputBin < static_cast<epicsInt32>(m_Data.size())) {
            m_Data[outputBin] += static_cast<epicsUInt32*>(pArray->pData)[i];
          } 
        } 
      }
    }
    
    // Generate output NDArray
    NDArray *pArrayOut = NULL;
    status = generateNDArray(outputNumBins, pArray, pArrayOut);
    
    // Call base class method
    if (pArrayOut != NULL) {
      NDPluginDriver::endProcessCallbacks(pArrayOut, false, true);
    }
  }
  
  setParamStatus(ADTEDPluginWETOFBinSize, status);
  setParamStatus(ADTEDPluginWEBinSize, status);
  setParamStatus(ADTEDPluginWEIndex, status);

  if (status == asynSuccess) {
    setIntegerParam(ADTEDPluginWECalcStat, static_cast<epicsInt32>(e_calc_stat::ok));
  } else {
    setIntegerParam(ADTEDPluginWECalcStat, static_cast<epicsInt32>(e_calc_stat::error));
  }
  
  callParamCallbacks();
  
}

/**
 * Calculate wavelength from time of flight
 * 
 * \param[in] tof The input TOF (in seconds)
 * \param[out] wavelength The output wavelength (in Angstroms)
 *
 * \return asynStatus
 */
asynStatus ADtEDPluginWE::calcWavelength(epicsFloat64 tof, epicsFloat64 &wavelength)
{
  asynStatus status = asynSuccess;
  epicsFloat64 distance = 0.0;
  
  getDoubleParam(ADTEDPluginWECalcDist, &distance);

  if (distance > s_ADTED_MIN_DOUBLE) {
    wavelength = (tof * s_ADTED_WAVELENGTH_FACTOR) / distance;
  } else {
    status = asynError;
  }
  
  return status;
}

/**
 * Calculate energy from time of flight
 * 
 * \param[in] tof The input TOF (in seconds)
 * \param[out] energy The output energy (in electron volts, eV)
 *
 * \return asynStatus
 */
asynStatus ADtEDPluginWE::calcEnergy(epicsFloat64 tof, epicsFloat64 &energy)
{
  asynStatus status = asynSuccess;
  epicsFloat64 wavelength = 0.0;

  if ((status = calcWavelength(tof, wavelength)) == asynSuccess) {
    energy = s_ADTED_ENERGY_FACTOR / (wavelength * wavelength); 
  }

  return status;
}

/**
 * Correct the output bin size to ensure a multiple of the input bin size (if possible).
 * This helps to avoid aliasing effects in the output data.
 *
 * \param[in] calcType An integer that will map to ADtEDPluginWE::e_calc_type
 * \param[in] inputBinSize The bin size of the input data array (TOF in milliseconds)
 * \param[in] outputBinSize The desired bin size for the output data
 * \param[out] correctedBinSize This will be set to a new corrected bin size, if possible.
 */
void ADtEDPluginWE::correctBinSize(epicsInt32 calcType, epicsFloat64 inputBinSize,
                                   epicsFloat64 outputBinSize, epicsFloat64 &correctedBinSize)
{
  epicsFloat64 scale = 0.0;
  epicsFloat64 wavelengthBinSize = 0.0;

  if ((inputBinSize < s_ADTED_MIN_DOUBLE) || (outputBinSize < s_ADTED_MIN_DOUBLE)) {
    throw std::invalid_argument("Input parameters are zero");
  }
  
  if (calcType == static_cast<epicsInt32>(e_calc_type::tof)) {
    scale = 1.0 / inputBinSize;
  } else if (calcType == static_cast<epicsInt32>(e_calc_type::wavelength)) {  
    calcWavelength((inputBinSize/s_ADTED_MSEC_TO_SEC), wavelengthBinSize);
    if (wavelengthBinSize > s_ADTED_MIN_DOUBLE) {
      scale = 1.0 / wavelengthBinSize;
    } else {
      throw std::runtime_error("wavelengthBinSize is zero");
    }
  } else if (calcType == static_cast<epicsInt32>(e_calc_type::energy)) {
    // Not entirely sure how to automatically determine the bin size
    // for energy to avoid aliasing effects. Leave it up to the user
    // who will set the range and the number of bins.
    scale = 1.0 / outputBinSize;
  }
  
  correctedBinSize = std::round(outputBinSize * scale) / scale;
}

/**
 * Build the x-axis scale array for the output NDArray and do the 
 * array callback.
 *
 * \param[in] start The start position of the output array (in engineering units)
 * \param[in] end The end position of the output array (in engineering units)
 * \param[in] binSize The bin size of the output array (in engineering units)
 */
void ADtEDPluginWE::calculateScale(epicsFloat64 start, epicsFloat64 end, epicsFloat64 binSize)
{
  if ((m_Start != start) || (m_End != end) || (m_BinSize != binSize)) {
    std::fill(m_Scale.begin(), m_Scale.end(), 0);
    for (epicsUInt32 i=0; i<m_Scale.size(); ++i) {
      m_Scale[i] = start + i*binSize;
    }
    m_Start = start;
    m_End = end;
    m_BinSize = binSize;
    doCallbacksFloat64Array(m_Scale.data(), m_Scale.size(), ADTEDPluginWEScale, 0);
  }
}

/**
 * Generate an output NDArray object (NDUInt32 type). This will allocate 
 * memory for the output NDArray and copy some metadata from the input NDArray.
 * 
 * \param[in] numBins The size of the output object
 * \param[in] pInput Pointer to the input NDArray
 * \param[out] pOutput A reference to a pointer for the output NDArray
 *
 * return asynStatus
 */
asynStatus ADtEDPluginWE::generateNDArray(epicsInt32 numBins, const NDArray* pInput, NDArray*& pOutput)
{
  int ndims = 1;
  size_t dims[1] = {static_cast<size_t>(numBins)};
  epicsTimeStamp nowTime = {0};
  asynStatus status = asynSuccess;
  string functionName(s_className + "::" + __func__);

  epicsTimeGetCurrent(&nowTime);
  if ((pOutput = this->pNDArrayPool->alloc(ndims, dims, NDUInt32, 0, NULL)) == NULL) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
              "%s. ERROR: failed to create NDArray. dims[0]: %zu\n",
              functionName.c_str(), dims[0]);
    status = asynError;
  } else {
    pOutput->uniqueId = pInput->uniqueId;
    pOutput->timeStamp = pInput->timeStamp;
    memcpy(pOutput->pData, m_Data.data(), numBins * sizeof(NDUInt32));
    setIntegerParam(ADTEDPluginWEIndex, pOutput->uniqueId);
  }

  return status;
}




/**
 * Functions to tie into IOC shell
 */
extern "C" int ADtEDPluginWEConfigure(const char *portName, int queueSize, int blockingCallbacks,
                                      const char *NDArrayPort, int NDArrayAddr,
                                      int maxBuffers, size_t maxMemory,
                                      int priority, int stackSize, int maxThreads)
{
  ADtEDPluginWE *pPlugin = new ADtEDPluginWE(portName, queueSize, blockingCallbacks, NDArrayPort, NDArrayAddr,
                                              maxBuffers, maxMemory, priority, stackSize, maxThreads);
  return pPlugin->start();
}

/* EPICS iocsh shell commands */
static const iocshArg initArg0 = { "portName",iocshArgString};
static const iocshArg initArg1 = { "frame queue size",iocshArgInt};
static const iocshArg initArg2 = { "blocking callbacks",iocshArgInt};
static const iocshArg initArg3 = { "NDArrayPort",iocshArgString};
static const iocshArg initArg4 = { "NDArrayAddr",iocshArgInt};
static const iocshArg initArg5 = { "maxBuffers",iocshArgInt};
static const iocshArg initArg6 = { "maxMemory",iocshArgInt};
static const iocshArg initArg7 = { "priority",iocshArgInt};
static const iocshArg initArg8 = { "stackSize",iocshArgInt};
static const iocshArg initArg9 = { "maxThreads",iocshArgInt};
static const iocshArg * const initArgs[] = {&initArg0,
                                            &initArg1,
                                            &initArg2,
                                            &initArg3,
                                            &initArg4,
                                            &initArg5,
                                            &initArg6,
                                            &initArg7,
                                            &initArg8,
                                            &initArg9};
static const iocshFuncDef initFuncDef = {"ADtEDPluginWEConfigure",10,initArgs};
static void initCallFunc(const iocshArgBuf *args)
{
  ADtEDPluginWEConfigure(args[0].sval, args[1].ival, args[2].ival,
                         args[3].sval, args[4].ival, args[5].ival,
                         args[6].ival, args[7].ival, args[8].ival,
                         args[9].ival);
}

extern "C" void ADtEDPluginWERegister(void)
{
    iocshRegister(&initFuncDef,initCallFunc);
}

extern "C" {
epicsExportRegistrar(ADtEDPluginWERegister);
}


