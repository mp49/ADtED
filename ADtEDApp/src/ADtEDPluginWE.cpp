/**
 * /brief areaDetector plugin to calculate a wavelength or energy spectrum.
 *
 * This plugin is deisgned to read a time-of-flight (TOF) spectrum 
 * from an incoming NDArray object and calculate the resulting neutron
 * wavelength or energy spectrum. The plugin will export the calculated 
 * histogram as an NDArray object (same szie as the input NDArray) and 
 * publishes calculated metadata (for example wavelength start and end
 * values) as additional parameters.   
 * 
 * /author Matt Pearson
 * /date Matt 2025
 * 
 */

#include <iostream>
#include <string>
#include <stdexcept>

#include <iocsh.h>
#include <epicsExport.h>
#include <registryFunction.h>

#include <ADtEDPluginWE.h>

using std::cout;
using std::cerr;
using std::endl;
using std::string;

const string ADtEDPluginWE::s_className = "ADtEDPluginWE";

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
  
  // Create parameters
  // Calculation setup and status
  createParam(ADTEDPluginWECalcTypeString, asynParamInt32,   &ADTEDPluginWECalcType);
  createParam(ADTEDPluginWECalcStatString, asynParamInt32,   &ADTEDPluginWECalcStat);
  createParam(ADTEDPluginWECalcDistString, asynParamFloat64, &ADTEDPluginWECalcDist);
  
  // Input TOF data parameters
  createParam(ADTEDPluginWETOFStartString,   asynParamFloat64, &ADTEDPluginWETOFStart);
  createParam(ADTEDPluginWETOFEndString,     asynParamFloat64, &ADTEDPluginWETOFEnd);
  createParam(ADTEDPluginWETOFBinSizeString, asynParamFloat64, &ADTEDPluginWETOFBinSize);

  // Calculated results
  createParam(ADTEDPluginWEStartString,   asynParamFloat64,      &ADTEDPluginWEStart);
  createParam(ADTEDPluginWEEndString,     asynParamFloat64,      &ADTEDPluginWEEnd);
  createParam(ADTEDPluginWEBinSizeString, asynParamFloat64,      &ADTEDPluginWEBinSize);
  createParam(ADTEDPluginWEScaleString,   asynParamFloat64Array, &ADTEDPluginWEScale);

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
  paramStatus = ((setDoubleParam(ADTEDPluginWEBinSize, 0.0) == asynSuccess) && paramStatus);

  if (!paramStatus) {
    asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR,
	      "%s. unable to initialize driver parameters.\n", functionName.c_str());
    return;
  } 

  connectToArrayPort();
  callParamCallbacks();
  
  asynPrint(this->pasynUserSelf, ASYN_TRACE_FLOW, "%s end of constructor.\n", functionName.c_str());
}



/**
 * Callback function that is called by the NDArray driver with new NDArray data.

 * \param pArray The NDArray from the callback.
 */
void ADtEDPluginWE::processCallbacks(NDArray *pArray)
{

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
  ADtEDPluginWE(args[0].sval, args[1].ival, args[2].ival,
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


