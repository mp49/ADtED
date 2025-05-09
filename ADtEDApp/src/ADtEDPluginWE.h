/**
 * /brief areaDetector plugin to calculate a wavelength or energy spectrum.
 *
 * More detailed documentation can be found in the source file.
 * 
 * /author Matt Pearson
 * /date Matt 2025
 * 
 */

#ifndef ADTED_PLUGIN_WE_H
#define ADTED_PLUGIN_WE_H

#include <string.h>

#include "NDPluginDriver.h"
#include "ADtEDGlobals.h"

// Define the parameter strings

// Calculation setup and status
#define ADTEDPluginWECalcTypeString   "WE_CALC_TYPE"
#define ADTEDPluginWECalcStatString   "WE_CALC_STAT"
#define ADTEDPluginWECalcDistString   "WE_CALC_DIST"

// Define the input TOF data parameters
#define ADTEDPluginWETOFStartString   "WE_TOF_START"
#define ADTEDPluginWETOFEndString     "WE_TOF_END"
#define ADTEDPluginWETOFBinSizeString "WE_TOF_BINSIZE"

// Calculated results
#define ADTEDPluginWEStartString      "WE_START"
#define ADTEDPluginWEEndString        "WE_END"
#define ADTEDPluginWEBinSizeString    "WE_BINSIZE"
#define ADTEDPluginWEScaleString      "WE_SCALE"


class NDPLUGIN_API ADtEDPluginWE : public NDPluginDriver {

 public:
    ADtEDPluginWE(const char *portName, int queueSize, int blockingCallbacks,
                  const char *NDArrayPort, int NDArrayAddr,
                  int maxBuffers, size_t maxMemory,
                  int priority, int stackSize, int maxThreads);

    //These methods override the virtual methods in the base class
    void processCallbacks(NDArray *pArray);

 protected:

    int ADTEDPluginWECalcType;
    int ADTEDPluginWECalcStat;
    int ADTEDPluginWECalcDist;
    int ADTEDPluginWETOFStart;
    int ADTEDPluginWETOFEnd;
    int ADTEDPluginWETOFBinSize;
    int ADTEDPluginWEStart;
    int ADTEDPluginWEEnd;
    int ADTEDPluginWEBinSize;
    int ADTEDPluginWEScale;

 private:

    // Static data members
    static const std::string s_className;
    
};

#endif //ADTED_PLUGIN_WE_H
