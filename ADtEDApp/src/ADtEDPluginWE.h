/**
 * /brief areaDetector plugin to calculate a wavelength or energy spectrum.
 *
 * More detailed documentation can be found in the source file.
 * 
 * /author Matt Pearson
 * /date May 2025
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

// Define the output data range
#define ADTEDPluginWEStartString      "WE_START"
#define ADTEDPluginWEEndString        "WE_END"
#define ADTEDPluginWEEndActualString  "WE_END_ACTUAL"
#define ADTEDPluginWENumBinsString    "WE_NUMBINS"

// Calculated parameters
#define ADTEDPluginWEBinSizeString    "WE_BINSIZE"
#define ADTEDPluginWEScaleString      "WE_SCALE"
#define ADTEDPluginWEIndexString      "WE_INDEX"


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
    int ADTEDPluginWEEndActual;
    int ADTEDPluginWENumBins;
    int ADTEDPluginWEBinSize;
    int ADTEDPluginWEScale;
    int ADTEDPluginWEIndex;

 private:

    // Static data members
    static const std::string s_className;
    static const epicsFloat64 s_ADTED_MSEC_TO_SEC;
    static const epicsFloat64 s_ADTED_WAVELENGTH_FACTOR;
    static const epicsFloat64 s_ADTED_ENERGY_FACTOR;
    static const epicsFloat64 s_ADTED_MIN_DOUBLE;
    
    // Calculation type.
    // The order needs to match the mbbo & mbbi in the database. 
    enum class e_calc_type {
      tof = 0,
      wavelength,
      energy
    };

    // Calculation status.
    // The order needs to match the mbbo & mbbi in the database. 
    enum class e_calc_stat {
      ok = 0,
      error
    };

    // Private functions
    asynStatus calcWavelength(epicsFloat64 tof, epicsFloat64 &wavelength);
    asynStatus calcEnergy(epicsFloat64 tof, epicsFloat64 &energy);
    void correctBinSize(epicsInt32 calcType, epicsFloat64 inputBinSize,
                        epicsFloat64 outputBinSize, epicsFloat64 &correctedBinSize);
    void calculateScale(epicsFloat64 start, epicsFloat64 end, epicsFloat64 binSize);
    asynStatus generateNDArray(epicsInt32 numBins, const NDArray* pInput, NDArray*& pOutput); 

    // Private data
    std::vector<epicsUInt32> m_Data;
    std::vector<epicsFloat64> m_Scale;
    epicsInt32 m_OutputBins;
    epicsFloat64 m_Start;
    epicsFloat64 m_End;
    epicsFloat64 m_BinSize;
    
};

#endif //ADTED_PLUGIN_WE_H
