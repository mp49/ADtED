
#define ADTED_MAX_STRING_SIZE 256
#define ADTED_MAX_ADDR 6
#define ADTED_MAX_CHANNELS 1 // must not be bigger than ADTED_MAX_ADDR
#define ADTED_NSEC_TO_SEC 1E9
#define ADTED_MSEC_TO_SEC 1E3
#define ADTED_DEFAULT_UPDATE_PERIOD 100 //milliseconds
#define ADTED_TS_IDX_2D -1
#define ADTED_TS_IDX_TS 0
#define ADTED_MIN_DOUBLE 1e-12

// These are used by ADtEDPluginWE
#define ADTED_WAVELENGTH_FACTOR 3956.03401
#define ADTED_ENERGY_FACTOR 0.0818042094

//PVAccess related params.
#define ADTED_PV_TIMEOUT 2.0
#define ADTED_PV_PRIORITY epics::pvAccess::ChannelProvider::PRIORITY_DEFAULT
#define ADTED_PV_PROVIDER "pva"
#define ADTED_PV_REQUEST "record[queueSize=200]field()"
#define ADTED_PV_REQUEST_NODATA "record[queueSize=200]field(timeStamp,proton_charge)"
#define ADTED_PV_PIXELS "pixel.value" 
#define ADTED_PV_TOF "time_of_flight.value" 
#define ADTED_PV_TIMESTAMP "timeStamp"
#define ADTED_PV_SEQ "timeStamp.userTag" 
#define ADTED_PV_PCHARGE "proton_charge.value"
