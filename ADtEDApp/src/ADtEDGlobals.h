
#define ADTED_MAX_STRING_SIZE 256
#define ADTED_MAX_ADDR 4
#define ADTED_MAX_CHANNELS 1 // must not be bigger than ADTED_MAX_ADDR

//PVAccess related params. Used in ADnED.cpp.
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
